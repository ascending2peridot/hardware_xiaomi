// SPDX-License-Identifier: Apache-2.0
//! Clean-room ALS pipeline: `lowLuxStableFilter`, `updateArray`,
//! `brightnessSyncCheck`, `getInputData`, and `process` (`v11==5` and `v11!=5`).

use crate::calibrate_lut::{calibrate_channels, calibrate_channels_2};
use crate::config::PanelId;
use crate::model_loader::{ActiveWhiteModel, WhiteModels};
use crate::white_mlp::{eval_active_white, eval_white};

/// Saturation threshold for any raw CWB/sensor channel (`20-residual-neon.md` §6).
pub const CWB_SATURATION_THRESHOLD: f64 = 16_775_000.0;
pub const SATURATED_LUX: f32 = 200_000.0;
/// Relative change gate (`DAT_1baf8` = 0.05) for updating logged lux/CWB snapshot.
pub const CHANGE_GATE_REL: f64 = 0.05;

/// `lowLuxStableFilter` (`20-residual-neon.md` §2):
/// - Max history length = 10.
/// - Empty history: push `x`, return `x`.
/// - `mean >= 8.0`: accept iff `mean < 20.0 && |x - mean| <= 8.0`.
/// - `mean < 8.0`: accept iff `|x - mean| <= 10.0`.
/// - `mean >= 20.0`: always reject.
/// - On reject: clear history and return `x` (do not insert `x`).
/// - On accept: if `n == 10`, remove oldest, push `x`, return mean of 10 new items;
///   if `n < 10`, push `x`, return mean of the `n` previous items (excluding `x`).
pub fn low_lux_stable_filter(hist: &mut Vec<f64>, x: f64) -> f64 {
    let n = hist.len();
    if n == 0 {
        hist.push(x);
        return x;
    }

    let mut sum = 0.0f64;
    for &v in hist.iter() {
        sum = sum + v;
    }
    let mean = sum / (n as f64);

    let accept = if mean >= 8.0 {
        mean < 20.0 && (x - mean).abs() <= 8.0
    } else {
        (x - mean).abs() <= 10.0
    };

    if !accept {
        hist.clear();
        return x;
    }

    if n == 10 {
        hist.remove(0);
        hist.push(x);
        let mut out_sum = 0.0f64;
        for &v in hist.iter() {
            out_sum = out_sum + v;
        }
        out_sum / 10.0
    } else {
        hist.push(x);
        // Output is the mean of the `n` previous items already summed above (bit-identical).
        mean
    }
}

/// `updateArray` (`20-residual-neon.md` §3):
/// Maintains up to 3 `(value, age_counter)` slots.
/// When full, increments all counters, finds the first slot with strictly largest
/// counter (`>`, ties keep lowest index), replaces its value with `x` and resets its counter to 0.
pub fn update_array(vals: &mut Vec<f64>, cnts: &mut Vec<i32>, x: f64) {
    if vals.len() < 3 {
        vals.push(x);
        cnts.push(0);
        return;
    }
    for c in cnts.iter_mut() {
        *c += 1;
    }
    let mut best_idx = 0usize;
    let mut best_cnt = cnts[0];
    for i in 1..cnts.len() {
        if cnts[i] > best_cnt {
            best_cnt = cnts[i];
            best_idx = i;
        }
    }
    vals[best_idx] = x;
    cnts[best_idx] = 0;
}

#[derive(Debug, Clone, PartialEq)]
pub struct BrightnessSyncState {
    pub flags_b200: u8,
    pub br51_curr: i32,
    pub br51_prev: i32,
    pub br_clone_curr: i32,
    pub br_clone_prev: i32,
    pub step_limit: i32,
    pub max_brightness: i32,
    pub last_predicted_light: f64,
    pub lim_small: f64,
    pub lim_large: f64,
    pub sensor_data: f32,
    pub last_sensor_data: f32,
}

/// `brightnessSyncCheck` (`20-residual-neon.md` §1):
/// Uses `f32` subtraction for numerator `(sensor_data - last_sensor_data)` and `f64` for denominator.
pub fn brightness_sync_check(s: &mut BrightnessSyncState) {
    let use_clone = (s.flags_b200 & 0x20) != 0 && s.br_clone_curr >= 1;

    let bdiff = if s.last_predicted_light == (s.sensor_data as f64) {
        0.0
    } else {
        let num = (s.sensor_data - s.last_sensor_data) as f64;
        let den = (s.sensor_data as f64) - s.last_predicted_light;
        num / den
    };

    if use_clone {
        let curr = s.br_clone_curr;
        let prev = s.br_clone_prev;
        let lim = if curr - prev <= 4 * s.step_limit {
            s.lim_small
        } else {
            s.lim_large
        };
        let sdiff = ((curr - prev) as f64) / (curr as f64);
        if sdiff > 0.0 && bdiff > 0.0 && bdiff < sdiff {
            s.br_clone_prev = (lim * (sdiff - bdiff) * (curr as f64) + 1.0 + (prev as f64)) as i32;
        }
    }

    // Both branches update `br51_prev`.
    let curr = s.br51_curr;
    let prev = s.br51_prev;
    let lim = if curr - prev <= s.step_limit {
        s.lim_small
    } else {
        s.lim_large
    };
    let sdiff = ((curr - prev) as f64) / (curr as f64);
    if sdiff > 0.0 && bdiff > 0.0 && bdiff < sdiff {
        s.br51_prev = (lim * (sdiff - bdiff) * (curr as f64) + 1.0 + (prev as f64)) as i32;
    }

    if s.max_brightness < s.br51_prev {
        s.br51_prev = s.max_brightness;
    }
    if s.br_clone_prev > 0x1fff {
        s.br_clone_prev = 0x1fff;
    }
}

/// Assembles `getInputData` payload (`20-residual-neon.md` §6, `21` §3.5).
#[derive(Debug, Clone, PartialEq)]
pub struct ProcessInput {
    /// `[dbv, flatmode, q0_r, q0_g, q0_b, q1_r, q1_g, q1_b, q2_r, q2_g, q2_b, q3_r, q3_g, q3_b]`.
    pub model_input: [f64; 14],
    pub br_clone: f64,
    /// Raw ALS/IR sensor channels converted `f32 -> f64`.
    pub sensor_channels: [f64; 4],
}

pub fn build_input_data(
    br51: i32,
    flatmode: i32,
    quadrants: &[[f64; 3]; 4],
    br_clone: i32,
    raw_sensor_f32: [f32; 4],
) -> ProcessInput {
    let mut model_input = [0.0f64; 14];
    model_input[0] = br51 as f64;
    model_input[1] = flatmode as f64;
    for q in 0..4 {
        model_input[2 + q * 3] = quadrants[q][0];
        model_input[2 + q * 3 + 1] = quadrants[q][1];
        model_input[2 + q * 3 + 2] = quadrants[q][2];
    }
    ProcessInput {
        model_input,
        br_clone: br_clone as f64,
        sensor_channels: [
            raw_sensor_f32[0] as f64,
            raw_sensor_f32[1] as f64,
            raw_sensor_f32[2] as f64,
            raw_sensor_f32[3] as f64,
        ],
    }
}

/// Event-driven lux reporting gate (no heartbeat): reports on first sample after boot/screen-on,
/// when the 5% `gate_triggered` condition fires (only if `f32` bits actually changed), or when
/// `output_lux` diverges meaningfully from the last lux sent to ADSP.
#[inline]
pub fn should_report_lux(last_reported: f32, new_lux: f32, gate_triggered: bool) -> bool {
    if !new_lux.is_finite() {
        return false;
    }
    if last_reported < 0.0 {
        return true;
    }
    // Exact no-op suppression (B1): ADSP already holds this exact bit pattern
    // (compares bits to preserve +0.0 vs -0.0 on the QMI wire).
    if new_lux.to_bits() == last_reported.to_bits() {
        return false;
    }
    if gate_triggered {
        return true;
    }
    let diff = (new_lux - last_reported).abs();
    let thresh = (0.5f32).max(0.02 * last_reported.abs());
    diff > thresh
}

/// Ring-buffer `lowLuxStableFilter`: O(1) insertion without `copy_within`, reuses `mean`
/// directly when `n < 10`, and sums in exact chronological order when full (0-ULP identical).
#[inline]
fn low_lux_stable_filter_inline(
    buf: &mut [f64; 10],
    head: &mut usize,
    len: &mut usize,
    x: f64,
) -> f64 {
    let n = *len;
    if n == 0 {
        buf[0] = x;
        *head = 0;
        *len = 1;
        return x;
    }

    let h = *head;
    let mut sum = 0.0f64;
    if h == 0 || n < 10 {
        for &v in &buf[..n] {
            sum = sum + v;
        }
    } else {
        for &v in &buf[h..10] {
            sum = sum + v;
        }
        for &v in &buf[..h] {
            sum = sum + v;
        }
    }
    let mean = sum / (n as f64);

    let accept = if mean >= 8.0 {
        mean < 20.0 && (x - mean).abs() <= 8.0
    } else {
        (x - mean).abs() <= 10.0
    };

    if !accept {
        *head = 0;
        *len = 0;
        return x;
    }

    if n < 10 {
        buf[n] = x;
        *len = n + 1;
        // Returns mean of the `n` previous items (excluding `x`), identical to `mean`.
        return mean;
    }

    // Ring overwrite oldest slot at `head`, advance `head`, and sum oldest -> newest.
    buf[h] = x;
    let new_h = if h + 1 == 10 { 0 } else { h + 1 };
    *head = new_h;

    let mut out_sum = 0.0f64;
    for &v in &buf[new_h..10] {
        out_sum = out_sum + v;
    }
    for &v in &buf[..new_h] {
        out_sum = out_sum + v;
    }
    out_sum / 10.0
}

/// O(1) FIFO ring equivalent of `updateArray` for 3 slots (mathematically identical to
/// incrementing age counters and evicting the oldest with lowest-index tie-break).
#[inline]
fn update_array_inline(vals: &mut [f64; 3], next: &mut usize, len: &mut usize, x: f64) {
    let n = *len;
    if n < 3 {
        vals[n] = x;
        *len = n + 1;
        return;
    }
    let idx = *next;
    vals[idx] = x;
    *next = if idx == 2 { 0 } else { idx + 1 };
}

#[derive(Debug, Clone)]
pub struct AlsProcessorState {
    pub last_predicted_light: f64,
    pub last_logged_lux: f32,
    pub last_logged_cwb: [f32; 3],
    pub last_reported_lux: f32,
    low_lux_buf: [f64; 10],
    low_lux_head: usize,
    low_lux_len: usize,
    recent_vals: [f64; 3],
    recent_next: usize,
    recent_len: usize,
    cali_row_hint: usize,
    pub has_logged_once: bool,
}

impl Default for AlsProcessorState {
    fn default() -> Self {
        Self {
            last_predicted_light: 0.0,
            last_logged_lux: 0.0,
            last_logged_cwb: [0.0; 3],
            last_reported_lux: -1.0,
            low_lux_buf: [0.0; 10],
            low_lux_head: 0,
            low_lux_len: 0,
            recent_vals: [0.0; 3],
            recent_next: 0,
            recent_len: 0,
            cali_row_hint: 1,
            has_logged_once: false,
        }
    }
}

impl AlsProcessorState {
    /// Mirrors `processSubClassData(0)`: clears filter/recent arrays and resets `last_reported_lux` to `-1.0`.
    pub fn reset_subclass_filters(&mut self) {
        self.recent_len = 0;
        self.recent_next = 0;
        self.low_lux_len = 0;
        self.low_lux_head = 0;
        self.last_reported_lux = -1.0;
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct ProcessOutput {
    pub raw_lux: f32,
    pub filtered_lux: f64,
    pub output_lux: f32,
    pub predicted_calibrated: [f64; 2],
    pub residual_r: f64,
    pub residual_g: f64,
    pub gate_triggered: bool,
}

#[inline]
fn finish_process_als(
    state: &mut AlsProcessorState,
    parse_state: i32,
    cal: [f64; 2],
    coef: &[f64; 7],
    scale: &[f64],
    cwb_rgb: [f64; 3],
) -> ProcessOutput {
    let scale0 = scale.first().copied().unwrap_or(1.0);

    let r0 = (cwb_rgb[0] - cal[0]).max(0.0);
    let g0 = (cwb_rgb[1] - cal[1]).max(0.0);

    let raw_lux: f32 = if parse_state == 5 {
        state.last_predicted_light = r0;
        if cwb_rgb[0] > CWB_SATURATION_THRESHOLD
            || cwb_rgb[1] > CWB_SATURATION_THRESHOLD
            || cwb_rgb[2] > CWB_SATURATION_THRESHOLD
        {
            SATURATED_LUX
        } else {
            let ratio = (g0 / r0) as f32;
            let v = if (coef[6] as f64) <= (ratio as f64) {
                ((coef[3] * r0 + coef[4] * g0) / 25600.0) * coef[5]
            } else {
                ((coef[0] * r0 + coef[1] * g0) / 25600.0) * coef[2]
            };
            let lux = (scale0 * ((v as f32) as f64)) as f32;
            if lux < 0.0 {
                0.0
            } else {
                lux
            }
        }
    } else {
        // Non-normal path (`v11 != 5`, `20-residual-neon.md` §6): `last_predicted_light` unchanged.
        let r = r0 * scale0;
        let g = g0;
        let ratio = (g - r) / (2.0 * r);
        let (a, b) = if ratio > coef[0] {
            (coef[5], coef[6])
        } else {
            (coef[1], coef[2])
        };
        let lux = (((r * a) as f32) as f64 + g * b) as f32;
        if lux < 0.0 {
            0.0
        } else {
            lux
        }
    };

    let cwb_f32 = [cwb_rgb[0] as f32, cwb_rgb[1] as f32, cwb_rgb[2] as f32];
    let gate_triggered = !state.has_logged_once
        || ((raw_lux as f64) - (state.last_logged_lux as f64)).abs()
            > CHANGE_GATE_REL * (state.last_logged_lux as f64).abs()
        || (0..3).any(|k| {
            ((cwb_f32[k] as f64) - (state.last_logged_cwb[k] as f64)).abs()
                > CHANGE_GATE_REL * (state.last_logged_cwb[k] as f64).abs()
        });

    if gate_triggered {
        state.last_logged_lux = raw_lux;
        state.last_logged_cwb = cwb_f32;
        state.has_logged_once = true;
    }

    let filtered_lux = low_lux_stable_filter_inline(
        &mut state.low_lux_buf,
        &mut state.low_lux_head,
        &mut state.low_lux_len,
        raw_lux as f64,
    );
    update_array_inline(
        &mut state.recent_vals,
        &mut state.recent_next,
        &mut state.recent_len,
        filtered_lux,
    );

    // Median-of-3 via 3-compare sorting network (avoids generic slice::sort_by overhead).
    let output_lux = match state.recent_len {
        0 => filtered_lux as f32,
        1 => state.recent_vals[0] as f32,
        2 => ((state.recent_vals[0] + state.recent_vals[1]) * 0.5) as f32,
        _ => {
            let [mut a, mut b, mut c] = state.recent_vals;
            if a.total_cmp(&b).is_gt() {
                std::mem::swap(&mut a, &mut b);
            }
            if b.total_cmp(&c).is_gt() {
                std::mem::swap(&mut b, &mut c);
            }
            if a.total_cmp(&b).is_gt() {
                std::mem::swap(&mut a, &mut b);
            }
            b as f32
        }
    };

    ProcessOutput {
        raw_lux,
        filtered_lux,
        output_lux,
        predicted_calibrated: cal,
        residual_r: r0,
        residual_g: g0,
        gate_triggered,
    }
}

/// Zero-allocation hotpath `process` using the active panel's transposed MLP weights.
#[allow(clippy::too_many_arguments)]
pub fn process_als_active(
    state: &mut AlsProcessorState,
    model: &ActiveWhiteModel,
    parse_state: i32,
    rows_a: &[Vec<f64>],
    rows_b: &[Vec<f64>],
    coef: &[f64; 7],
    scale: &[f64],
    model_input: &[f64; 14],
    cwb_rgb: [f64; 3],
) -> ProcessOutput {
    let dbv = model_input[0] as i32;
    let white = eval_active_white(model, model_input);
    let cal = calibrate_channels_2(rows_a, rows_b, dbv, white, &mut state.cali_row_hint);
    finish_process_als(state, parse_state, cal, coef, scale, cwb_rgb)
}

/// Executes `process` for `parse_state == 5` (normal path) or `parse_state != 5` (`20` §6).
#[allow(clippy::too_many_arguments)]
pub fn process_als(
    state: &mut AlsProcessorState,
    models: &WhiteModels,
    panel: PanelId,
    parse_state: i32,
    rows_a: &[Vec<f64>],
    rows_b: &[Vec<f64>],
    coef: &[f64; 7],
    scale: &[f64],
    model_input: &[f64; 14],
    cwb_rgb: [f64; 3],
) -> ProcessOutput {
    let dbv = model_input[0] as i32;
    let white = eval_white(models, panel, model_input);
    let cal_vec = calibrate_channels(rows_a, rows_b, dbv, &white);
    let cal = [cal_vec[0], cal_vec[1]];
    finish_process_als(state, parse_state, cal, coef, scale, cwb_rgb)
}
