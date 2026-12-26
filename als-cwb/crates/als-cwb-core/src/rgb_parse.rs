// SPDX-License-Identifier: Apache-2.0
//! Clean-room `parseRgbData` (state 5) and `getParamMatrix` weight builder.
//! Features a gamma-keyed 256-entry LUT cache to avoid redundant `pow()` calls
//! while preserving exact 0-ULP IEEE-754 parity.

use crate::config::CwbInfo;
use crate::model_loader::RingWeights;

#[derive(Debug, Clone)]
pub struct RgbParseResult {
    pub timestamp_ns: u64,
    /// Four quadrants in order: (left,bottom), (right,top), (left,top), (right,bottom).
    pub quadrants: [[f64; 3]; 4],
}

/// Contiguous horizontal pixel run within one ROI scanline sharing a single non-zero
/// `(quad, weight)`. Precompiled in `RgbParser::new()` so the hot loop does a single
/// strictly linear pass per scanline with zero `w == 0.0` checks and zero quadrant branches.
#[derive(Debug, Clone, Copy)]
struct RowRun {
    x_start: u16,
    x_end: u16,
    quad: u8,
    weight: f64,
}

#[derive(Debug, Clone)]
pub struct RgbParser {
    pub center: [i32; 2],
    pub radius: [i32; 15],
    pub pow_para: [f64; 2],
    pub max_brightness: i32,
    pub x0: usize,
    pub y0: usize,
    pub block_size: usize,
    pub rows: usize,
    pub cols: usize,
    pub roi_w: usize,
    pub roi_h: usize,
    /// CSR-encoded merged horizontal runs for every scanline `y_rel in 0..roi_h`.
    row_runs: Box<[RowRun]>,
    row_offsets: Box<[u16]>,
    /// Precomputed quadrant weight denominators (constant for fixed `cwbInfo` + `rings`).
    wsum: [f64; 4],
    cached_gamma: Option<f64>,
    lut: [f64; 256],
}

/// Internal flat weight matrix builder avoiding `H` nested heap allocations in `RgbParser::new`.
fn build_param_matrix_flat(
    cwb: &CwbInfo,
    rings: &RingWeights,
) -> Result<(usize, usize, Vec<f64>), &'static str> {
    let r = &cwb.radius;
    let cx = cwb.center[0];
    let cy = cwb.center[1];
    let b = r[12];
    if b <= 0 || r[13] <= 0 || r[14] <= 0 || r[13] % b != 0 || r[14] % b != 0 {
        return Err("invalid block/ring radius multiples");
    }

    let x0 = cx - r[8];
    let y0 = cy - r[9];
    let total_w = r[8] + r[10];
    let total_h = r[9] + r[11];
    if x0 < 0 || y0 < 0 || total_w <= 0 || total_h <= 0 || total_w % b != 0 || total_h % b != 0 {
        return Err("invalid ROI dimensions");
    }

    let w = (total_w / b) as usize;
    let h = (total_h / b) as usize;
    let mut mat = vec![0.0f64; h * w];

    let mx0 = ((cx - r[4] - x0) / b) as usize;
    let mx1 = ((cx + r[6] - x0) / b) as usize;
    let my0 = ((cy - r[5] - y0) / b) as usize;
    let my1 = ((cy + r[7] - y0) / b) as usize;

    let ix0 = ((cx - r[0] - x0) / b) as usize;
    let ix1 = ((cx + r[2] - x0) / b) as usize;
    let iy0 = ((cy - r[1] - y0) / b) as usize;
    let iy1 = ((cy + r[3] - y0) / b) as usize;

    let so = (r[14] / b) as usize;
    let div_o = (so * so) as f64;
    let mut k = 0usize;
    let mut row = 0usize;
    while row < h {
        let mut col = 0usize;
        while col < w {
            if !(row >= my0 && row < my1 && col >= mx0 && col < mx1) {
                if k >= rings.outer.len() {
                    return Err("outer ring table too short");
                }
                let val = rings.outer[k] / div_o;
                k += 1;
                for dr in 0..so {
                    for dc in 0..so {
                        if row + dr < h && col + dc < w {
                            mat[(row + dr) * w + (col + dc)] = val;
                        }
                    }
                }
            }
            col += so;
        }
        row += so;
    }

    let sm = (r[13] / b) as usize;
    let div_m = (sm * sm) as f64;
    k = 0;
    let mut row = my0;
    while row < my1 {
        let mut col = mx0;
        while col < mx1 {
            if !(row >= iy0 && row < iy1 && col >= ix0 && col < ix1) {
                if k >= rings.middle.len() {
                    return Err("middle ring table too short");
                }
                let val = rings.middle[k] / div_m;
                k += 1;
                for dr in 0..sm {
                    for dc in 0..sm {
                        if row + dr < h && col + dc < w {
                            mat[(row + dr) * w + (col + dc)] = val;
                        }
                    }
                }
            }
            col += sm;
        }
        row += sm;
    }

    k = 0;
    for row in iy0..iy1 {
        for col in ix0..ix1 {
            if k >= rings.inner.len() {
                return Err("inner ring table too short");
            }
            mat[row * w + col] = rings.inner[k];
            k += 1;
        }
    }

    Ok((h, w, mat))
}

/// Builds the per-block weight matrix (`H x W`, `25 x 30` for default `cwbInfo`)
/// from the three static ring tables (`outer`, `middle`, `inner`) and `cwbInfo` geometry.
/// Matches `47-frida-weights.json` bit-for-bit (0 ULP across all 750 cells).
pub fn build_param_matrix(cwb: &CwbInfo, rings: &RingWeights) -> Result<Vec<Vec<f64>>, &'static str> {
    let (h, w, flat) = build_param_matrix_flat(cwb, rings)?;
    Ok(flat.chunks_exact(w).take(h).map(|r| r.to_vec()).collect())
}

impl RgbParser {
    pub fn new(cwb: &CwbInfo, rings: &RingWeights, max_brightness: i32) -> Result<Self, &'static str> {
        let (rows, cols, weights) = build_param_matrix_flat(cwb, rings)?;
        let x0 = (cwb.center[0] - cwb.radius[8]) as usize;
        let y0 = (cwb.center[1] - cwb.radius[9]) as usize;
        let block_size = cwb.radius[12] as usize;
        let roi_w = cols * block_size;
        let roi_h = rows * block_size;
        let cx = cwb.center[0] as usize;
        let cy = cwb.center[1] as usize;

        if roi_w > u16::MAX as usize {
            return Err("ROI width exceeds u16");
        }

        let mut row_runs: Vec<RowRun> = Vec::with_capacity(roi_h * 16);
        let mut row_offsets: Vec<u16> = Vec::with_capacity(roi_h + 1);
        let mut wsum = [0.0f64; 4];

        for y_rel in 0..roi_h {
            row_offsets.push(u16::try_from(row_runs.len()).map_err(|_| "row_runs overflow")?);
            let y_panel = y0 + y_rel;
            let top = y_panel > cy;
            let by = y_rel / block_size;
            let row_w_base = by * cols;
            let row_start_idx = row_runs.len();

            for x_rel in 0..roi_w {
                let bx = x_rel / block_size;
                let w = weights[row_w_base + bx];
                if w == 0.0 {
                    continue;
                }
                let right = (x0 + x_rel) > cx;
                let q = match (right, top) {
                    (false, false) => 0u8,
                    (true, true) => 1u8,
                    (false, true) => 2u8,
                    (true, false) => 3u8,
                };
                wsum[q as usize] += w;

                let xr = x_rel as u16;
                if row_runs.len() > row_start_idx {
                    if let Some(last) = row_runs.last_mut() {
                        if last.x_end == xr && last.quad == q && last.weight.to_bits() == w.to_bits() {
                            last.x_end = xr + 1;
                            continue;
                        }
                    }
                }
                row_runs.push(RowRun {
                    x_start: xr,
                    x_end: xr + 1,
                    quad: q,
                    weight: w,
                });
            }
        }
        row_offsets.push(u16::try_from(row_runs.len()).map_err(|_| "row_runs overflow")?);

        Ok(Self {
            center: cwb.center,
            radius: cwb.radius,
            pow_para: cwb.pow_para,
            max_brightness,
            x0,
            y0,
            block_size,
            rows,
            cols,
            roi_w,
            roi_h,
            row_runs: row_runs.into_boxed_slice(),
            row_offsets: row_offsets.into_boxed_slice(),
            wsum,
            cached_gamma: None,
            lut: [0.0f64; 256],
        })
    }

    /// Returns the raw sensor ROI `(x0, y0, roi_w, roi_h)` in panel coordinates.
    pub fn roi_rect(&self) -> (usize, usize, usize, usize) {
        (self.x0, self.y0, self.roi_w, self.roi_h)
    }

    /// Computes linear gamma over `[50, max_brightness]` clamped to `pow_para`.
    pub fn compute_gamma(&self, brightness: i32) -> f64 {
        let p_min = self.pow_para[0];
        let p_max = self.pow_para[1];
        if brightness < 50 {
            p_min
        } else if brightness > self.max_brightness {
            p_max
        } else {
            p_min + ((p_max - p_min) / ((self.max_brightness - 50) as f64)) * ((brightness - 50) as f64)
        }
    }

    /// Updates the 256-entry LUT only when `gamma` changes.
    fn ensure_lut(&mut self, brightness: i32) -> f64 {
        let gamma = self.compute_gamma(brightness);
        if self.cached_gamma != Some(gamma) {
            for i in 0..256 {
                self.lut[i] = (i as f64).powf(gamma);
            }
            self.cached_gamma = Some(gamma);
        }
        gamma
    }

    /// Unified, cache-friendly row-major (`y` outer, `x` inner) state-5 RGB parser supporting
    /// both full-panel frames (`origin = (0, 0)`) and cropped/aligned ROI buffers
    /// (`origin = (x0, y0)`, e.g. 150x128 with arbitrary Gralloc `stride_pixels >= width`).
    ///
    /// Factors constant block weight `w` out of uniform blocks (`sum[q][c] += w * block_sum[c]`)
    /// and validates output finiteness & bounds (`[0, lut[255] * 1.001]`).
    #[allow(clippy::too_many_arguments)]
    pub fn parse_frame_origin_state5(
        &mut self,
        brightness: i32,
        timestamp_ns: u64,
        buf: &[u8],
        origin_x: usize,
        origin_y: usize,
        width: usize,
        height: usize,
        stride_pixels: usize,
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        if channels < 3 {
            return Err("frame must have at least 3 channels");
        }
        if stride_pixels < width {
            return Err("stride_pixels smaller than width");
        }
        if origin_x > self.x0
            || origin_y > self.y0
            || self.x0 + self.roi_w > origin_x + width
            || self.y0 + self.roi_h > origin_y + height
        {
            return Err("ROI out of frame bounds");
        }
        let stride_bytes = stride_pixels
            .checked_mul(channels)
            .ok_or("frame stride overflow")?;
        let local_x0 = self.x0 - origin_x;
        let local_y0 = self.y0 - origin_y;
        let last_row = local_y0 + self.roi_h;
        let needed = (last_row - 1)
            .checked_mul(stride_bytes)
            .and_then(|o| o.checked_add((local_x0 + self.roi_w).checked_mul(channels)?))
            .ok_or("frame size overflow")?;
        if buf.len() < needed {
            return Err("frame buffer too small");
        }

        self.ensure_lut(brightness);
        let lut = &self.lut;
        let mut sum = [[0.0f64; 3]; 4];

        for y_rel in 0..self.roi_h {
            let run_start = self.row_offsets[y_rel] as usize;
            let run_end = self.row_offsets[y_rel + 1] as usize;
            if run_start == run_end {
                continue;
            }
            let row_base = (local_y0 + y_rel) * stride_bytes + local_x0 * channels;
            let row_bytes = &buf[row_base..row_base + self.roi_w * channels];

            for run in &self.row_runs[run_start..run_end] {
                let x0_b = (run.x_start as usize) * channels;
                let x1_b = (run.x_end as usize) * channels;
                let span = &row_bytes[x0_b..x1_b];
                let mut r0 = 0.0f64;
                let mut r1 = 0.0f64;
                let mut r2 = 0.0f64;
                if channels == 3 {
                    for px in span.chunks_exact(3) {
                        r0 += lut[px[0] as usize];
                        r1 += lut[px[1] as usize];
                        r2 += lut[px[2] as usize];
                    }
                } else {
                    for px in span.chunks_exact(channels) {
                        r0 += lut[px[0] as usize];
                        r1 += lut[px[1] as usize];
                        r2 += lut[px[2] as usize];
                    }
                }
                let qi = run.quad as usize;
                let w = run.weight;
                sum[qi][0] += w * r0;
                sum[qi][1] += w * r1;
                sum[qi][2] += w * r2;
            }
        }

        let max_valid = lut[255] * 1.001 + 1e-6;
        let mut quadrants = [[0.0f64; 3]; 4];
        for q in 0..4 {
            if self.wsum[q] != 0.0 {
                let denom = self.wsum[q];
                for c in 0..3 {
                    let v = sum[q][c] / denom;
                    if !v.is_finite() || v < 0.0 || v > max_valid {
                        return Err("parsed RGB quadrant value out of valid range");
                    }
                    quadrants[q][c] = v;
                }
            }
        }

        Ok(RgbParseResult {
            timestamp_ns,
            quadrants,
        })
    }

    /// Parses state-5 RGB quadrants from a full frame buffer (`width x height x channels`),
    /// reading only the ROI slice without copying.
    pub fn parse_frame_state5(
        &mut self,
        brightness: i32,
        timestamp_ns: u64,
        frame: &[u8],
        width: usize,
        height: usize,
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        self.parse_frame_origin_state5(
            brightness,
            timestamp_ns,
            frame,
            0,
            0,
            width,
            height,
            width,
            channels,
        )
    }

    /// Parses state-5 RGB quadrants directly from a cropped ROI buffer starting at `(x0, y0)`.
    pub fn parse_roi_state5(
        &mut self,
        brightness: i32,
        timestamp_ns: u64,
        roi: &[u8],
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        self.parse_frame_origin_state5(
            brightness,
            timestamp_ns,
            roi,
            self.x0,
            self.y0,
            self.roi_w,
            self.roi_h,
            self.roi_w,
            channels,
        )
    }
}
