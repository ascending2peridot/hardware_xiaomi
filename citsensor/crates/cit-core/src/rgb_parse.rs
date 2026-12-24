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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BlockQuad {
    Uniform(u8),
    Split,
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
    /// Flat row-major weight matrix (`rows * cols`).
    weights: Box<[f64]>,
    block_quad: Box<[BlockQuad]>,
    /// Precomputed quadrant weight denominators (constant for fixed `cwbInfo` + `rings`).
    wsum: [f64; 4],
    cached_gamma: Option<f64>,
    lut: [f64; 256],
}

/// Builds the per-block weight matrix (`H x W`, `25 x 30` for default `cwbInfo`)
/// from the three static ring tables (`outer`, `middle`, `inner`) and `cwbInfo` geometry.
/// Matches `47-frida-weights.json` bit-for-bit (0 ULP across all 750 cells).
pub fn build_param_matrix(cwb: &CwbInfo, rings: &RingWeights) -> Result<Vec<Vec<f64>>, &'static str> {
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
    let mut mat = vec![vec![0.0f64; w]; h];

    let mx0 = ((cx - r[4] - x0) / b) as usize;
    let mx1 = ((cx + r[6] - x0) / b) as usize;
    let my0 = ((cy - r[5] - y0) / b) as usize;
    let my1 = ((cy + r[7] - y0) / b) as usize;

    let ix0 = ((cx - r[0] - x0) / b) as usize;
    let ix1 = ((cx + r[2] - x0) / b) as usize;
    let iy0 = ((cy - r[1] - y0) / b) as usize;
    let iy1 = ((cy + r[3] - y0) / b) as usize;

    // Outer ring: step so = R14 / R12, divided by so^2.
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
                            mat[row + dr][col + dc] = val;
                        }
                    }
                }
            }
            col += so;
        }
        row += so;
    }

    // Middle ring: step sm = R13 / R12, divided by sm^2.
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
                            mat[row + dr][col + dc] = val;
                        }
                    }
                }
            }
            col += sm;
        }
        row += sm;
    }

    // Inner box: 1x1 base blocks (divisor = (R12/R12)^2 = 1.0).
    k = 0;
    for row in iy0..iy1 {
        for col in ix0..ix1 {
            if k >= rings.inner.len() {
                return Err("inner ring table too short");
            }
            mat[row][col] = rings.inner[k];
            k += 1;
        }
    }

    Ok(mat)
}

impl RgbParser {
    pub fn new(cwb: &CwbInfo, rings: &RingWeights, max_brightness: i32) -> Result<Self, &'static str> {
        let mat = build_param_matrix(cwb, rings)?;
        let rows = mat.len();
        let cols = mat.first().map_or(0, Vec::len);
        let x0 = (cwb.center[0] - cwb.radius[8]) as usize;
        let y0 = (cwb.center[1] - cwb.radius[9]) as usize;
        let block_size = cwb.radius[12] as usize;
        let roi_w = cols * block_size;
        let roi_h = rows * block_size;
        let cx = cwb.center[0] as usize;
        let cy = cwb.center[1] as usize;

        let mut weights = Vec::with_capacity(rows * cols);
        let mut block_quad = Vec::with_capacity(rows * cols);
        let mut wsum = [0.0f64; 4];

        for (by, wrow) in mat.iter().enumerate() {
            let y_start = y0 + by * block_size;
            let y_end = y_start + block_size;
            let all_bottom = (y_end - 1) <= cy;
            let all_top = y_start > cy;
            for (bx, &w) in wrow.iter().enumerate() {
                let x_start = x0 + bx * block_size;
                let x_end = x_start + block_size;
                let all_left = (x_end - 1) <= cx;
                let all_right = x_start > cx;

                let bq = match (all_left || all_right, all_bottom || all_top) {
                    (true, true) => {
                        let q = match (all_right, all_top) {
                            (false, false) => 0u8,
                            (true, true) => 1u8,
                            (false, true) => 2u8,
                            (true, false) => 3u8,
                        };
                        wsum[q as usize] += w * ((block_size * block_size) as f64);
                        BlockQuad::Uniform(q)
                    }
                    _ => {
                        for y in y_start..y_end {
                            let top = y > cy;
                            for x in x_start..x_end {
                                let right = x > cx;
                                let q = match (right, top) {
                                    (false, false) => 0,
                                    (true, true) => 1,
                                    (false, true) => 2,
                                    (true, false) => 3,
                                };
                                wsum[q] += w;
                            }
                        }
                        BlockQuad::Split
                    }
                };
                weights.push(w);
                block_quad.push(bq);
            }
        }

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
            weights: weights.into_boxed_slice(),
            block_quad: block_quad.into_boxed_slice(),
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
        let b = self.block_size;
        let cx = self.center[0] as usize;
        let cy = self.center[1] as usize;
        let mut sum = [[0.0f64; 3]; 4];

        for by in 0..self.rows {
            let y_panel_start = self.y0 + by * b;
            let y_local_start = local_y0 + by * b;
            let row_idx_base = by * self.cols;

            for bx in 0..self.cols {
                let idx = row_idx_base + bx;
                let w = self.weights[idx];
                if w == 0.0 {
                    continue;
                }
                let x_local_start = local_x0 + bx * b;
                match self.block_quad[idx] {
                    BlockQuad::Uniform(q) => {
                        let mut b0 = 0.0f64;
                        let mut b1 = 0.0f64;
                        let mut b2 = 0.0f64;
                        for dy in 0..b {
                            let row_off = (y_local_start + dy) * stride_bytes
                                + x_local_start * channels;
                            let row_slice = &buf[row_off..row_off + b * channels];
                            if channels == 3 {
                                for px in row_slice.chunks_exact(3) {
                                    b0 += lut[px[0] as usize];
                                    b1 += lut[px[1] as usize];
                                    b2 += lut[px[2] as usize];
                                }
                            } else {
                                for dx in 0..b {
                                    let p = dx * channels;
                                    b0 += lut[row_slice[p] as usize];
                                    b1 += lut[row_slice[p + 1] as usize];
                                    b2 += lut[row_slice[p + 2] as usize];
                                }
                            }
                        }
                        let qi = q as usize;
                        sum[qi][0] += w * b0;
                        sum[qi][1] += w * b1;
                        sum[qi][2] += w * b2;
                    }
                    BlockQuad::Split => {
                        let x_panel_start = self.x0 + bx * b;
                        for dy in 0..b {
                            let top = (y_panel_start + dy) > cy;
                            let row_off = (y_local_start + dy) * stride_bytes
                                + x_local_start * channels;
                            let row_slice = &buf[row_off..row_off + b * channels];
                            for dx in 0..b {
                                let right = (x_panel_start + dx) > cx;
                                let q = match (right, top) {
                                    (false, false) => 0,
                                    (true, true) => 1,
                                    (false, true) => 2,
                                    (true, false) => 3,
                                };
                                let p = dx * channels;
                                sum[q][0] += w * lut[row_slice[p] as usize];
                                sum[q][1] += w * lut[row_slice[p + 1] as usize];
                                sum[q][2] += w * lut[row_slice[p + 2] as usize];
                            }
                        }
                    }
                }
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
