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

#[derive(Debug, Clone)]
pub struct RgbParser {
    pub center: [i32; 2],
    pub radius: [i32; 15],
    pub pow_para: [f64; 2],
    pub max_brightness: i32,
    pub x0: usize,
    pub y0: usize,
    pub block_size: usize,
    pub weights: Vec<Vec<f64>>,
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
        let weights = build_param_matrix(cwb, rings)?;
        let x0 = (cwb.center[0] - cwb.radius[8]) as usize;
        let y0 = (cwb.center[1] - cwb.radius[9]) as usize;
        let block_size = cwb.radius[12] as usize;
        Ok(Self {
            center: cwb.center,
            radius: cwb.radius,
            pow_para: cwb.pow_para,
            max_brightness,
            x0,
            y0,
            block_size,
            weights,
            cached_gamma: None,
            lut: [0.0f64; 256],
        })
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

    /// Updates the 256-entry LUT only when `gamma` changes (0-ULP exact cache).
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
        if channels < 3 {
            return Err("frame must have at least 3 channels");
        }
        let rows = self.weights.len();
        let cols = self.weights.first().map_or(0, Vec::len);
        let roi_w = cols * self.block_size;
        let roi_h = rows * self.block_size;
        if self.x0 + roi_w > width || self.y0 + roi_h > height {
            return Err("ROI out of frame bounds");
        }
        let stride = width
            .checked_mul(channels)
            .ok_or("frame stride overflow")?;
        let needed = (self.y0 + roi_h)
            .checked_mul(stride)
            .ok_or("frame size overflow")?;
        if frame.len() < needed {
            return Err("frame buffer too small");
        }

        self.ensure_lut(brightness);
        let quadrants = self.accumulate_quadrants(|x, y| {
            let off = y * stride + x * channels;
            [frame[off], frame[off + 1], frame[off + 2]]
        });
        Ok(RgbParseResult {
            timestamp_ns,
            quadrants,
        })
    }

    /// Parses state-5 RGB quadrants directly from a cropped ROI buffer starting at `(x0, y0)`.
    pub fn parse_roi_state5(
        &mut self,
        brightness: i32,
        timestamp_ns: u64,
        roi: &[u8],
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        if channels < 3 {
            return Err("ROI must have at least 3 channels");
        }
        let rows = self.weights.len();
        let cols = self.weights.first().map_or(0, Vec::len);
        let roi_w = cols * self.block_size;
        let roi_h = rows * self.block_size;
        let stride = roi_w * channels;
        if roi.len() < roi_h * stride {
            return Err("ROI buffer too small");
        }

        self.ensure_lut(brightness);
        let x0 = self.x0;
        let y0 = self.y0;
        let quadrants = self.accumulate_quadrants(|x, y| {
            let off = (y - y0) * stride + (x - x0) * channels;
            [roi[off], roi[off + 1], roi[off + 2]]
        });
        Ok(RgbParseResult {
            timestamp_ns,
            quadrants,
        })
    }

    fn accumulate_quadrants<F>(&self, pixel_at: F) -> [[f64; 3]; 4]
    where
        F: Fn(usize, usize) -> [u8; 3],
    {
        let mut sum = [[0.0f64; 3]; 4];
        let mut wsum = [0.0f64; 4];
        let cx = self.center[0] as usize;
        let cy = self.center[1] as usize;
        let b = self.block_size;

        for (by, wrow) in self.weights.iter().enumerate() {
            let y_start = self.y0 + by * b;
            for (bx, &w) in wrow.iter().enumerate() {
                let x_start = self.x0 + bx * b;
                // Exact loop order: x outer, y inner, non-FMA multiply-then-add.
                for x in x_start..(x_start + b) {
                    let right = x > cx;
                    for y in y_start..(y_start + b) {
                        let top = y > cy;
                        // Output row order: (left,bottom)=0, (right,top)=1, (left,top)=2, (right,bottom)=3
                        let q = match (right, top) {
                            (false, false) => 0,
                            (true, true) => 1,
                            (false, true) => 2,
                            (true, false) => 3,
                        };
                        let px = pixel_at(x, y);
                        for c in 0..3 {
                            let prod = w * self.lut[px[c] as usize];
                            sum[q][c] = sum[q][c] + prod;
                        }
                        wsum[q] = wsum[q] + w;
                    }
                }
            }
        }

        let mut out = [[0.0f64; 3]; 4];
        for q in 0..4 {
            if wsum[q] != 0.0 {
                for c in 0..3 {
                    out[q][c] = sum[q][c] / wsum[q];
                }
            }
        }
        out
    }
}
