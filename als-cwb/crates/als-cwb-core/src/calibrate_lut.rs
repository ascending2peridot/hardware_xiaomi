// SPDX-License-Identifier: Apache-2.0
//! Clean-room `getChannelDataCalibrated`: linear interpolation over 25 calibration
//! rows A (`lightSensorCali.json`) and B (`lightSensorConfig.json`).

/// Exact guard constant observed in `20-residual-neon.md` §5 (`0x1bad8`).
pub const BV_RATIO_EPS: f64 = 1.0000000116860974e-7;

/// Zero-allocation 2-channel calibration with O(1) cached bracket hint (0-ULP identical).
#[inline]
pub fn calibrate_channels_2(
    rows_a: &[Vec<f64>],
    rows_b: &[Vec<f64>],
    dbv: i32,
    input: [f64; 2],
    hint: &mut usize,
) -> [f64; 2] {
    let n = rows_a.len();
    if n <= 1 || rows_b.len() < n {
        return input;
    }

    let br = dbv as f64;
    let interp_at = |i: usize| -> [f64; 2] {
        let ra0 = &rows_a[i - 1];
        let ra1 = &rows_a[i];
        let rb0 = &rows_b[i - 1];
        let rb1 = &rows_b[i];
        let b0 = ra0[0] as i32;
        let b1 = ra1[0] as i32;
        let num = (dbv - b0) as f64;
        let den = (b1 - b0) as f64;
        let mut out = [0.0f64; 2];
        for j in 0..2 {
            let bv = rb0[j + 1] + ((rb1[j + 1] - rb0[j + 1]) * num) / den;
            let av = ra0[j + 1] + ((ra1[j + 1] - ra0[j + 1]) * num) / den;
            let ratio = if bv.abs() > BV_RATIO_EPS {
                av / bv
            } else {
                1.0
            };
            out[j] = ratio * input[j];
        }
        out
    };

    // O(1) fast path: same bracket or immediate neighbor during smooth brightness ramps.
    let h = *hint;
    if h >= 1 && h < n {
        if rows_a[h - 1][0] < br && br <= rows_a[h][0] {
            return interp_at(h);
        }
        if h + 1 < n && rows_a[h][0] < br && br <= rows_a[h + 1][0] {
            *hint = h + 1;
            return interp_at(h + 1);
        }
        if h >= 2 && rows_a[h - 2][0] < br && br <= rows_a[h - 1][0] {
            *hint = h - 1;
            return interp_at(h - 1);
        }
    }

    // O(log N) binary search over monotonic brightness brackets.
    let i = rows_a.partition_point(|row| row[0] < br);
    if i >= 1 && i < n && rows_a[i - 1][0] < br && br <= rows_a[i][0] {
        *hint = i;
        return interp_at(i);
    }

    // Fallback: last calibration row.
    let last_a = &rows_a[n - 1];
    let last_b = &rows_b[n - 1];
    let mut out = [0.0f64; 2];
    for j in 0..2 {
        let av = last_a[j + 1];
        let bv = last_b[j + 1];
        let ratio = if bv.abs() > BV_RATIO_EPS {
            av / bv
        } else {
            1.0
        };
        out[j] = ratio * input[j];
    }
    out
}

/// Calibrates predicted channel vector `input` at display brightness `dbv`.
pub fn calibrate_channels(
    rows_a: &[Vec<f64>],
    rows_b: &[Vec<f64>],
    dbv: i32,
    input: &[f64],
) -> Vec<f64> {
    if rows_a.len() <= 1 || rows_b.len() < rows_a.len() {
        return input.to_vec();
    }

    let br = dbv as f64;
    let mut out = vec![0.0f64; input.len()];

    for i in 1..rows_a.len() {
        let prev_br = rows_a[i - 1][0];
        let curr_br = rows_a[i][0];
        if prev_br < br && br <= curr_br {
            let b0 = prev_br as i32;
            let b1 = curr_br as i32;
            let num = (dbv - b0) as f64;
            let den = (b1 - b0) as f64;
            for j in 0..input.len() {
                let a0 = rows_a[i - 1][j + 1];
                let a1 = rows_a[i][j + 1];
                let b_0 = rows_b[i - 1][j + 1];
                let b_1 = rows_b[i][j + 1];
                let bv = b_0 + ((b_1 - b_0) * num) / den;
                let av = a0 + ((a1 - a0) * num) / den;
                let ratio = if bv.abs() > BV_RATIO_EPS {
                    av / bv
                } else {
                    1.0
                };
                out[j] = ratio * input[j];
            }
            return out;
        }
    }

    // Fallback: last calibration row.
    let last_a = &rows_a[rows_a.len() - 1];
    let last_b = &rows_b[rows_a.len() - 1];
    for j in 0..input.len() {
        let av = last_a[j + 1];
        let bv = last_b[j + 1];
        let ratio = if bv.abs() > BV_RATIO_EPS {
            av / bv
        } else {
            1.0
        };
        out[j] = ratio * input[j];
    }
    out
}
