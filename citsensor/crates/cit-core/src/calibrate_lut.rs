// SPDX-License-Identifier: Apache-2.0
//! Clean-room `getChannelDataCalibrated`: linear interpolation over 25 calibration
//! rows A (`lightSensorCali.json`) and B (`lightSensorConfig.json`).

/// Exact guard constant observed in `20-residual-neon.md` §5 (`0x1bad8`).
pub const BV_RATIO_EPS: f64 = 1.0000000116860974e-7;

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
