// SPDX-License-Identifier: Apache-2.0
//! Clean-room `White_test` (Panel B) and `White_test_Sec` (Panel A) MLP evaluator.
//! 14 -> 128 -> 64 -> 32 -> 1 ReLU in f64, non-FMA sequential accumulation,
//! bias added after each neuron's dot product, post-transform `10^((s+alpha)/-100+beta)-1`.

use crate::config::PanelId;
use crate::model_loader::{ActiveMlpWeights, ActiveWhiteModel, MlpWeights, WhiteModels};

#[inline]
fn eval_single_mlp(x: &[f64; 14], m: &MlpWeights) -> f64 {
    let mut h1 = [0.0f64; 128];
    for i in 0..128 {
        // Explicit sequential non-FMA dot product, then add bias.
        let mut acc = (x[0] * m.w1[i]) + 0.0;
        for j in 1..14 {
            let prod = x[j] * m.w1[j * 128 + i];
            acc = acc + prod;
        }
        let v = acc + m.b1[i];
        h1[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut h2 = [0.0f64; 64];
    for i in 0..64 {
        let mut acc = 0.0f64;
        for j in 0..128 {
            let prod = h1[j] * m.w2[j * 64 + i];
            acc = acc + prod;
        }
        let v = acc + m.b2[i];
        h2[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut h3 = [0.0f64; 32];
    for i in 0..32 {
        let mut acc = 0.0f64;
        for j in 0..64 {
            let prod = h2[j] * m.w3[j * 32 + i];
            acc = acc + prod;
        }
        let v = acc + m.b3[i];
        h3[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut s = 0.0f64;
    for j in 0..32 {
        let prod = h3[j] * m.wo[j];
        s = s + prod;
    }
    s
}

#[inline]
fn normalize(input: &[f64; 14], mins: &[f64; 14], maxs: &[f64; 14]) -> [f64; 14] {
    let mut out = [0.0f64; 14];
    for i in 0..14 {
        out[i] = (input[i] - mins[i]) / (maxs[i] - mins[i]);
    }
    out
}

#[inline]
fn post_transform(s: f64, alpha: f64, beta: f64) -> f64 {
    10.0_f64.powf((s + alpha) / -100.0 + beta) - 1.0
}

/// ReLU-sparse SAXPY evaluator (`O(nnz(h) * out)`):
/// - Preserves exact `j = 0..in_dim` summation order (0-ULP identical to `eval_single_mlp`).
/// - Skips all zero ReLU activations in layers 2 and 3 (~40-65% fewer MACs).
/// - Eliminates horizontal loop-carried dependencies so inner loops auto-vectorize (NEON f64x2).
#[inline]
fn eval_saxpy_mlp(x: &[f64; 14], m: &ActiveMlpWeights) -> f64 {
    let mut h1 = [0.0f64; 128];
    let x0 = x[0];
    let row0 = &m.w1[0..128];
    for i in 0..128 {
        h1[i] = (x0 * row0[i]) + 0.0;
    }
    for j in 1..14 {
        let xj = x[j];
        let row = &m.w1[j * 128..(j + 1) * 128];
        for i in 0..128 {
            h1[i] = h1[i] + xj * row[i];
        }
    }
    for i in 0..128 {
        let v = h1[i] + m.b1[i];
        h1[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut h2 = [0.0f64; 64];
    for j in 0..128 {
        let hj = h1[j];
        if hj == 0.0 {
            continue;
        }
        let row = &m.w2[j * 64..(j + 1) * 64];
        for i in 0..64 {
            h2[i] = h2[i] + hj * row[i];
        }
    }
    for i in 0..64 {
        let v = h2[i] + m.b2[i];
        h2[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut h3 = [0.0f64; 32];
    for j in 0..64 {
        let hj = h2[j];
        if hj == 0.0 {
            continue;
        }
        let row = &m.w3[j * 32..(j + 1) * 32];
        for i in 0..32 {
            h3[i] = h3[i] + hj * row[i];
        }
    }
    for i in 0..32 {
        let v = h3[i] + m.b3[i];
        h3[i] = if v > 0.0 { v } else { 0.0 };
    }

    let mut s = 0.0f64;
    for j in 0..32 {
        let hj = h3[j];
        if hj != 0.0 {
            s = s + hj * m.wo[j];
        }
    }
    s
}

/// Fast ReLU-sparse SAXPY evaluator for the active panel's MLP weights (0-ULP identical).
pub fn eval_active_white(model: &ActiveWhiteModel, input: &[f64; 14]) -> [f64; 2] {
    let mut x = [0.0f64; 14];
    for i in 0..14 {
        x[i] = (input[i] - model.mins[i]) / model.span[i];
    }
    let s0 = eval_saxpy_mlp(&x, &model.ch0);
    let s1 = eval_saxpy_mlp(&x, &model.ch1);
    let ab = &model.alpha_beta;
    [
        post_transform(s0, ab[0], ab[1]),
        post_transform(s1, ab[2], ab[3]),
    ]
}

/// Evaluates `White_test` (Panel B) or `White_test_Sec` (Panel A) returning `[ch0, ch1]`.
pub fn eval_white(models: &WhiteModels, panel: PanelId, input: &[f64; 14]) -> [f64; 2] {
    let (maxs, ab, mlp0, mlp1) = match panel {
        PanelId::PanelB => (
            &models.maxs_panel_b,
            &models.alpha_beta_b,
            &models.panel_b_ch0,
            &models.panel_b_ch1,
        ),
        PanelId::PanelA => (
            &models.maxs_panel_a,
            &models.alpha_beta_a,
            &models.panel_a_ch0,
            &models.panel_a_ch1,
        ),
    };
    let x = normalize(input, &models.mins, maxs);
    let s0 = eval_single_mlp(&x, mlp0);
    let s1 = eval_single_mlp(&x, mlp1);
    [
        post_transform(s0, ab[0], ab[1]),
        post_transform(s1, ab[2], ab[3]),
    ]
}
