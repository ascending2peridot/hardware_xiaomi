// SPDX-License-Identifier: Apache-2.0
//! Loader for compact binary board model files (`citsensor_white_model.bin` and
//! `citsensor_rgb_geom.bin`) installed under `/odm/etc/sensors/config/`.
//! Performs magic, version, length, and IEEE CRC-32 verification.

use crate::config::PanelId;
use std::fmt;
use std::fs;
use std::path::Path;

pub const WHITE_MODEL_MAGIC: &[u8; 8] = b"CITWMDL1";
pub const RGB_GEOM_MAGIC: &[u8; 8] = b"CITRGEOM";
pub const MODEL_FORMAT_VERSION: u32 = 1;
const HEADER_LEN: usize = 32;

pub const MLP_W1_LEN: usize = 14 * 128;
pub const MLP_B1_LEN: usize = 128;
pub const MLP_W2_LEN: usize = 128 * 64;
pub const MLP_B2_LEN: usize = 64;
pub const MLP_W3_LEN: usize = 64 * 32;
pub const MLP_B3_LEN: usize = 32;
pub const MLP_WO_LEN: usize = 32;
const SINGLE_MLP_FLOATS: usize =
    MLP_W1_LEN + MLP_B1_LEN + MLP_W2_LEN + MLP_B2_LEN + MLP_W3_LEN + MLP_B3_LEN + MLP_WO_LEN;

#[derive(Debug, Clone)]
pub struct MlpWeights {
    pub w1: Vec<f64>,
    pub b1: Vec<f64>,
    pub w2: Vec<f64>,
    pub b2: Vec<f64>,
    pub w3: Vec<f64>,
    pub b3: Vec<f64>,
    pub wo: Vec<f64>,
}

/// Cache-friendly row-major (`[out][in]`) MLP weights for the active physical panel only.
/// Preserves exact `j = 0..in_dim` summation order (0-ULP identical to `MlpWeights`)
/// while turning 256..1024 B strided reads into sequential L1 cache-line scans.
#[derive(Debug, Clone)]
pub struct TransposedMlpWeights {
    pub w1_t: Box<[f64]>, // [128][14]
    pub b1: [f64; 128],
    pub w2_t: Box<[f64]>, // [64][128]
    pub b2: [f64; 64],
    pub w3_t: Box<[f64]>, // [32][64]
    pub b3: [f64; 32],
    pub wo: [f64; 32],
}

impl TransposedMlpWeights {
    pub fn from_column_major(m: &MlpWeights) -> Self {
        let mut w1_t = vec![0.0f64; MLP_W1_LEN];
        for i in 0..128 {
            for j in 0..14 {
                w1_t[i * 14 + j] = m.w1[j * 128 + i];
            }
        }
        let mut w2_t = vec![0.0f64; MLP_W2_LEN];
        for i in 0..64 {
            for j in 0..128 {
                w2_t[i * 128 + j] = m.w2[j * 64 + i];
            }
        }
        let mut w3_t = vec![0.0f64; MLP_W3_LEN];
        for i in 0..32 {
            for j in 0..64 {
                w3_t[i * 64 + j] = m.w3[j * 32 + i];
            }
        }
        let mut b1 = [0.0f64; 128];
        b1.copy_from_slice(&m.b1);
        let mut b2 = [0.0f64; 64];
        b2.copy_from_slice(&m.b2);
        let mut b3 = [0.0f64; 32];
        b3.copy_from_slice(&m.b3);
        let mut wo = [0.0f64; 32];
        wo.copy_from_slice(&m.wo);
        Self {
            w1_t: w1_t.into_boxed_slice(),
            b1,
            w2_t: w2_t.into_boxed_slice(),
            b2,
            w3_t: w3_t.into_boxed_slice(),
            b3,
            wo,
        }
    }
}

/// Active-panel-only MLP bundle (~197 KB instead of ~394 KB for both panels).
#[derive(Debug, Clone)]
pub struct ActiveWhiteModel {
    pub panel: PanelId,
    pub mins: [f64; 14],
    pub span: [f64; 14], // maxs[i] - mins[i]
    pub alpha_beta: [f64; 4],
    pub ch0: TransposedMlpWeights,
    pub ch1: TransposedMlpWeights,
}

#[derive(Debug, Clone)]
pub struct WhiteModels {
    pub mins: [f64; 14],
    pub maxs_panel_b: [f64; 14],
    pub maxs_panel_a: [f64; 14],
    /// `[alpha0, beta0, alpha1, beta1]` for Panel B (`White_test`).
    pub alpha_beta_b: [f64; 4],
    /// `[alpha0, beta0, alpha1, beta1]` for Panel A (`White_test_Sec`).
    pub alpha_beta_a: [f64; 4],
    pub panel_b_ch0: MlpWeights,
    pub panel_b_ch1: MlpWeights,
    pub panel_a_ch0: MlpWeights,
    pub panel_a_ch1: MlpWeights,
}

impl WhiteModels {
    pub fn into_active(self, panel: PanelId) -> ActiveWhiteModel {
        let (maxs, alpha_beta, m0, m1) = match panel {
            PanelId::PanelB => (
                self.maxs_panel_b,
                self.alpha_beta_b,
                self.panel_b_ch0,
                self.panel_b_ch1,
            ),
            PanelId::PanelA => (
                self.maxs_panel_a,
                self.alpha_beta_a,
                self.panel_a_ch0,
                self.panel_a_ch1,
            ),
        };
        let mut span = [0.0f64; 14];
        for i in 0..14 {
            span[i] = maxs[i] - self.mins[i];
        }
        ActiveWhiteModel {
            panel,
            mins: self.mins,
            span,
            alpha_beta,
            ch0: TransposedMlpWeights::from_column_major(&m0),
            ch1: TransposedMlpWeights::from_column_major(&m1),
        }
    }
}

#[derive(Debug, Clone)]
pub struct RingWeights {
    pub outer: Vec<f64>,
    pub middle: Vec<f64>,
    pub inner: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct RgbGeomTables {
    pub panel_b: RingWeights,
    pub panel_a: RingWeights,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ModelError {
    Io(String),
    Truncated,
    BadMagic,
    UnsupportedVersion(u32),
    LengthMismatch { expected: usize, actual: usize },
    ChecksumMismatch { expected: u32, actual: u32 },
    InvalidFloat,
}

impl fmt::Display for ModelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ModelError::Io(e) => write!(f, "model I/O error: {e}"),
            ModelError::Truncated => write!(f, "model binary truncated"),
            ModelError::BadMagic => write!(f, "model binary magic mismatch"),
            ModelError::UnsupportedVersion(v) => write!(f, "unsupported model version {v}"),
            ModelError::LengthMismatch { expected, actual } => {
                write!(f, "model payload length mismatch: expected {expected}, got {actual}")
            }
            ModelError::ChecksumMismatch { expected, actual } => write!(
                f,
                "model CRC-32 mismatch: expected 0x{expected:08x}, got 0x{actual:08x}"
            ),
            ModelError::InvalidFloat => write!(f, "non-finite float in model data"),
        }
    }
}

impl std::error::Error for ModelError {}

pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320 & mask);
        }
    }
    !crc
}

fn verify_header<'a>(bytes: &'a [u8], expected_magic: &[u8; 8]) -> Result<&'a [u8], ModelError> {
    if bytes.len() < HEADER_LEN {
        return Err(ModelError::Truncated);
    }
    if &bytes[0..8] != expected_magic {
        return Err(ModelError::BadMagic);
    }
    let version = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    if version != MODEL_FORMAT_VERSION {
        return Err(ModelError::UnsupportedVersion(version));
    }
    let payload_len = u32::from_le_bytes(bytes[16..20].try_into().unwrap()) as usize;
    let expected_crc = u32::from_le_bytes(bytes[20..24].try_into().unwrap());
    let payload = &bytes[HEADER_LEN..];
    if payload.len() != payload_len {
        return Err(ModelError::LengthMismatch {
            expected: payload_len,
            actual: payload.len(),
        });
    }
    let actual_crc = crc32_ieee(payload);
    if actual_crc != expected_crc {
        return Err(ModelError::ChecksumMismatch {
            expected: expected_crc,
            actual: actual_crc,
        });
    }
    Ok(payload)
}

struct Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn read_u32(&mut self) -> Result<u32, ModelError> {
        if self.pos + 4 > self.buf.len() {
            return Err(ModelError::Truncated);
        }
        let v = u32::from_le_bytes(self.buf[self.pos..self.pos + 4].try_into().unwrap());
        self.pos += 4;
        Ok(v)
    }

    fn read_f64_vec(&mut self, count: usize) -> Result<Vec<f64>, ModelError> {
        let byte_len = count.checked_mul(8).ok_or(ModelError::Truncated)?;
        if self.pos + byte_len > self.buf.len() {
            return Err(ModelError::Truncated);
        }
        let mut out = Vec::with_capacity(count);
        for chunk in self.buf[self.pos..self.pos + byte_len].chunks_exact(8) {
            let v = f64::from_le_bytes(chunk.try_into().unwrap());
            if !v.is_finite() {
                return Err(ModelError::InvalidFloat);
            }
            out.push(v);
        }
        self.pos += byte_len;
        Ok(out)
    }

    fn read_f64_array<const N: usize>(&mut self) -> Result<[f64; N], ModelError> {
        let byte_len = N.checked_mul(8).ok_or(ModelError::Truncated)?;
        if self.pos + byte_len > self.buf.len() {
            return Err(ModelError::Truncated);
        }
        let mut arr = [0.0f64; N];
        for (dst, chunk) in arr
            .iter_mut()
            .zip(self.buf[self.pos..self.pos + byte_len].chunks_exact(8))
        {
            let v = f64::from_le_bytes(chunk.try_into().unwrap());
            if !v.is_finite() {
                return Err(ModelError::InvalidFloat);
            }
            *dst = v;
        }
        self.pos += byte_len;
        Ok(arr)
    }

    fn skip_f64s(&mut self, count: usize) -> Result<(), ModelError> {
        let byte_len = count.checked_mul(8).ok_or(ModelError::Truncated)?;
        if self.pos + byte_len > self.buf.len() {
            return Err(ModelError::Truncated);
        }
        self.pos += byte_len;
        Ok(())
    }

    fn read_transposed_matrix(
        &mut self,
        in_dim: usize,
        out_dim: usize,
    ) -> Result<Box<[f64]>, ModelError> {
        let count = in_dim.checked_mul(out_dim).ok_or(ModelError::Truncated)?;
        let byte_len = count.checked_mul(8).ok_or(ModelError::Truncated)?;
        if self.pos + byte_len > self.buf.len() {
            return Err(ModelError::Truncated);
        }
        let mut out = vec![0.0f64; count].into_boxed_slice();
        let src = &self.buf[self.pos..self.pos + byte_len];
        for j in 0..in_dim {
            let row_base = j * out_dim;
            for i in 0..out_dim {
                let off = (row_base + i) * 8;
                let v = f64::from_le_bytes(src[off..off + 8].try_into().unwrap());
                if !v.is_finite() {
                    return Err(ModelError::InvalidFloat);
                }
                out[i * in_dim + j] = v;
            }
        }
        self.pos += byte_len;
        Ok(out)
    }

    fn read_transposed_mlp(&mut self) -> Result<TransposedMlpWeights, ModelError> {
        Ok(TransposedMlpWeights {
            w1_t: self.read_transposed_matrix(14, 128)?,
            b1: self.read_f64_array::<128>()?,
            w2_t: self.read_transposed_matrix(128, 64)?,
            b2: self.read_f64_array::<64>()?,
            w3_t: self.read_transposed_matrix(64, 32)?,
            b3: self.read_f64_array::<32>()?,
            wo: self.read_f64_array::<32>()?,
        })
    }

    fn read_mlp(&mut self) -> Result<MlpWeights, ModelError> {
        Ok(MlpWeights {
            w1: self.read_f64_vec(MLP_W1_LEN)?,
            b1: self.read_f64_vec(MLP_B1_LEN)?,
            w2: self.read_f64_vec(MLP_W2_LEN)?,
            b2: self.read_f64_vec(MLP_B2_LEN)?,
            w3: self.read_f64_vec(MLP_W3_LEN)?,
            b3: self.read_f64_vec(MLP_B3_LEN)?,
            wo: self.read_f64_vec(MLP_WO_LEN)?,
        })
    }

    fn read_rings(&mut self) -> Result<RingWeights, ModelError> {
        let outer_len = self.read_u32()? as usize;
        let mid_len = self.read_u32()? as usize;
        let inner_len = self.read_u32()? as usize;
        Ok(RingWeights {
            outer: self.read_f64_vec(outer_len)?,
            middle: self.read_f64_vec(mid_len)?,
            inner: self.read_f64_vec(inner_len)?,
        })
    }
}

pub fn load_white_models_bytes(bytes: &[u8]) -> Result<WhiteModels, ModelError> {
    let payload = verify_header(bytes, WHITE_MODEL_MAGIC)?;
    let mut r = Reader {
        buf: payload,
        pos: 0,
    };
    let mins = r.read_f64_array::<14>()?;
    let maxs_panel_b = r.read_f64_array::<14>()?;
    let maxs_panel_a = r.read_f64_array::<14>()?;
    let alpha_beta_b = r.read_f64_array::<4>()?;
    let alpha_beta_a = r.read_f64_array::<4>()?;
    let panel_b_ch0 = r.read_mlp()?;
    let panel_b_ch1 = r.read_mlp()?;
    let panel_a_ch0 = r.read_mlp()?;
    let panel_a_ch1 = r.read_mlp()?;
    if r.pos != payload.len() {
        return Err(ModelError::LengthMismatch {
            expected: r.pos,
            actual: payload.len(),
        });
    }
    Ok(WhiteModels {
        mins,
        maxs_panel_b,
        maxs_panel_a,
        alpha_beta_b,
        alpha_beta_a,
        panel_b_ch0,
        panel_b_ch1,
        panel_a_ch0,
        panel_a_ch1,
    })
}

pub fn load_white_models_file(path: &Path) -> Result<WhiteModels, ModelError> {
    let bytes = fs::read(path).map_err(|e| ModelError::Io(e.to_string()))?;
    load_white_models_bytes(&bytes)
}

/// Loads ONLY the active panel's 2 MLPs (transposed for L1 sequential access),
/// verifying full file CRC-32 and payload length without allocating the inactive panel.
pub fn load_active_white_model_bytes(
    bytes: &[u8],
    panel: PanelId,
) -> Result<ActiveWhiteModel, ModelError> {
    let payload = verify_header(bytes, WHITE_MODEL_MAGIC)?;
    let mut r = Reader {
        buf: payload,
        pos: 0,
    };
    let mins = r.read_f64_array::<14>()?;
    let maxs_panel_b = r.read_f64_array::<14>()?;
    let maxs_panel_a = r.read_f64_array::<14>()?;
    let alpha_beta_b = r.read_f64_array::<4>()?;
    let alpha_beta_a = r.read_f64_array::<4>()?;

    let (maxs, alpha_beta, ch0, ch1) = match panel {
        PanelId::PanelB => {
            let c0 = r.read_transposed_mlp()?;
            let c1 = r.read_transposed_mlp()?;
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            (maxs_panel_b, alpha_beta_b, c0, c1)
        }
        PanelId::PanelA => {
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            let c0 = r.read_transposed_mlp()?;
            let c1 = r.read_transposed_mlp()?;
            (maxs_panel_a, alpha_beta_a, c0, c1)
        }
    };

    if r.pos != payload.len() {
        return Err(ModelError::LengthMismatch {
            expected: r.pos,
            actual: payload.len(),
        });
    }

    let mut span = [0.0f64; 14];
    for i in 0..14 {
        span[i] = maxs[i] - mins[i];
    }

    Ok(ActiveWhiteModel {
        panel,
        mins,
        span,
        alpha_beta,
        ch0,
        ch1,
    })
}

pub fn load_active_white_model_file(
    path: &Path,
    panel: PanelId,
) -> Result<ActiveWhiteModel, ModelError> {
    let bytes = fs::read(path).map_err(|e| ModelError::Io(e.to_string()))?;
    load_active_white_model_bytes(&bytes, panel)
}

pub fn load_rgb_geom_bytes(bytes: &[u8]) -> Result<RgbGeomTables, ModelError> {
    let payload = verify_header(bytes, RGB_GEOM_MAGIC)?;
    let mut r = Reader {
        buf: payload,
        pos: 0,
    };
    let panel_b = r.read_rings()?;
    let panel_a = r.read_rings()?;
    if r.pos != payload.len() {
        return Err(ModelError::LengthMismatch {
            expected: r.pos,
            actual: payload.len(),
        });
    }
    Ok(RgbGeomTables { panel_b, panel_a })
}

pub fn load_rgb_geom_file(path: &Path) -> Result<RgbGeomTables, ModelError> {
    let bytes = fs::read(path).map_err(|e| ModelError::Io(e.to_string()))?;
    load_rgb_geom_bytes(&bytes)
}
