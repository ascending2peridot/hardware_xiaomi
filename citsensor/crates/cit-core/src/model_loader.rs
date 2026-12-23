// SPDX-License-Identifier: Apache-2.0
//! Loader for compact binary board model files (`citsensor_white_model.bin` and
//! `citsensor_rgb_geom.bin`) installed under `/odm/etc/sensors/config/`.
//! Performs magic, version, length, and IEEE CRC-32 verification.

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
        let v = self.read_f64_vec(N)?;
        let mut arr = [0.0f64; N];
        arr.copy_from_slice(&v);
        Ok(arr)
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
