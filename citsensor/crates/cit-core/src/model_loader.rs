// SPDX-License-Identifier: Apache-2.0
//! Loader for compact binary board model files (`citsensor_white_model.bin` and
//! `citsensor_rgb_geom.bin`) installed under `/odm/etc/sensors/config/`.
//! Performs magic, version, length, and IEEE CRC-32 verification.

use crate::config::PanelId;
use std::fmt;
use std::fs::{self, File};
use std::io::{BufReader, Read};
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

/// Cache-friendly native `[in][out]` MLP weights for the active physical panel only.
/// Used with ReLU-sparse SAXPY (`if h[j] == 0.0 { continue; }`) in `white_mlp.rs`, which:
/// - preserves exact `j = 0..in_dim` summation order (0-ULP identical to `MlpWeights`),
/// - skips ~40-65% of dead ReLU activations in layers 2 and 3,
/// - breaks horizontal loop-carried dependencies so inner loops auto-vectorize cleanly (NEON),
/// - requires zero transposition during file load.
#[derive(Debug, Clone)]
pub struct ActiveMlpWeights {
    pub w1: Box<[f64]>, // [14][128]
    pub b1: [f64; 128],
    pub w2: Box<[f64]>, // [128][64]
    pub b2: [f64; 64],
    pub w3: Box<[f64]>, // [64][32]
    pub b3: [f64; 32],
    pub wo: [f64; 32],
}

pub type TransposedMlpWeights = ActiveMlpWeights;

impl ActiveMlpWeights {
    pub fn from_column_major(m: &MlpWeights) -> Self {
        let mut b1 = [0.0f64; 128];
        b1.copy_from_slice(&m.b1);
        let mut b2 = [0.0f64; 64];
        b2.copy_from_slice(&m.b2);
        let mut b3 = [0.0f64; 32];
        b3.copy_from_slice(&m.b3);
        let mut wo = [0.0f64; 32];
        wo.copy_from_slice(&m.wo);
        Self {
            w1: m.w1.clone().into_boxed_slice(),
            b1,
            w2: m.w2.clone().into_boxed_slice(),
            b2,
            w3: m.w3.clone().into_boxed_slice(),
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
    pub ch0: ActiveMlpWeights,
    pub ch1: ActiveMlpWeights,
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

const fn make_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut j = 0;
        while j < 8 {
            c = if (c & 1) != 0 {
                (c >> 1) ^ 0xedb8_8320
            } else {
                c >> 1
            };
            j += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

static CRC32_TABLE: [u32; 256] = make_crc32_table();

#[inline]
fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc = (crc >> 8) ^ CRC32_TABLE[((crc ^ (b as u32)) & 0xff) as usize];
    }
    crc
}

pub fn crc32_ieee(data: &[u8]) -> u32 {
    !crc32_update(0xffff_ffffu32, data)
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

    fn read_f64_boxed(&mut self, count: usize) -> Result<Box<[f64]>, ModelError> {
        Ok(self.read_f64_vec(count)?.into_boxed_slice())
    }

    fn read_active_mlp(&mut self) -> Result<ActiveMlpWeights, ModelError> {
        Ok(ActiveMlpWeights {
            w1: self.read_f64_boxed(MLP_W1_LEN)?,
            b1: self.read_f64_array::<128>()?,
            w2: self.read_f64_boxed(MLP_W2_LEN)?,
            b2: self.read_f64_array::<64>()?,
            w3: self.read_f64_boxed(MLP_W3_LEN)?,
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
            let c0 = r.read_active_mlp()?;
            let c1 = r.read_active_mlp()?;
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            (maxs_panel_b, alpha_beta_b, c0, c1)
        }
        PanelId::PanelA => {
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            let c0 = r.read_active_mlp()?;
            let c1 = r.read_active_mlp()?;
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

struct StreamCrcReader<R: Read> {
    inner: R,
    crc: u32,
    bytes_read: usize,
}

impl<R: Read> StreamCrcReader<R> {
    fn new(inner: R) -> Self {
        Self {
            inner,
            crc: 0xffff_ffffu32,
            bytes_read: 0,
        }
    }

    fn read_exact_crc(&mut self, buf: &mut [u8]) -> Result<(), ModelError> {
        self.inner
            .read_exact(buf)
            .map_err(|e| {
                if e.kind() == std::io::ErrorKind::UnexpectedEof {
                    ModelError::Truncated
                } else {
                    ModelError::Io(e.to_string())
                }
            })?;
        self.crc = crc32_update(self.crc, buf);
        self.bytes_read += buf.len();
        Ok(())
    }

    fn read_f64_array<const N: usize>(&mut self) -> Result<[f64; N], ModelError> {
        let mut raw = [0u8; 8];
        let mut arr = [0.0f64; N];
        for dst in &mut arr {
            self.read_exact_crc(&mut raw)?;
            let v = f64::from_le_bytes(raw);
            if !v.is_finite() {
                return Err(ModelError::InvalidFloat);
            }
            *dst = v;
        }
        Ok(arr)
    }

    fn read_f64_boxed(&mut self, count: usize) -> Result<Box<[f64]>, ModelError> {
        let mut out = vec![0.0f64; count].into_boxed_slice();
        let mut chunk = [0u8; 512]; // 64 f64s per read
        let mut idx = 0usize;
        while idx < count {
            let take = (count - idx).min(chunk.len() / 8);
            let slice = &mut chunk[..take * 8];
            self.read_exact_crc(slice)?;
            for (k, raw) in slice.chunks_exact(8).enumerate() {
                let v = f64::from_le_bytes(raw.try_into().unwrap());
                if !v.is_finite() {
                    return Err(ModelError::InvalidFloat);
                }
                out[idx + k] = v;
            }
            idx += take;
        }
        Ok(out)
    }

    fn skip_f64s(&mut self, count: usize) -> Result<(), ModelError> {
        let mut rem = count.checked_mul(8).ok_or(ModelError::Truncated)?;
        let mut scratch = [0u8; 4096];
        while rem > 0 {
            let take = rem.min(scratch.len());
            self.read_exact_crc(&mut scratch[..take])?;
            rem -= take;
        }
        Ok(())
    }

    fn read_active_mlp(&mut self) -> Result<ActiveMlpWeights, ModelError> {
        Ok(ActiveMlpWeights {
            w1: self.read_f64_boxed(MLP_W1_LEN)?,
            b1: self.read_f64_array::<128>()?,
            w2: self.read_f64_boxed(MLP_W2_LEN)?,
            b2: self.read_f64_array::<64>()?,
            w3: self.read_f64_boxed(MLP_W3_LEN)?,
            b3: self.read_f64_array::<32>()?,
            wo: self.read_f64_array::<32>()?,
        })
    }

    fn finish_and_verify(mut self, expected_len: usize, expected_crc: u32) -> Result<(), ModelError> {
        let mut extra = [0u8; 1];
        let extra_n = self
            .inner
            .read(&mut extra)
            .map_err(|e| ModelError::Io(e.to_string()))?;
        if extra_n != 0 || self.bytes_read != expected_len {
            return Err(ModelError::LengthMismatch {
                expected: expected_len,
                actual: self.bytes_read + extra_n,
            });
        }
        let actual_crc = !self.crc;
        if actual_crc != expected_crc {
            return Err(ModelError::ChecksumMismatch {
                expected: expected_crc,
                actual: actual_crc,
            });
        }
        Ok(())
    }
}

/// Streams `citsensor_white_model.bin` with a 4 KB `BufReader` while computing full-file CRC-32,
/// allocating only the active panel's 2 MLPs (~197 KB) and avoiding a ~394 KB peak raw-file buffer.
pub fn load_active_white_model_file(
    path: &Path,
    panel: PanelId,
) -> Result<ActiveWhiteModel, ModelError> {
    let file = File::open(path).map_err(|e| ModelError::Io(e.to_string()))?;
    let mut br = BufReader::with_capacity(4096, file);

    let mut hdr = [0u8; HEADER_LEN];
    br.read_exact(&mut hdr).map_err(|e| {
        if e.kind() == std::io::ErrorKind::UnexpectedEof {
            ModelError::Truncated
        } else {
            ModelError::Io(e.to_string())
        }
    })?;
    if &hdr[0..8] != WHITE_MODEL_MAGIC {
        return Err(ModelError::BadMagic);
    }
    let version = u32::from_le_bytes(hdr[8..12].try_into().unwrap());
    if version != MODEL_FORMAT_VERSION {
        return Err(ModelError::UnsupportedVersion(version));
    }
    let payload_len = u32::from_le_bytes(hdr[16..20].try_into().unwrap()) as usize;
    let expected_crc = u32::from_le_bytes(hdr[20..24].try_into().unwrap());

    let mut r = StreamCrcReader::new(br);
    let mins = r.read_f64_array::<14>()?;
    let maxs_panel_b = r.read_f64_array::<14>()?;
    let maxs_panel_a = r.read_f64_array::<14>()?;
    let alpha_beta_b = r.read_f64_array::<4>()?;
    let alpha_beta_a = r.read_f64_array::<4>()?;

    let (maxs, alpha_beta, ch0, ch1) = match panel {
        PanelId::PanelB => {
            let c0 = r.read_active_mlp()?;
            let c1 = r.read_active_mlp()?;
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            (maxs_panel_b, alpha_beta_b, c0, c1)
        }
        PanelId::PanelA => {
            r.skip_f64s(SINGLE_MLP_FLOATS * 2)?;
            let c0 = r.read_active_mlp()?;
            let c1 = r.read_active_mlp()?;
            (maxs_panel_a, alpha_beta_a, c0, c1)
        }
    };

    r.finish_and_verify(payload_len, expected_crc)?;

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
