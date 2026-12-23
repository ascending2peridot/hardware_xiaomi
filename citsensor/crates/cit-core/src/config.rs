// SPDX-License-Identifier: Apache-2.0
//! Configuration and persisted calibration schemas (`lightSensorConfig*.json`
//! and `lightSensorCali.json`).

use crate::json::{self, JsonValue};
use std::fmt;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelId {
    /// Main panel (`n16t_42_02_0a`, `mode5fc == 0`).
    PanelB,
    /// Secondary panel (`n16t_36_0f_0b`, `mode5fc == 1`, synthetic-only validation).
    PanelA,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CwbInfo {
    pub radius: [i32; 15],
    pub center: [i32; 2],
    pub pow_para: [f64; 2],
}

#[derive(Debug, Clone, PartialEq)]
pub struct LightSensorConfig {
    pub cwb_info: CwbInfo,
    pub ori_rows_b: Vec<Vec<f64>>,
    pub channel_coef: [f64; 7],
    pub set_brightness: Vec<i32>,
    pub owner: String,
    pub ver_w: Option<String>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct LightSensorCali {
    /// Scale factors from `channel_scale.scale_data`. Accepts 1..N floats
    /// (device `107-lightSensorCali.json` stores 1 float: `"1.033781"`).
    pub channel_scale: Vec<f64>,
    pub cali_rows_a: Vec<Vec<f64>>,
    pub owner: String,
    pub ver_w: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigError {
    Json(String),
    MissingField(&'static str),
    InvalidField(&'static str),
}

impl fmt::Display for ConfigError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ConfigError::Json(e) => write!(f, "config JSON error: {e}"),
            ConfigError::MissingField(k) => write!(f, "missing required config field: {k}"),
            ConfigError::InvalidField(k) => write!(f, "invalid config field: {k}"),
        }
    }
}

impl std::error::Error for ConfigError {}

/// Selects config path for `AlsAlgo` according to panel ID (`07` §4.1, `08` §2.1):
/// Panel B (`n16t_42_02_0a`) loads `lightSensorConfig.json`; Panel A (`n16t_36_0f_0b`)
/// loads `lightSensorConfigSec.json`.
pub fn als_config_filename(panel: PanelId) -> &'static str {
    match panel {
        PanelId::PanelB => "lightSensorConfig.json",
        PanelId::PanelA => "lightSensorConfigSec.json",
    }
}

/// Parses `lightSensorConfig.json` or `lightSensorConfigSec.json`.
pub fn parse_light_sensor_config(input: &str) -> Result<LightSensorConfig, ConfigError> {
    let root = json::parse(input).map_err(|e| ConfigError::Json(e.to_string()))?;
    let als = root
        .get("Als")
        .ok_or(ConfigError::MissingField("Als"))?;

    let cwb = als
        .get("cwbInfo")
        .ok_or(ConfigError::MissingField("Als.cwbInfo"))?;
    let radius_vec = parse_csv_i32(req_str(cwb, "Radius", "Als.cwbInfo.Radius")?)
        .ok_or(ConfigError::InvalidField("Als.cwbInfo.Radius"))?;
    if radius_vec.len() != 15 {
        return Err(ConfigError::InvalidField("Als.cwbInfo.Radius"));
    }
    let mut radius = [0i32; 15];
    radius.copy_from_slice(&radius_vec);

    let center_vec = parse_csv_i32(req_str(cwb, "Center", "Als.cwbInfo.Center")?)
        .ok_or(ConfigError::InvalidField("Als.cwbInfo.Center"))?;
    if center_vec.len() != 2 {
        return Err(ConfigError::InvalidField("Als.cwbInfo.Center"));
    }
    let center = [center_vec[0], center_vec[1]];

    let pow_vec = parse_csv_f64(req_str(cwb, "PowPara", "Als.cwbInfo.PowPara")?)
        .ok_or(ConfigError::InvalidField("Als.cwbInfo.PowPara"))?;
    if pow_vec.len() != 2 {
        return Err(ConfigError::InvalidField("Als.cwbInfo.PowPara"));
    }
    let pow_para = [pow_vec[0], pow_vec[1]];

    let ori = als
        .get("panel_Info_cali_ori")
        .ok_or(ConfigError::MissingField("Als.panel_Info_cali_ori"))?;
    let ori_rows_b = parse_matrix_rows(
        ori.get("data_w")
            .ok_or(ConfigError::MissingField("Als.panel_Info_cali_ori.data_w"))?,
        "Als.panel_Info_cali_ori.data_w",
    )?;
    let owner = ori
        .get("owner")
        .and_then(JsonValue::as_str)
        .unwrap_or("")
        .to_string();
    let ver_w = ori
        .get("ver_w")
        .and_then(JsonValue::as_str)
        .map(ToOwned::to_owned);

    let coef_obj = als
        .get("channel_coef")
        .ok_or(ConfigError::MissingField("Als.channel_coef"))?;
    let coef_vec = parse_csv_f64(req_str(coef_obj, "coef_data", "Als.channel_coef.coef_data")?)
        .ok_or(ConfigError::InvalidField("Als.channel_coef.coef_data"))?;
    if coef_vec.len() != 7 {
        return Err(ConfigError::InvalidField("Als.channel_coef.coef_data"));
    }
    let mut channel_coef = [0.0f64; 7];
    channel_coef.copy_from_slice(&coef_vec);

    let set_brightness = root
        .get("collectAls")
        .and_then(|c| c.get("setBrightness"))
        .and_then(|s| s.get("brightness"))
        .and_then(JsonValue::as_str)
        .and_then(parse_csv_i32)
        .unwrap_or_default();

    Ok(LightSensorConfig {
        cwb_info: CwbInfo {
            radius,
            center,
            pow_para,
        },
        ori_rows_b,
        channel_coef,
        set_brightness,
        owner,
        ver_w,
    })
}

/// Parses `/mnt/vendor/persist/sensors/lightSensorCali.json` (`107-lightSensorCali.json`).
/// Accepts 1..N floats in `channel_scale.scale_data`.
pub fn parse_light_sensor_cali(input: &str) -> Result<LightSensorCali, ConfigError> {
    let root = json::parse(input).map_err(|e| ConfigError::Json(e.to_string()))?;
    let als = root
        .get("Als")
        .ok_or(ConfigError::MissingField("Als"))?;

    let scale_obj = als
        .get("channel_scale")
        .ok_or(ConfigError::MissingField("Als.channel_scale"))?;
    let channel_scale = parse_csv_f64(req_str(
        scale_obj,
        "scale_data",
        "Als.channel_scale.scale_data",
    )?)
    .ok_or(ConfigError::InvalidField("Als.channel_scale.scale_data"))?;
    if channel_scale.is_empty() {
        return Err(ConfigError::InvalidField("Als.channel_scale.scale_data"));
    }

    let cali = als
        .get("panel_Info_cali")
        .ok_or(ConfigError::MissingField("Als.panel_Info_cali"))?;
    let cali_rows_a = parse_matrix_rows(
        cali.get("data_w")
            .ok_or(ConfigError::MissingField("Als.panel_Info_cali.data_w"))?,
        "Als.panel_Info_cali.data_w",
    )?;
    let owner = cali
        .get("owner")
        .and_then(JsonValue::as_str)
        .unwrap_or("")
        .to_string();
    let ver_w = cali
        .get("ver_w")
        .and_then(JsonValue::as_str)
        .map(ToOwned::to_owned);

    Ok(LightSensorCali {
        channel_scale,
        cali_rows_a,
        owner,
        ver_w,
    })
}

fn req_str<'a>(
    obj: &'a JsonValue,
    key: &str,
    field_name: &'static str,
) -> Result<&'a str, ConfigError> {
    obj.get(key)
        .and_then(JsonValue::as_str)
        .ok_or(ConfigError::MissingField(field_name))
}

fn parse_csv_i32(s: &str) -> Option<Vec<i32>> {
    let mut out = Vec::new();
    for part in s.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            return None;
        }
        out.push(trimmed.parse::<i32>().ok()?);
    }
    Some(out)
}

fn parse_csv_f64(s: &str) -> Option<Vec<f64>> {
    let mut out = Vec::new();
    for part in s.split(',') {
        let trimmed = part.trim();
        if trimmed.is_empty() {
            return None;
        }
        let v = trimmed.parse::<f64>().ok()?;
        if !v.is_finite() {
            return None;
        }
        out.push(v);
    }
    Some(out)
}

fn parse_matrix_rows(val: &JsonValue, field_name: &'static str) -> Result<Vec<Vec<f64>>, ConfigError> {
    let arr = val.as_array().ok_or(ConfigError::InvalidField(field_name))?;
    if arr.is_empty() {
        return Err(ConfigError::InvalidField(field_name));
    }
    let mut rows = Vec::with_capacity(arr.len());
    for item in arr {
        let s = item.as_str().ok_or(ConfigError::InvalidField(field_name))?;
        let row = parse_csv_f64(s).ok_or(ConfigError::InvalidField(field_name))?;
        if row.len() < 3 {
            return Err(ConfigError::InvalidField(field_name));
        }
        rows.push(row);
    }
    Ok(rows)
}
