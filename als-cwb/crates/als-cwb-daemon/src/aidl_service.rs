// SPDX-License-Identifier: Apache-2.0
//! Clean-room implementation of all 16 `ICitSensorService` V1 methods.
//!
//! Security fixes (deliberate non-parity documented in `27-plano-implementacao-rust.md` §7):
//! - F1: strict bounds check in `getConfig` (no OOB write).
//! - F2: strict bounds check in `setArrayConfig` (no OOB read, max 63 floats).
//! - F3: `setBrightness` rejects out-of-range inputs without writing sysfs and returns `-EINVAL`.
//! - F5: `collectData` disabled (returns `-ENOTSUP`, never appends unbounded `/data/collectData.txt`).
//! - F8: Hall uses `Mutex<Option<HallReader>>` opened `O_RDONLY` (no `this+0x50` UAF).
//!
//! MVP scope boundary (locked decision #1):
//! Methods depending on unvalidated non-normal QSH protocols (`calibrate`, `channelCalibrate`,
//! `selftest`, `getSensorSn`, `getRegData`, QSH registry subcommands) and `collectData`
//! emit an explicit warning log and return `ERR_NOT_SUP (-95, -ENOTSUP)` under `AStatus_newOk`.

use crate::ops::CitOps;
use crate::{cit_debug, cit_info, cit_warn};
use als_cwb_core::config::{LightSensorCali, LightSensorConfig};
use als_cwb_core::hall::HallReader;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::SyncSender;
use std::sync::{Arc, Mutex, RwLock};

pub const ERR_OK: i32 = 0;
pub const ERR_INVAL: i32 = -22; // -EINVAL
pub const ERR_NOT_SUP: i32 = -95; // -ENOTSUP
pub const MAX_ARRAY_CONFIG_LEN: usize = 63;

/// Local config subcommand IDs handled without QSH registry (`0x200`/`0x201`).
pub const LOCAL_CFG_CHANNEL_COEF: i32 = 1;
pub const LOCAL_CFG_CHANNEL_SCALE: i32 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CwbDumpRequest {
    pub brightness: i32,
    pub force: bool,
}

#[derive(Debug, Clone)]
pub struct RuntimeConfigSnapshot {
    pub config: LightSensorConfig,
    pub cali: Option<LightSensorCali>,
}

pub struct CitServiceCore {
    ops: Arc<dyn CitOps>,
    snapshot: RwLock<Arc<RuntimeConfigSnapshot>>,
    hall: Mutex<Option<HallReader>>,
    cwb_tx: SyncSender<CwbDumpRequest>,
    verbose_log: AtomicBool,
    first_cwb_trigger_logged: AtomicBool,
}

impl CitServiceCore {
    pub fn new(
        ops: Arc<dyn CitOps>,
        initial_snapshot: RuntimeConfigSnapshot,
        cwb_tx: SyncSender<CwbDumpRequest>,
    ) -> Self {
        Self {
            ops,
            snapshot: RwLock::new(Arc::new(initial_snapshot)),
            hall: Mutex::new(None),
            cwb_tx,
            verbose_log: AtomicBool::new(false),
            first_cwb_trigger_logged: AtomicBool::new(false),
        }
    }

    pub fn snapshot(&self) -> Arc<RuntimeConfigSnapshot> {
        Arc::clone(&self.snapshot.read().unwrap())
    }

    pub fn verbose_enabled(&self) -> bool {
        self.verbose_log.load(Ordering::Relaxed)
    }

    /// Tx 1: `initHallSocket(boolean enable) -> int`
    pub fn init_hall_socket(&self, enable: bool) -> i32 {
        let mut guard = self.hall.lock().unwrap();
        if !enable {
            *guard = None;
            cit_info!("initHallSocket(false): closed Hall reader");
            return ERR_OK;
        }
        if guard.is_none() {
            let path = self.ops.hall_device_path();
            match HallReader::open_readonly(&path) {
                Ok(reader) => {
                    cit_info!("initHallSocket(true): opened {}", path.display());
                    *guard = Some(reader);
                }
                Err(e) => {
                    cit_warn!("initHallSocket failed opening {}: {e}", path.display());
                    return -1;
                }
            }
        }
        ERR_OK
    }

    /// Tx 2: `getHallEvent() -> int`
    pub fn get_hall_event(&self) -> i32 {
        let mut guard = self.hall.lock().unwrap();
        match guard.as_mut() {
            Some(reader) => reader.read_hall_event(),
            None => {
                cit_warn!("getHallEvent: Hall reader not initialized");
                -1
            }
        }
    }

    /// Tx 3: `calibrate(int sensorType, int mode) -> int` (Out of MVP -> F6)
    pub fn calibrate(&self, sensor_type: i32, mode: i32) -> i32 {
        cit_warn!(
            "calibrate(type={sensor_type}, mode={mode}) not supported in MVP (requires F6); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 4: `channelCalibrate(int sensorType, int channel, float value) -> int` (Out of MVP -> F6)
    pub fn channel_calibrate(&self, sensor_type: i32, channel: i32, value: f32) -> i32 {
        cit_warn!(
            "channelCalibrate(type={sensor_type}, ch={channel}, val={value}) not supported in MVP (requires F6); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 5: `getConfig(int sensorType, inout float[] data, int param1, int param2) -> int`
    /// Fixes F1: never writes past `data.len()`.
    pub fn get_config(
        &self,
        sensor_type: i32,
        data: &mut [f32],
        param1: i32,
        param2: i32,
    ) -> i32 {
        if param2 < 0 || (param2 as usize) > data.len() {
            cit_warn!(
                "getConfig invalid bounds: param2={param2}, data_len={}",
                data.len()
            );
            return ERR_INVAL;
        }
        let snap = self.snapshot();
        match param1 {
            LOCAL_CFG_CHANNEL_COEF => {
                let n = (param2 as usize).min(snap.config.channel_coef.len());
                for i in 0..n {
                    data[i] = snap.config.channel_coef[i] as f32;
                }
                ERR_OK
            }
            LOCAL_CFG_CHANNEL_SCALE => {
                let Some(cali) = &snap.cali else {
                    return ERR_INVAL;
                };
                let n = (param2 as usize).min(cali.channel_scale.len());
                for i in 0..n {
                    data[i] = cali.channel_scale[i] as f32;
                }
                ERR_OK
            }
            _ => {
                cit_warn!(
                    "getConfig(type={sensor_type}, param1={param1}) QSH registry not supported in MVP; returning -ENOTSUP"
                );
                ERR_NOT_SUP
            }
        }
    }

    /// Tx 6: `setConfig(int sensorType, int param, float value) -> int`
    pub fn set_config(&self, sensor_type: i32, param: i32, value: f32) -> i32 {
        if !value.is_finite() {
            return ERR_INVAL;
        }
        if param == LOCAL_CFG_CHANNEL_SCALE {
            let mut guard = self.snapshot.write().unwrap();
            let has_scale = guard
                .cali
                .as_ref()
                .map_or(false, |c| !c.channel_scale.is_empty());
            if !has_scale {
                return ERR_INVAL;
            }
            // Copy-on-write: mutates in place in O(1) when no reader holds an older Arc,
            // and transparently clones only if another thread currently holds a snapshot.
            let updated = Arc::make_mut(&mut *guard);
            if let Some(cali) = &mut updated.cali {
                cali.channel_scale[0] = value as f64;
                cit_info!("setConfig: updated channel_scale[0]={value}");
                return ERR_OK;
            }
            return ERR_INVAL;
        }
        cit_warn!(
            "setConfig(type={sensor_type}, param={param}) QSH registry not supported in MVP; returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 7: `selftest(int sensorType, int mode) -> int` (Out of MVP -> F6)
    pub fn selftest(&self, sensor_type: i32, mode: i32) -> i32 {
        cit_warn!(
            "selftest(type={sensor_type}, mode={mode}) not supported in MVP (requires F6); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 8: `collectData(int sensorType) -> int` (Disabled: darkcal lab blocker + F5 security fix)
    pub fn collect_data(&self, sensor_type: i32) -> i32 {
        cit_warn!(
            "collectData(type={sensor_type}) disabled in MVP (F5 security fix / no darkcal lab); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 9: `triggerCwbDump(int sensorType, int brightness, boolean force) -> int`
    pub fn trigger_cwb_dump(&self, sensor_type: i32, brightness: i32, force: bool) -> i32 {
        if !self.first_cwb_trigger_logged.swap(true, Ordering::Relaxed) {
            cit_info!(
                "AIDL triggerCwbDump first call: sensor_type={sensor_type} brightness={brightness} force={force}"
            );
        } else {
            cit_debug!(
                "AIDL triggerCwbDump: sensor_type={sensor_type} brightness={brightness} force={force}"
            );
        }
        if sensor_type != 0 {
            return ERR_OK;
        }
        if self
            .cwb_tx
            .try_send(CwbDumpRequest { brightness, force })
            .is_err()
        {
            cit_warn!("triggerCwbDump: cwb_dump queue full, dropped request");
        }
        ERR_OK
    }

    /// Enqueues a non-blocking sample-driven CWB capture request (used with OSS display
    /// composer when `libclient2slpi.notifier.so` is absent).
    pub fn request_auto_cwb(&self, brightness: i32) {
        let _ = self.cwb_tx.try_send(CwbDumpRequest {
            brightness,
            force: false,
        });
    }

    /// Tx 10: `enableCitSensorServiceLog(boolean enable)`
    pub fn enable_log(&self, enable: bool) {
        self.verbose_log.store(enable, Ordering::Relaxed);
        crate::log::set_verbose(enable);
        cit_info!("enableCitSensorServiceLog: verbose={enable}");
    }

    /// Tx 11: `getCalibrated() -> String`
    pub fn get_calibrated(&self) -> String {
        let snap = self.snapshot();
        let res = match &snap.cali {
            Some(c) if !c.channel_scale.is_empty() && !c.cali_rows_a.is_empty() => "0".to_string(),
            _ => "CHECK_HW".to_string(),
        };
        cit_debug!("getCalibrated -> {res}");
        res
    }

    /// Tx 12: `setBrightness(int brightness) -> int`
    /// Fixes F3 (deliberate security non-parity): rejects out-of-range values without writing
    /// sysfs and returns `-EINVAL` instead of overwriting `out` with `0`.
    pub fn set_brightness(&self, brightness: i32) -> i32 {
        let max_br = match self.ops.read_max_brightness() {
            Ok(v) if v >= 0 => v,
            Err(e) => {
                cit_warn!("setBrightness: failed reading max_brightness ({e})");
                return e;
            }
            Ok(_) => return ERR_INVAL,
        };
        if brightness < 0 || brightness > max_br {
            cit_warn!(
                "setBrightness: rejected out-of-range brightness={brightness} (max={max_br})"
            );
            return ERR_INVAL;
        }
        match self.ops.write_brightness(brightness) {
            Ok(()) => {
                cit_debug!("setBrightness: wrote brightness={brightness}");
                ERR_OK
            }
            Err(e) => {
                cit_warn!("setBrightness: write({brightness}) failed ({e})");
                e
            }
        }
    }

    /// Tx 13: `setArrayConfig(int sensorType, inout float[] data, int length) -> int`
    /// Fixes F2: validates `0 <= length <= data.len()` and `length <= 63` (zero OOB read).
    pub fn set_array_config(&self, sensor_type: i32, data: &mut [f32], length: i32) -> i32 {
        if length < 0 || (length as usize) > data.len() || (length as usize) > MAX_ARRAY_CONFIG_LEN
        {
            cit_warn!(
                "setArrayConfig invalid bounds: length={length}, data_len={}",
                data.len()
            );
            return ERR_INVAL;
        }
        if data[..length as usize].iter().any(|v| !v.is_finite()) {
            return ERR_INVAL;
        }
        cit_warn!(
            "setArrayConfig(type={sensor_type}, len={length}) QSH registry not supported in MVP; returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 14: `getSensorSn(int sensorType, inout char[] sn) -> int` (Out of MVP -> F6)
    pub fn get_sensor_sn(&self, sensor_type: i32, _sn: &mut [u16]) -> i32 {
        cit_warn!(
            "getSensorSn(type={sensor_type}) not supported in MVP (requires F6); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 15: `getRegData(int sensorType) -> int` (Out of MVP -> F6)
    pub fn get_reg_data(&self, sensor_type: i32) -> i32 {
        cit_warn!(
            "getRegData(type={sensor_type}) not supported in MVP (requires F6); returning -ENOTSUP"
        );
        ERR_NOT_SUP
    }

    /// Tx 16: `misCheck()` (Disabled: `libmisight.so` removed from daemon per locked decision #2)
    pub fn mis_check(&self) {
        cit_warn!("misCheck disabled (libmisight.so removed in clean-room MVP)");
    }
}
