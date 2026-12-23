// SPDX-License-Identifier: Apache-2.0
//! Platform abstraction trait (`CitOps`) isolating Android/QTI Display, Gralloc,
//! HIDL sensors, and sysfs so the daemon logic is 100% testable on host with fakes.

use cit_core::config::PanelId;
use std::fs;
use std::path::PathBuf;

pub const DEFAULT_BACKLIGHT_DIR: &str = "/sys/class/backlight/panel0-backlight";
pub const DEFAULT_HALL_INPUT_PATH: &str = "/dev/input/event0";

pub trait CitOps: Send + Sync {
    fn submit_cwb_buffer(&self, handle_id: u64) -> Result<(), i32>;
    fn set_cwb_trigger_enabled(&self, enabled: bool);
    fn read_max_brightness(&self) -> Result<i32, i32>;
    fn write_brightness(&self, value: i32) -> Result<(), i32>;
    fn read_panel_id(&self) -> PanelId;
    fn hall_device_path(&self) -> PathBuf;
    fn monotonic_time_ns(&self) -> u64;
}

/// Real Linux/Android sysfs + C++ bridge implementation of `CitOps`.
pub struct AndroidCitOps {
    pub backlight_dir: PathBuf,
    pub hall_path: PathBuf,
    pub panel_id: PanelId,
}

impl Default for AndroidCitOps {
    fn default() -> Self {
        Self {
            backlight_dir: PathBuf::from(DEFAULT_BACKLIGHT_DIR),
            hall_path: PathBuf::from(DEFAULT_HALL_INPUT_PATH),
            panel_id: PanelId::PanelB,
        }
    }
}

impl CitOps for AndroidCitOps {
    fn submit_cwb_buffer(&self, handle_id: u64) -> Result<(), i32> {
        crate::ffi::bridge_submit_cwb(handle_id)
    }

    fn set_cwb_trigger_enabled(&self, enabled: bool) {
        crate::ffi::bridge_set_cwb_trigger(enabled);
    }

    fn read_max_brightness(&self) -> Result<i32, i32> {
        let p = self.backlight_dir.join("max_brightness");
        let s = fs::read_to_string(p).map_err(|_| -5)?;
        s.trim().parse::<i32>().map_err(|_| -22)
    }

    fn write_brightness(&self, value: i32) -> Result<(), i32> {
        let p = self.backlight_dir.join("brightness");
        fs::write(p, value.to_string()).map_err(|_| -5)
    }

    fn read_panel_id(&self) -> PanelId {
        self.panel_id
    }

    fn hall_device_path(&self) -> PathBuf {
        self.hall_path.clone()
    }

    fn monotonic_time_ns(&self) -> u64 {
        use std::time::{SystemTime, UNIX_EPOCH};
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0)
    }
}
