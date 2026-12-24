// SPDX-License-Identifier: Apache-2.0
//! Platform abstraction trait (`CitOps`) isolating Android/QTI Display, Gralloc,
//! HIDL sensors, and sysfs so the daemon logic is 100% testable on host with fakes.

use cit_core::config::PanelId;
use std::fs;
use std::path::PathBuf;

pub const DEFAULT_BACKLIGHT_DIR: &str = "/sys/class/backlight/panel0-backlight";
pub const DEFAULT_MI_DISPLAY_DIR: &str = "/sys/class/mi_display/disp-DSI-0";
pub const DEFAULT_HALL_INPUT_PATH: &str = "/dev/input/event0";

#[repr(C)]
struct Timespec {
    tv_sec: i64,
    tv_nsec: i64,
}

const CLOCK_MONOTONIC: i32 = 1;
const CLOCK_BOOTTIME: i32 = 7;

extern "C" {
    fn clock_gettime(clk_id: i32, tp: *mut Timespec) -> i32;
}

pub trait CitOps: Send + Sync {
    fn submit_cwb_buffer(&self, handle_id: u64) -> Result<(), i32>;
    fn set_cwb_trigger_enabled(&self, enabled: bool);
    fn read_max_brightness(&self) -> Result<i32, i32>;
    fn write_brightness(&self, value: i32) -> Result<(), i32>;
    fn read_panel_id(&self) -> PanelId;
    fn hall_device_path(&self) -> PathBuf;
    fn monotonic_time_ns(&self) -> u64;

    /// Reads current panel backlight brightness from sysfs (optional; used by `DisplayInfo` monitor).
    fn read_backlight(&self) -> Option<i32> {
        None
    }

    /// Reads current `flatmode_check` status from sysfs (optional; used by `DisplayInfo` monitor).
    fn read_flatmode(&self) -> Option<i32> {
        None
    }

    /// Enables or disables the HIDL raw ALS sensor (`33171111`) across screen-on/off transitions.
    fn set_hidl_sensor_enabled(&self, _enabled: bool) {}

    /// Notifies the C++ Gralloc/CWB bridge of display power transitions (lazy free on screen-off).
    fn on_display_power_changed(&self, _screen_on: bool) {}
}

/// Real Linux/Android sysfs + C++ bridge implementation of `CitOps`.
pub struct AndroidCitOps {
    pub backlight_dir: PathBuf,
    pub mi_display_dir: PathBuf,
    pub hall_path: PathBuf,
    pub panel_id: PanelId,
}

impl Default for AndroidCitOps {
    fn default() -> Self {
        Self {
            backlight_dir: PathBuf::from(DEFAULT_BACKLIGHT_DIR),
            mi_display_dir: PathBuf::from(DEFAULT_MI_DISPLAY_DIR),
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
        let mut ts = Timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        let rc = unsafe { clock_gettime(CLOCK_BOOTTIME, &mut ts) };
        let rc = if rc == 0 {
            0
        } else {
            unsafe { clock_gettime(CLOCK_MONOTONIC, &mut ts) }
        };
        if rc == 0 && ts.tv_sec >= 0 && ts.tv_nsec >= 0 {
            (ts.tv_sec as u64)
                .saturating_mul(1_000_000_000)
                .saturating_add(ts.tv_nsec as u64)
        } else {
            0
        }
    }

    fn read_backlight(&self) -> Option<i32> {
        let p = self.backlight_dir.join("brightness");
        fs::read_to_string(p).ok()?.trim().parse::<i32>().ok()
    }

    fn read_flatmode(&self) -> Option<i32> {
        let p = self.mi_display_dir.join("flatmode_check");
        fs::read_to_string(p).ok()?.trim().parse::<i32>().ok()
    }

    fn set_hidl_sensor_enabled(&self, enabled: bool) {
        crate::ffi::hidl_sensors_set_enabled(enabled);
    }

    fn on_display_power_changed(&self, screen_on: bool) {
        crate::ffi::bridge_on_display_power(screen_on);
    }
}
