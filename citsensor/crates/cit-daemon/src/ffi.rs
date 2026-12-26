// SPDX-License-Identifier: Apache-2.0
//! Encapsulated FFI boundary between Rust (`CitServiceCore` + `PipelineEngine`) and
//! `libcit_bridge.a` (clean-room NDK AIDL server, QTI DisplayConfig/Gralloc, HIDL SensorService).
//!
//! Exports all 16 `cit_rs_*` C ABI functions invoked by `shim/aidl_ndk_fallback.cpp` and the
//! 4 `cit_bridge_callbacks` C callbacks invoked by `display_cwb_bridge.cpp` and
//! `sensor_hidl_bridge.cpp`. On host builds (`not(android_soong)`), outbound bridge calls are
//! safe no-ops so `cargo test` exercises the entire C ABI dispatch without Android libraries.

use crate::aidl_service::{CitServiceCore, ERR_INVAL};
use crate::log::{LogThrottle, DEFAULT_TELEMETRY_INTERVAL_NS};
use crate::ops::CitOps;
use crate::workers::{PipelineEngine, QshDispatcher};
use crate::{cit_info, cit_warn};
use std::ffi::c_void;
use std::ptr;
use std::slice;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, RwLock};

static CWB_DONE_THROTTLE: LogThrottle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
static CWB_ERR_THROTTLE: LogThrottle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
static CWB_PARSE_ERR_THROTTLE: LogThrottle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
static ALS_LUX_THROTTLE: LogThrottle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
static ALS_SKIP_THROTTLE: LogThrottle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
static FIRST_SENSOR_LOGGED: AtomicBool = AtomicBool::new(false);

/// Shared runtime state backing both the 16 AIDL `cit_rs_*` exports and the C++ bridge callbacks.
pub struct DaemonRuntime {
    pub service: Arc<CitServiceCore>,
    pub pipeline: Arc<Mutex<PipelineEngine>>,
    pub ops: Arc<dyn CitOps>,
    pub qsh: Arc<dyn QshDispatcher>,
}

static RUNTIME: RwLock<Option<Arc<DaemonRuntime>>> = RwLock::new(None);

pub fn install_runtime(rt: Arc<DaemonRuntime>) {
    *RUNTIME.write().unwrap() = Some(rt);
}

pub fn clear_runtime() {
    *RUNTIME.write().unwrap() = None;
}

fn current_runtime() -> Option<Arc<DaemonRuntime>> {
    RUNTIME.read().unwrap().clone()
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CitBridgeCallbacks {
    /// Returns `0` on valid parse, `< 0` on geometry/value validation failure (triggers ROI fallback).
    pub on_cwb_done: Option<
        unsafe extern "C" fn(
            handle_id: u64,
            rgb_data: *const u8,
            origin_x: u32,
            origin_y: u32,
            width: u32,
            height: u32,
            stride: u32,
            timestamp_ns: u64,
            user_data: *mut c_void,
        ) -> i32,
    >,
    pub on_cwb_error: Option<unsafe extern "C" fn(handle_id: u64, err_code: i32, user_data: *mut c_void)>,
    pub on_display_info:
        Option<unsafe extern "C" fn(info: *const i32, now_ns: u64, user_data: *mut c_void)>,
    pub on_sensor_sample: Option<
        unsafe extern "C" fn(
            ch0: f32,
            ch1: f32,
            ch2: f32,
            ch3: f32,
            timestamp_ns: u64,
            user_data: *mut c_void,
        ),
    >,
    pub user_data: *mut c_void,
}

#[cfg(android_soong)]
extern "C" {
    fn cit_bridge_register_callbacks(cbs: *const CitBridgeCallbacks) -> i32;
    fn cit_bridge_set_roi(x0: u32, y0: u32, width: u32, height: u32);
    fn cit_bridge_init() -> i32;
    fn cit_bridge_get_cwb_handles(out_handles: *mut u64, cap: usize) -> usize;
    fn cit_bridge_submit_cwb(handle_id: u64) -> i32;
    fn cit_bridge_set_cwb_trigger(enabled: bool);
    fn cit_bridge_on_display_power(screen_on: bool);
    fn cit_bridge_shutdown();
    fn cit_hidl_sensors_start() -> i32;
    fn cit_hidl_sensors_set_enabled(enabled: bool);
    fn cit_hidl_sensors_stop();
    fn cit_aidl_ndk_fallback_run() -> i32;
}

/// Builds the callback table forwarding C++ Display/CWB/HIDL events directly into `DaemonRuntime`.
pub fn bridge_callback_table() -> CitBridgeCallbacks {
    CitBridgeCallbacks {
        on_cwb_done: Some(cit_rs_on_cwb_done_ex),
        on_cwb_error: Some(cit_rs_on_cwb_error),
        on_display_info: Some(cit_rs_on_display_info),
        on_sensor_sample: Some(cit_rs_on_sensor_sample),
        user_data: ptr::null_mut(),
    }
}

pub fn bridge_set_roi(x0: u32, y0: u32, width: u32, height: u32) {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_set_roi(x0, y0, width, height);
    }
    #[cfg(not(android_soong))]
    {
        let _ = (x0, y0, width, height);
    }
}

pub fn bridge_on_display_power(screen_on: bool) {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_on_display_power(screen_on);
    }
    #[cfg(not(android_soong))]
    {
        let _ = screen_on;
    }
}

pub fn bridge_register_callbacks() -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let cbs = bridge_callback_table();
        let rc = unsafe { cit_bridge_register_callbacks(&cbs) };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        let _ = bridge_callback_table();
        Ok(())
    }
}

pub fn bridge_init() -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_bridge_init() };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        Ok(())
    }
}

pub fn bridge_get_cwb_handles() -> Vec<u64> {
    #[cfg(android_soong)]
    {
        let mut buf = [0u64; 4];
        let n = unsafe { cit_bridge_get_cwb_handles(buf.as_mut_ptr(), buf.len()) };
        let valid: Vec<u64> = buf[..n.min(buf.len())]
            .iter()
            .copied()
            .filter(|&h| h != 0)
            .collect();
        if !valid.is_empty() {
            return valid;
        }
    }
    vec![17, 18]
}

pub fn bridge_submit_cwb(handle_id: u64) -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_bridge_submit_cwb(handle_id) };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        let _ = handle_id;
        Ok(())
    }
}

pub fn bridge_set_cwb_trigger(enabled: bool) {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_set_cwb_trigger(enabled);
    }
    #[cfg(not(android_soong))]
    {
        let _ = enabled;
    }
}

pub fn bridge_shutdown() {
    #[cfg(android_soong)]
    unsafe {
        cit_bridge_shutdown();
    }
}

pub fn hidl_sensors_start() -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_hidl_sensors_start() };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        Ok(())
    }
}

pub fn hidl_sensors_set_enabled(enabled: bool) {
    #[cfg(android_soong)]
    unsafe {
        cit_hidl_sensors_set_enabled(enabled);
    }
    #[cfg(not(android_soong))]
    {
        let _ = enabled;
    }
}

pub fn hidl_sensors_stop() {
    #[cfg(android_soong)]
    unsafe {
        cit_hidl_sensors_stop();
    }
}

/// Registers `vendor.xiaomi.sensor.citsensorservice.ICitSensorService/default` using our
/// clean-room `-V1-ndk` stub and joins the 5-thread Binder pool (blocks on Android).
pub fn aidl_ndk_run() -> Result<(), i32> {
    #[cfg(android_soong)]
    {
        let rc = unsafe { cit_aidl_ndk_fallback_run() };
        if rc == 0 {
            Ok(())
        } else {
            Err(rc)
        }
    }
    #[cfg(not(android_soong))]
    {
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Inbound C callbacks invoked by `display_cwb_bridge.cpp` & `sensor_hidl_bridge.cpp`
// ---------------------------------------------------------------------------

/// Lock-decoupled CWB completion entry point supporting both full-panel frames (`origin=(0,0)`)
/// and aligned cropped ROI buffers (`origin=(x0,y0)` with arbitrary Gralloc `stride >= width`).
/// Returns `0` on valid parse and `< 0` on geometry/value failure so the C++ bridge can fall back
/// from compact ROI mode to full-panel mode.
#[no_mangle]
pub unsafe extern "C" fn cit_rs_on_cwb_done_ex(
    handle_id: u64,
    rgb_data: *const u8,
    origin_x: u32,
    origin_y: u32,
    width: u32,
    height: u32,
    stride: u32,
    timestamp_ns: u64,
    _user_data: *mut c_void,
) -> i32 {
    let Some(rt) = current_runtime() else {
        return -19;
    };
    let row_pixels = stride.max(width) as usize;
    let w = width as usize;
    let h = height as usize;
    let total_bytes = match row_pixels.checked_mul(h).and_then(|px| px.checked_mul(3)) {
        Some(n) if n > 0 && !rgb_data.is_null() && stride >= width => n,
        _ => {
            let now_ns = rt.ops.monotonic_time_ns();
            if let Some(sup) = CWB_PARSE_ERR_THROTTLE.check(now_ns) {
                cit_warn!(
                    "on_cwb_done(handle={handle_id}) invalid buffer ptr/dims ({width}x{height} stride={stride} origin={origin_x},{origin_y} suppressed={sup})"
                );
            }
            rt.pipeline.lock().unwrap().on_cwb_error(Some(handle_id), now_ns);
            return ERR_INVAL;
        }
    };
    let frame_rgb = slice::from_raw_parts(rgb_data, total_bytes);

    // Phase 1: briefly lock pipeline to claim Ready slot & brightness, then release lock
    // so pixel parsing does not block DisplayInfo, cwb_dump, or HIDL sensor callbacks.
    let (slot, brightness, parser) = {
        let mut eng = rt.pipeline.lock().unwrap();
        match eng.begin_cwb_done(handle_id, rt.ops.as_ref()) {
            Ok(v) => v,
            Err(e) => {
                let now_ns = rt.ops.monotonic_time_ns();
                if let Some(sup) = CWB_PARSE_ERR_THROTTLE.check(now_ns) {
                    cit_warn!("on_cwb_done(handle={handle_id}) tracker error: {e} (suppressed={sup})");
                }
                return ERR_INVAL;
            }
        }
    };

    let parsed = parser.lock().unwrap().parse_frame_origin_state5(
        brightness,
        timestamp_ns,
        frame_rgb,
        origin_x as usize,
        origin_y as usize,
        w,
        h,
        row_pixels,
        3,
    );

    // Phase 2: briefly lock pipeline to release slot back to Idle and publish quadrants.
    let finished = {
        let mut eng = rt.pipeline.lock().unwrap();
        eng.finish_cwb_done(slot, parsed)
    };

    match finished {
        Ok(res) => {
            let now_ns = rt.ops.monotonic_time_ns();
            if let Some(sup) = CWB_DONE_THROTTLE.check(now_ns) {
                let q0 = res.quadrants[0];
                cit_info!(
                    "CWB parsed OK: handle={handle_id} origin=({origin_x},{origin_y}) {width}x{height} stride={stride} br={brightness} q0_rgb=[{:.2},{:.2},{:.2}] suppressed={sup}",
                    q0[0],
                    q0[1],
                    q0[2]
                );
            }
            0
        }
        Err(e) => {
            let now_ns = rt.ops.monotonic_time_ns();
            if let Some(sup) = CWB_PARSE_ERR_THROTTLE.check(now_ns) {
                cit_warn!(
                    "on_cwb_done(handle={handle_id}) parse/validation error: {e} (suppressed={sup})"
                );
            }
            ERR_INVAL
        }
    }
}

/// Backwards-compatible wrapper (`origin=(0,0)`) for host tests.
#[no_mangle]
pub unsafe extern "C" fn cit_rs_on_cwb_done(
    handle_id: u64,
    rgb_data: *const u8,
    width: u32,
    height: u32,
    stride: u32,
    timestamp_ns: u64,
    user_data: *mut c_void,
) {
    let _ = cit_rs_on_cwb_done_ex(
        handle_id,
        rgb_data,
        0,
        0,
        width,
        height,
        stride,
        timestamp_ns,
        user_data,
    );
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_on_cwb_error(
    handle_id: u64,
    err_code: i32,
    _user_data: *mut c_void,
) {
    let Some(rt) = current_runtime() else {
        return;
    };
    let now_ns = rt.ops.monotonic_time_ns();
    if let Some(sup) = CWB_ERR_THROTTLE.check(now_ns) {
        cit_warn!("on_cwb_error(handle={handle_id}, err={err_code}, suppressed={sup})");
    }
    let hid = if handle_id == 0 { None } else { Some(handle_id) };
    rt.pipeline.lock().unwrap().on_cwb_error(hid, now_ns);
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_on_display_info(
    info: *const i32,
    now_ns: u64,
    _user_data: *mut c_void,
) {
    if info.is_null() {
        return;
    }
    let Some(rt) = current_runtime() else {
        return;
    };
    let mut arr = [0i32; 10];
    arr.copy_from_slice(slice::from_raw_parts(info, 10));
    let mut eng = rt.pipeline.lock().unwrap();
    eng.handle_display_info_async(&arr, now_ns, rt.ops.as_ref(), rt.qsh.as_ref());
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_on_sensor_sample(
    ch0: f32,
    ch1: f32,
    ch2: f32,
    ch3: f32,
    _timestamp_ns: u64,
    _user_data: *mut c_void,
) {
    let Some(rt) = current_runtime() else {
        return;
    };
    let mut eng = rt.pipeline.lock().unwrap();
    if eng.display.power_state == 0 {
        return;
    }
    let br = eng.effective_brightness(rt.ops.as_ref());
    let should_auto_cwb = eng.cwb.in_flight_count() == 0;
    let has_cwb = eng.last_rgb.is_some();
    if !FIRST_SENSOR_LOGGED.swap(true, Ordering::Relaxed) {
        let has_cali = rt.service.snapshot().cali.is_some();
        cit_info!(
            "HIDL first sensor sample: raw=[{ch0:.2},{ch1:.2},{ch2:.2},{ch3:.2}] br={br} has_cwb={has_cwb} has_cali={has_cali}"
        );
    }
    let flat = eng.display.flatmode;
    match eng.on_sensor_sample_async(&rt.service, br, br, [ch0, ch1, ch2, ch3], rt.qsh.as_ref()) {
        Some(out) => {
            let now_ns = rt.ops.monotonic_time_ns();
            if let Some(sup) = ALS_LUX_THROTTLE.check(now_ns) {
                cit_info!(
                    "ALS lux={:.2} (br={br} flat={flat} raw=[{ch0:.1},{ch1:.1},{ch2:.1},{ch3:.1}] suppressed={sup})",
                    out.output_lux
                );
            }
        }
        None => {
            let now_ns = rt.ops.monotonic_time_ns();
            if let Some(sup) = ALS_SKIP_THROTTLE.check(now_ns) {
                let has_cali = rt.service.snapshot().cali.is_some();
                cit_warn!(
                    "ALS skipped: waiting for prerequisites (has_cwb={has_cwb}, has_cali={has_cali}, suppressed={sup})"
                );
            }
        }
    }
    drop(eng);
    if should_auto_cwb {
        rt.service.request_auto_cwb(br);
    }
}

// ---------------------------------------------------------------------------
// 16 C ABI AIDL dispatchers called by `shim/aidl_ndk_fallback.cpp` (`BnCitSensorService`)
// ---------------------------------------------------------------------------

#[no_mangle]
pub extern "C" fn cit_rs_init_hall_socket(enable: bool) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.init_hall_socket(enable))
}

#[no_mangle]
pub extern "C" fn cit_rs_get_hall_event() -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.get_hall_event())
}

#[no_mangle]
pub extern "C" fn cit_rs_calibrate(sensor_type: i32, mode: i32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.calibrate(sensor_type, mode))
}

#[no_mangle]
pub extern "C" fn cit_rs_channel_calibrate(sensor_type: i32, channel: i32, value: f32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.channel_calibrate(sensor_type, channel, value))
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_get_config(
    sensor_type: i32,
    data: *mut f32,
    len: usize,
    p1: i32,
    p2: i32,
) -> i32 {
    let Some(rt) = current_runtime() else {
        return -1;
    };
    let slice_mut = if len == 0 {
        &mut []
    } else if data.is_null() {
        return ERR_INVAL;
    } else {
        slice::from_raw_parts_mut(data, len)
    };
    rt.service.get_config(sensor_type, slice_mut, p1, p2)
}

#[no_mangle]
pub extern "C" fn cit_rs_set_config(sensor_type: i32, param: i32, value: f32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.set_config(sensor_type, param, value))
}

#[no_mangle]
pub extern "C" fn cit_rs_selftest(sensor_type: i32, mode: i32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.selftest(sensor_type, mode))
}

#[no_mangle]
pub extern "C" fn cit_rs_collect_data(sensor_type: i32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.collect_data(sensor_type))
}

#[no_mangle]
pub extern "C" fn cit_rs_trigger_cwb_dump(sensor_type: i32, brightness: i32, force: bool) -> i32 {
    current_runtime().map_or(-1, |rt| {
        rt.service.trigger_cwb_dump(sensor_type, brightness, force)
    })
}

#[no_mangle]
pub extern "C" fn cit_rs_enable_log(enable: bool) {
    if let Some(rt) = current_runtime() {
        rt.service.enable_log(enable);
    }
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_get_calibrated(buf: *mut u8, cap: usize) -> i32 {
    if buf.is_null() || cap == 0 {
        return ERR_INVAL;
    }
    let Some(rt) = current_runtime() else {
        return -1;
    };
    let s = rt.service.get_calibrated();
    let bytes = s.as_bytes();
    let n = bytes.len().min(cap);
    ptr::copy_nonoverlapping(bytes.as_ptr(), buf, n);
    n as i32
}

#[no_mangle]
pub extern "C" fn cit_rs_set_brightness(brightness: i32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.set_brightness(brightness))
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_set_array_config(
    sensor_type: i32,
    data: *mut f32,
    cap: usize,
    len: i32,
) -> i32 {
    let Some(rt) = current_runtime() else {
        return -1;
    };
    let slice_mut = if cap == 0 {
        &mut []
    } else if data.is_null() {
        return ERR_INVAL;
    } else {
        slice::from_raw_parts_mut(data, cap)
    };
    rt.service.set_array_config(sensor_type, slice_mut, len)
}

#[no_mangle]
pub unsafe extern "C" fn cit_rs_get_sensor_sn(
    sensor_type: i32,
    sn: *mut u16,
    len: usize,
) -> i32 {
    let Some(rt) = current_runtime() else {
        return -1;
    };
    let slice_mut = if len == 0 {
        &mut []
    } else if sn.is_null() {
        return ERR_INVAL;
    } else {
        slice::from_raw_parts_mut(sn, len)
    };
    rt.service.get_sensor_sn(sensor_type, slice_mut)
}

#[no_mangle]
pub extern "C" fn cit_rs_get_reg_data(sensor_type: i32) -> i32 {
    current_runtime().map_or(-1, |rt| rt.service.get_reg_data(sensor_type))
}

#[no_mangle]
pub extern "C" fn cit_rs_mis_check() {
    if let Some(rt) = current_runtime() {
        rt.service.mis_check();
    }
}
