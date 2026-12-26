// SPDX-License-Identifier: Apache-2.0
//! Optimized daemon runtime workers and pipeline engine:
//! - `DisplayInfo`: event-driven `/dev/mi_display/disp_feature` (`poll(-1)`, 0 wakeups/s in idle)
//!   with adaptive slow-poll fallback when the char device is unavailable.
//! - `qsh_io`: coalescing `latest-wins` queue for `SetLux` + prioritized `SetBacklight`, `nice 10`.
//! - `cwb_dump`: `SCHED_OTHER` (WALT/EAS friendly on SM8635, no RT cluster boost) + request coalescing.
//! - `PipelineEngine`: active-panel-only transposed MLP, decoupled `RgbParser` lock, screen-off
//!   short-circuit, and event-driven `set_lux` gate (no periodic heartbeat).

use crate::aidl_service::{CitServiceCore, CwbDumpRequest};
use crate::disp_feature::{
    DispFeatureEvent, DispFeatureMonitor, DispFeatureWaker, DEFAULT_DISP_FEATURE_PATH,
    MI_DISP_PRIMARY,
};
use crate::log::{is_verbose, LogThrottle, DEFAULT_TELEMETRY_INTERVAL_NS};
use crate::ops::CitOps;
use crate::{cit_debug, cit_info, cit_warn};
use als_cwb_core::als_pipeline::{
    build_input_data, process_als_active, should_report_lux, AlsProcessorState, ProcessOutput,
};
use als_cwb_core::config::PanelId;
use als_cwb_core::cwb_tracker::{CwbAcquireError, CwbTracker};
use als_cwb_core::display_state::{DisplayAction, DisplayStateMachine};
use als_cwb_core::model_loader::{ActiveWhiteModel, RgbGeomTables, WhiteModels};
use als_cwb_core::rgb_parse::{RgbParseResult, RgbParser};
use als_cwb_qsh::transport::{QshTransport, TransportError};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::Receiver;
use std::sync::{Arc, Condvar, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const WORKER_NICE_LEVEL: i32 = 10;
pub const WORKER_STACK_SIZE: usize = 128 * 1024;
const QSH_TELEMETRY_INTERVAL: Duration = Duration::from_secs(60);

extern "C" {
    fn setpriority(which: i32, who: u32, prio: i32) -> i32;
}

/// Applies `nice 10` (`PRIO_PROCESS = 0`) to background worker threads.
pub fn apply_worker_nice() -> bool {
    unsafe { setpriority(0, 0, WORKER_NICE_LEVEL) == 0 }
}

#[derive(Debug, Default)]
struct QshQueueState {
    /// Always prioritized over `latest_lux`; never dropped by lux bursts.
    pending_backlight: Option<u32>,
    /// Coalesced latest-wins lux value (overwrites any stale pending lux).
    latest_lux: Option<f32>,
    coalesced_lux_count: u64,
    /// True only while `qsh_io` is blocked in `cv.wait()` (B6: avoids spurious `notify_one` futex wake).
    worker_waiting: bool,
    shutdown: bool,
}

/// Dedicated `qsh_io` worker decoupling ALS calculation from ADSP latency / SSR relookup,
/// using `latest-wins` coalescing for `SetLux` so stale samples never pile up.
pub struct QshWorkerHandle {
    state: Arc<(Mutex<QshQueueState>, Condvar)>,
    join: Option<JoinHandle<()>>,
}

impl QshWorkerHandle {
    pub fn spawn<T: QshTransport + 'static>(mut transport: T) -> Self {
        let state = Arc::new((Mutex::new(QshQueueState::default()), Condvar::new()));
        let state_bg = Arc::clone(&state);
        let join = thread::Builder::new()
            .name("qsh_io".into())
            .stack_size(WORKER_STACK_SIZE)
            .spawn(move || {
                if apply_worker_nice() {
                    cit_info!("qsh_io: thread started (nice={WORKER_NICE_LEVEL}, coalescing)");
                } else {
                    cit_warn!("qsh_io: thread started (setpriority nice={WORKER_NICE_LEVEL} failed)");
                }
                let mut lux_ok_count: u64 = 0;
                let mut last_lux_log: Option<Instant> = None;
                let mut last_lux_logged_count: u64 = 0;
                let mut lux_err_count: u64 = 0;
                let mut last_err_log: Option<Instant> = None;
                let mut last_err_logged_count: u64 = 0;
                let mut bl_err_count: u64 = 0;
                let mut last_bl_err_log: Option<Instant> = None;
                let mut last_bl_err_logged_count: u64 = 0;

                let (mu, cv) = &*state_bg;
                loop {
                    enum NextCmd {
                        Backlight(u32),
                        Lux(f32),
                        Shutdown,
                    }

                    let cmd = {
                        let mut guard = mu.lock().unwrap();
                        while guard.pending_backlight.is_none()
                            && guard.latest_lux.is_none()
                            && !guard.shutdown
                        {
                            guard.worker_waiting = true;
                            guard = cv.wait(guard).unwrap();
                            guard.worker_waiting = false;
                        }
                        if let Some(bl) = guard.pending_backlight.take() {
                            NextCmd::Backlight(bl)
                        } else if let Some(lux) = guard.latest_lux.take() {
                            NextCmd::Lux(lux)
                        } else {
                            NextCmd::Shutdown
                        }
                    };

                    match cmd {
                        NextCmd::Backlight(bl_state) => match transport.set_backlight(bl_state) {
                            Ok(ack) => {
                                let ep = transport.transport_info().unwrap_or_default();
                                cit_info!(
                                    "qsh_io: set_backlight({bl_state}) ACK txn={} report_id={} status={} {ep}",
                                    ack.txn_id,
                                    ack.report_id,
                                    ack.event.status
                                );
                            }
                            Err(e) => {
                                bl_err_count += 1;
                                let now = Instant::now();
                                let should_log = is_verbose()
                                    || last_bl_err_log.map_or(true, |t| {
                                        now.duration_since(t) >= QSH_TELEMETRY_INTERVAL
                                    });
                                if should_log {
                                    let delta = bl_err_count - last_bl_err_logged_count;
                                    let ep = transport.transport_info().unwrap_or_default();
                                    cit_warn!(
                                        "qsh_io: set_backlight({bl_state}) error: {e} err_total={bl_err_count} (+{delta}) {ep}"
                                    );
                                    last_bl_err_log = Some(now);
                                    last_bl_err_logged_count = bl_err_count;
                                }
                            }
                        },
                        NextCmd::Lux(lux) => match transport.set_lux(lux) {
                            Ok(ack) => {
                                lux_ok_count += 1;
                                let now = Instant::now();
                                let should_log = is_verbose()
                                    || last_lux_log
                                        .map_or(true, |t| now.duration_since(t) >= QSH_TELEMETRY_INTERVAL);
                                if should_log {
                                    let delta = lux_ok_count - last_lux_logged_count;
                                    let ep = transport.transport_info().unwrap_or_default();
                                    cit_info!(
                                        "qsh_io: set_lux ACK lux={lux:.2} txn={} report_id={} status={} ok_total={lux_ok_count} (+{delta}) {ep}",
                                        ack.txn_id,
                                        ack.report_id,
                                        ack.event.status
                                    );
                                    last_lux_log = Some(now);
                                    last_lux_logged_count = lux_ok_count;
                                }
                            }
                            Err(e) => {
                                lux_err_count += 1;
                                let now = Instant::now();
                                let should_log = is_verbose()
                                    || last_err_log
                                        .map_or(true, |t| now.duration_since(t) >= QSH_TELEMETRY_INTERVAL);
                                if should_log {
                                    let delta = lux_err_count - last_err_logged_count;
                                    let ep = transport.transport_info().unwrap_or_default();
                                    cit_warn!(
                                        "qsh_io: set_lux({lux:.2}) error: {e} err_total={lux_err_count} (+{delta}) {ep}"
                                    );
                                    last_err_log = Some(now);
                                    last_err_logged_count = lux_err_count;
                                }
                            }
                        },
                        NextCmd::Shutdown => break,
                    }
                }
            })
            .expect("spawn qsh_io thread");
        Self {
            state,
            join: Some(join),
        }
    }

    pub fn send_lux_nonblocking(&self, lux: f32) -> bool {
        let (mu, cv) = &*self.state;
        let mut guard = mu.lock().unwrap();
        if guard.shutdown {
            return false;
        }
        if let Some(prev) = guard.latest_lux {
            guard.coalesced_lux_count += 1;
            if prev.to_bits() == lux.to_bits() {
                return true;
            }
        }
        guard.latest_lux = Some(lux);
        if guard.worker_waiting {
            cv.notify_one();
        }
        true
    }

    pub fn send_backlight_nonblocking(&self, state: u32) -> bool {
        let (mu, cv) = &*self.state;
        let mut guard = mu.lock().unwrap();
        if guard.shutdown {
            return false;
        }
        if state == 0 {
            // Always drop any pending stale lux when turning the display OFF.
            guard.latest_lux = None;
        } else if guard.pending_backlight == Some(state) {
            return true;
        }
        guard.pending_backlight = Some(state);
        if guard.worker_waiting {
            cv.notify_one();
        }
        true
    }
}

impl Drop for QshWorkerHandle {
    fn drop(&mut self) {
        {
            let (mu, cv) = &*self.state;
            let mut guard = mu.lock().unwrap();
            guard.shutdown = true;
            cv.notify_one();
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

/// Non-blocking QSH command dispatcher used by the live daemon pipeline so ADSP/QRTR
/// I/O and SSR relookup never stall `cwb_dump`, sensor callbacks, or binder threads.
pub trait QshDispatcher: Send + Sync {
    fn dispatch_lux(&self, lux: f32);
    fn dispatch_backlight(&self, state: u32);
}

impl QshDispatcher for QshWorkerHandle {
    fn dispatch_lux(&self, lux: f32) {
        let _ = self.send_lux_nonblocking(lux);
    }

    fn dispatch_backlight(&self, state: u32) {
        let _ = self.send_backlight_nonblocking(state);
    }
}

/// Degraded fallback dispatcher used only on host builds without `AF_QIPCRTR` kernel support.
pub struct NoopQshDispatcher;

impl QshDispatcher for NoopQshDispatcher {
    fn dispatch_lux(&self, _lux: f32) {}
    fn dispatch_backlight(&self, _state: u32) {}
}

/// Synchronous, host-testable pipeline coordinator combining display state,
/// Q-04 CWB 2-slot tracker, decoupled `RgbParser`, `AlsProcessorState`, and active-panel MLP.
pub struct PipelineEngine {
    pub panel: PanelId,
    pub model: Arc<ActiveWhiteModel>,
    pub rgb_parser: Arc<Mutex<RgbParser>>,
    pub display: DisplayStateMachine,
    pub cwb: CwbTracker,
    pub als: AlsProcessorState,
    pub last_rgb: Option<RgbParseResult>,
    pub last_cwb_brightness: i32,
}

impl PipelineEngine {
    /// Constructs a `PipelineEngine` using an already-built `ActiveWhiteModel` and `RgbParser`.
    pub fn new_with_parser(
        panel: PanelId,
        model: Arc<ActiveWhiteModel>,
        rgb_parser: Arc<Mutex<RgbParser>>,
        cwb_handles: &[u64],
    ) -> Self {
        Self {
            panel,
            model,
            rgb_parser,
            display: DisplayStateMachine::default(),
            cwb: CwbTracker::new(cwb_handles),
            als: AlsProcessorState::default(),
            last_rgb: None,
            last_cwb_brightness: 0,
        }
    }

    /// Constructs a `PipelineEngine` from an `ActiveWhiteModel` + `RgbGeomTables`.
    pub fn new_active(
        panel: PanelId,
        service: &CitServiceCore,
        model: Arc<ActiveWhiteModel>,
        geom: &RgbGeomTables,
        cwb_handles: &[u64],
    ) -> Result<Self, &'static str> {
        let snap = service.snapshot();
        let rings = match panel {
            PanelId::PanelB => &geom.panel_b,
            PanelId::PanelA => &geom.panel_a,
        };
        let rgb_parser = Arc::new(Mutex::new(RgbParser::new(&snap.config.cwb_info, rings, 2047)?));
        Ok(Self::new_with_parser(panel, model, rgb_parser, cwb_handles))
    }

    /// Backwards-compatible constructor converting a 2-panel `WhiteModels` bundle into `ActiveWhiteModel`.
    pub fn new(
        panel: PanelId,
        service: &CitServiceCore,
        models: Arc<WhiteModels>,
        geom: &RgbGeomTables,
        cwb_handles: &[u64],
    ) -> Result<Self, &'static str> {
        let active = Arc::new((*models).clone().into_active(panel));
        Self::new_active(panel, service, active, geom, cwb_handles)
    }

    fn apply_local_display_action(&mut self, act: DisplayAction, ops: &dyn CitOps) {
        match act {
            DisplayAction::SetTriggerCwb(enabled) => {
                ops.set_cwb_trigger_enabled(enabled);
                if !enabled {
                    self.cwb.set_display_power(false);
                    ops.set_hidl_sensor_enabled(false);
                    ops.on_display_power_changed(false);
                }
            }
            DisplayAction::ClearCwbAndDropPostScreenOn { .. } => {
                self.last_rgb = None;
                self.als.reset_subclass_filters();
                ops.on_display_power_changed(true);
                self.cwb.set_display_power(true);
                ops.set_cwb_trigger_enabled(true);
                ops.set_hidl_sensor_enabled(true);
            }
            DisplayAction::SendBacklightOem { .. } => {}
            DisplayAction::ResetSubClassFilters => {
                self.als.reset_subclass_filters();
            }
        }
    }

    /// Processes a display event synchronously, executing side effects via `CitOps` + `QshTransport`.
    pub fn handle_display_info(
        &mut self,
        info: &[i32; 10],
        ops: &dyn CitOps,
        qsh: &mut dyn QshTransport,
    ) -> Result<Vec<DisplayAction>, TransportError> {
        let now_ns = ops.monotonic_time_ns();
        let actions = self.display.on_display_info(info, now_ns);
        for act in &actions {
            if let DisplayAction::SendBacklightOem { power_state, .. } = *act {
                let _ = qsh.set_backlight(power_state.max(0) as u32)?;
            } else {
                self.apply_local_display_action(act.clone(), ops);
            }
        }
        Ok(actions)
    }

    /// Processes a display event non-blockingly, dispatching QSH backlight updates to `qsh_io`.
    pub fn handle_display_info_async(
        &mut self,
        info: &[i32; 10],
        now_ns: u64,
        ops: &dyn CitOps,
        qsh: &dyn QshDispatcher,
    ) -> Vec<DisplayAction> {
        let ts = if now_ns == 0 {
            ops.monotonic_time_ns()
        } else {
            now_ns
        };
        let actions = self.display.on_display_info(info, ts);
        for act in &actions {
            if let DisplayAction::SendBacklightOem { power_state, .. } = *act {
                qsh.dispatch_backlight(power_state.max(0) as u32);
            } else {
                self.apply_local_display_action(act.clone(), ops);
            }
        }
        actions
    }

    /// Acquires a CWB buffer slot respecting Q-04 in-flight ownership and post-`screen_on` drop,
    /// without performing the binder `submit_cwb_buffer` IPC while holding the pipeline mutex.
    pub fn acquire_cwb_slot(
        &mut self,
        req: CwbDumpRequest,
        ops: &dyn CitOps,
    ) -> Result<Option<(usize, u64)>, CwbAcquireError> {
        if self.display.should_drop_cwb_frame() {
            return Ok(None);
        }
        if req.brightness > 0 {
            self.last_cwb_brightness = req.brightness;
        }
        let now_ns = ops.monotonic_time_ns();
        let pair = self.cwb.acquire_for_submit(now_ns)?;
        Ok(Some(pair))
    }

    /// Records a CWB submission or writeback error, releasing the handle and arming backoff.
    pub fn on_cwb_error(&mut self, handle_id: Option<u64>, now_ns: u64) {
        self.cwb.on_cwb_error(handle_id, now_ns);
    }

    /// Requests a CWB dump respecting Q-04 in-flight ownership and post-`screen_on` drop.
    pub fn request_cwb_dump(
        &mut self,
        req: CwbDumpRequest,
        ops: &dyn CitOps,
    ) -> Result<Option<(usize, u64)>, CwbAcquireError> {
        let Some((slot, handle_id)) = self.acquire_cwb_slot(req, ops)? else {
            return Ok(None);
        };
        if ops.submit_cwb_buffer(handle_id).is_err() {
            let now_ns = ops.monotonic_time_ns();
            self.cwb.on_cwb_error(Some(handle_id), now_ns);
            return Err(CwbAcquireError::BackoffActive);
        }
        Ok(Some((slot, handle_id)))
    }

    /// Returns the best available brightness value for RGB parsing and ALS inference.
    pub fn effective_brightness(&self, ops: &dyn CitOps) -> i32 {
        if self.display.current_br > 0 {
            self.display.current_br
        } else if self.last_cwb_brightness > 0 {
            self.last_cwb_brightness
        } else if self.display.last_info0 > 0 {
            self.display.last_info0
        } else {
            ops.read_backlight().unwrap_or(0)
        }
    }

    /// Phase 1 of lock-decoupled CWB completion: marks `InFlight -> Ready` and returns
    /// `(slot_idx, effective_brightness, parser_handle)` so RGB parsing runs without holding
    /// the main `PipelineEngine` mutex.
    pub fn begin_cwb_done(
        &mut self,
        handle_id: u64,
        ops: &dyn CitOps,
    ) -> Result<(usize, i32, Arc<Mutex<RgbParser>>), &'static str> {
        let slot = self
            .cwb
            .on_cwb_done(handle_id)
            .ok_or("unknown or non-inflight CWB handle")?;
        let br = self.effective_brightness(ops);
        Ok((slot, br, Arc::clone(&self.rgb_parser)))
    }

    /// Phase 2 of lock-decoupled CWB completion: releases `Ready -> Idle` and caches parsed RGB.
    pub fn finish_cwb_done(
        &mut self,
        slot: usize,
        parsed: Result<RgbParseResult, &'static str>,
    ) -> Result<RgbParseResult, &'static str> {
        let _ = self.cwb.release_after_parse(slot);
        let res = parsed?;
        self.last_rgb = Some(res.clone());
        Ok(res)
    }

    /// Handles `NotifyCWBBufferDone` for either a full-panel frame (`origin = (0, 0)`) or
    /// an aligned cropped ROI buffer (`origin = (x0, y0)`, e.g. 150x128 with Gralloc stride).
    #[allow(clippy::too_many_arguments)]
    pub fn on_cwb_buffer_done_origin(
        &mut self,
        handle_id: u64,
        brightness: i32,
        timestamp_ns: u64,
        frame_rgb: &[u8],
        origin_x: usize,
        origin_y: usize,
        width: usize,
        height: usize,
        stride_pixels: usize,
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        let slot = self
            .cwb
            .on_cwb_done(handle_id)
            .ok_or("unknown or non-inflight CWB handle")?;
        let parsed = self.rgb_parser.lock().unwrap().parse_frame_origin_state5(
            brightness,
            timestamp_ns,
            frame_rgb,
            origin_x,
            origin_y,
            width,
            height,
            stride_pixels,
            channels,
        );
        self.finish_cwb_done(slot, parsed)
    }

    /// Handles `NotifyCWBBufferDone` on a full-width frame (or top strip of width `width` >= `x0+roi_w`):
    /// parses ROI zero-copy, releases slot back to `Idle`, and caches latest quadrant RGB averages.
    pub fn on_cwb_buffer_done_frame(
        &mut self,
        handle_id: u64,
        brightness: i32,
        timestamp_ns: u64,
        frame_rgb: &[u8],
        width: usize,
        height: usize,
        channels: usize,
    ) -> Result<RgbParseResult, &'static str> {
        self.on_cwb_buffer_done_origin(
            handle_id,
            brightness,
            timestamp_ns,
            frame_rgb,
            0,
            0,
            width,
            height,
            width,
            channels,
        )
    }

    /// Handles `NotifyCWBBufferDone`: parses ROI zero-copy, releases slot back to `Idle`,
    /// and caches latest quadrant RGB averages.
    pub fn on_cwb_buffer_done_roi(
        &mut self,
        handle_id: u64,
        brightness: i32,
        timestamp_ns: u64,
        roi_rgb: &[u8],
    ) -> Result<RgbParseResult, &'static str> {
        let slot = self
            .cwb
            .on_cwb_done(handle_id)
            .ok_or("unknown or non-inflight CWB handle")?;
        let parsed = self
            .rgb_parser
            .lock()
            .unwrap()
            .parse_roi_state5(brightness, timestamp_ns, roi_rgb, 3);
        self.finish_cwb_done(slot, parsed)
    }

    fn compute_als_output(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
    ) -> Option<(ProcessOutput, bool)> {
        if self.display.power_state == 0 {
            return None;
        }
        let rgb = self.last_rgb.as_ref()?;
        let snap = service.snapshot();
        let cali = snap.cali.as_ref()?;
        let input = build_input_data(
            br51,
            self.display.flatmode,
            &rgb.quadrants,
            br_clone,
            raw_sensor_f32,
        );
        let cwb_rgb = [
            input.sensor_channels[0],
            input.sensor_channels[1],
            input.sensor_channels[2],
        ];
        let out = process_als_active(
            &mut self.als,
            &self.model,
            5,
            &cali.cali_rows_a,
            &snap.config.ori_rows_b,
            &snap.config.channel_coef,
            &cali.channel_scale,
            &input.model_input,
            cwb_rgb,
        );
        let send_lux = should_report_lux(
            self.als.last_reported_lux,
            out.output_lux,
            out.gate_triggered,
        );
        if send_lux {
            self.als.last_reported_lux = out.output_lux;
        }
        Some((out, send_lux))
    }

    /// Executes ALS calculation synchronously and forwards final lux via `QshTransport`
    /// only when the event-driven change gate fires (no heartbeat).
    pub fn on_sensor_sample(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
        qsh: &mut dyn QshTransport,
    ) -> Result<Option<ProcessOutput>, TransportError> {
        let Some((out, send_lux)) =
            self.compute_als_output(service, br51, br_clone, raw_sensor_f32)
        else {
            return Ok(None);
        };
        if send_lux {
            let _ = qsh.set_lux(out.output_lux)?;
        }
        Ok(Some(out))
    }

    /// Executes ALS calculation and forwards final lux non-blockingly via `QshDispatcher`
    /// only when the event-driven change gate fires (no heartbeat).
    pub fn on_sensor_sample_async(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
        qsh: &dyn QshDispatcher,
    ) -> Option<ProcessOutput> {
        let (out, send_lux) =
            self.compute_als_output(service, br51, br_clone, raw_sensor_f32)?;
        if send_lux {
            qsh.dispatch_lux(out.output_lux);
        }
        Some(out)
    }
}

/// Spawns the `cwb_dump` worker thread (`SCHED_OTHER` normal priority so WALT/EAS keeps it on
/// Silver efficiency cores instead of RT-boosting Gold/Prime cores), coalescing queued bursts
/// and releasing the pipeline mutex before calling `submit_cwb_buffer`.
pub fn spawn_cwb_dump_worker(
    rx: Receiver<CwbDumpRequest>,
    pipeline: Arc<Mutex<PipelineEngine>>,
    ops: Arc<dyn CitOps>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("cwb_dump".into())
        .stack_size(WORKER_STACK_SIZE)
        .spawn(move || {
            cit_info!("cwb_dump: thread started (SCHED_OTHER, coalescing)");
            let skip_throttle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
            let submit_err_throttle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
            let mut first_submit_logged = false;

            while let Ok(mut req) = rx.recv() {
                let acquired = {
                    let mut eng = pipeline.lock().unwrap();
                    if eng.display.should_drop_cwb_frame() {
                        Ok(None)
                    } else {
                        // Coalesce any burst of queued triggerCwbDump requests into the latest one.
                        while let Ok(newer) = rx.try_recv() {
                            req = newer;
                        }
                        eng.acquire_cwb_slot(req, ops.as_ref())
                    }
                };
                match acquired {
                    Ok(Some((slot, hid))) => {
                        if let Err(err) = ops.submit_cwb_buffer(hid) {
                            let now_ns = ops.monotonic_time_ns();
                            if let Some(sup) = submit_err_throttle.check(now_ns) {
                                cit_warn!(
                                    "cwb_dump: submit_cwb_buffer(slot={slot}, handle={hid}) failed: {err} (suppressed={sup})"
                                );
                            }
                            let mut eng = pipeline.lock().unwrap();
                            eng.on_cwb_error(Some(hid), now_ns);
                        } else if !first_submit_logged {
                            first_submit_logged = true;
                            cit_info!(
                                "cwb_dump: first submit_cwb_buffer OK (slot={slot}, handle={hid}, br={})",
                                req.brightness
                            );
                        } else {
                            cit_debug!(
                                "cwb_dump: submit_cwb_buffer OK (slot={slot}, handle={hid})"
                            );
                        }
                    }
                    Ok(None) => {
                        cit_debug!("cwb_dump: dropped frame after screen_on");
                    }
                    Err(reason) => {
                        let now_ns = ops.monotonic_time_ns();
                        if matches!(reason, CwbAcquireError::DisplayOff) {
                            cit_debug!("cwb_dump: skipped ({reason:?})");
                        } else if let Some(sup) = skip_throttle.check(now_ns) {
                            cit_warn!("cwb_dump: skipped ({reason:?}, suppressed={sup})");
                        }
                    }
                }
            }
        })
        .expect("spawn cwb_dump thread")
}

/// Handle for the `DisplayInfo` thread supporting clean wakeup of the blocking `poll(-1)` loop.
pub struct DisplayInfoHandle {
    stop: Arc<AtomicBool>,
    waker: Arc<Mutex<Option<DispFeatureWaker>>>,
    join: Option<JoinHandle<()>>,
}

impl DisplayInfoHandle {
    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(w) = self.waker.lock().unwrap().as_ref() {
            w.wake();
        }
        if let Some(j) = self.join.take() {
            let _ = j.join();
        }
    }
}

impl Drop for DisplayInfoHandle {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Spawns the `DisplayInfo` background monitor (`nice 10`, stack 128 KB):
/// - Primary path: event-driven `/dev/mi_display/disp_feature` (`poll(-1)` = 0 wakeups/s in idle).
/// - Fallback path (host/missing node): adaptive slow sysfs poll (200 ms ON / 1000 ms OFF).
pub fn spawn_display_info_worker(
    pipeline: Arc<Mutex<PipelineEngine>>,
    ops: Arc<dyn CitOps>,
    qsh: Arc<dyn QshDispatcher>,
    stop: Arc<AtomicBool>,
) -> DisplayInfoHandle {
    let waker_slot: Arc<Mutex<Option<DispFeatureWaker>>> = Arc::new(Mutex::new(None));
    let waker_bg = Arc::clone(&waker_slot);
    let stop_bg = Arc::clone(&stop);

    let join = thread::Builder::new()
        .name("DisplayInfo".into())
        .stack_size(WORKER_STACK_SIZE)
        .spawn(move || {
            let _ = apply_worker_nice();
            let mut last_br: Option<i32> = None;
            let mut last_power: Option<i32> = None;
            let mut last_flat: Option<i32> = None;

            let apply_power = |power: i32,
                               br_hint: Option<i32>,
                               last_power: &mut Option<i32>| {
                if *last_power != Some(power) {
                    cit_info!(
                        "DisplayInfo: power transition {:?} -> {power} (backlight={br_hint:?})",
                        *last_power
                    );
                    let now_ns = ops.monotonic_time_ns();
                    let info = [-1, -1, -1, -1, 0, power, -1, 0, 0, 0];
                    let mut eng = pipeline.lock().unwrap();
                    eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                    *last_power = Some(power);
                }
            };

            let apply_brightness = |br: i32, last_br: &mut Option<i32>| {
                if *last_br != Some(br) {
                    cit_debug!("DisplayInfo: brightness {:?} -> {br}", *last_br);
                    let now_ns = ops.monotonic_time_ns();
                    let info = [-1, -1, br, -1, 0, -1, -1, 0, 0, 0];
                    let mut eng = pipeline.lock().unwrap();
                    eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                    *last_br = Some(br);
                }
            };

            let apply_flatmode = |flat: i32, last_flat: &mut Option<i32>| {
                if *last_flat != Some(flat) {
                    cit_info!("DisplayInfo: flatmode {:?} -> {flat}", *last_flat);
                    let now_ns = ops.monotonic_time_ns();
                    let info = [-1, -1, -1, -1, 0, -1, flat, 0, 0, 0];
                    let mut eng = pipeline.lock().unwrap();
                    eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                    *last_flat = Some(flat);
                }
            };

            // Open event-driven `/dev/mi_display/disp_feature` BEFORE seeding initial sysfs state
            // so no transition between sysfs read and poll() can be missed.
            let mut monitor =
                match DispFeatureMonitor::open(DEFAULT_DISP_FEATURE_PATH, MI_DISP_PRIMARY) {
                    Ok(mon) => {
                        *waker_bg.lock().unwrap() = Some(mon.waker());
                        cit_info!(
                            "DisplayInfo: event-driven {DEFAULT_DISP_FEATURE_PATH} active (nice={WORKER_NICE_LEVEL}, 0 idle wakeups)"
                        );
                        Some(mon)
                    }
                    Err(e) => {
                        cit_warn!(
                            "DisplayInfo: {DEFAULT_DISP_FEATURE_PATH} unavailable ({e}); using adaptive slow sysfs fallback with periodic recovery"
                        );
                        None
                    }
                };

            // Seed initial display state once from sysfs.
            let init_br = ops.read_backlight();
            let init_flat = ops.read_flatmode();
            cit_info!(
                "DisplayInfo: initial state backlight={init_br:?} flatmode={init_flat:?}"
            );
            if let Some(br) = init_br {
                let power = if br > 0 { 1 } else { 0 };
                if power == 0 {
                    // Started while display is already OFF: ensure HIDL sensor & Gralloc are idle.
                    ops.set_cwb_trigger_enabled(false);
                    ops.set_hidl_sensor_enabled(false);
                    ops.on_display_power_changed(false);
                    pipeline.lock().unwrap().cwb.set_display_power(false);
                    qsh.dispatch_backlight(0);
                    last_power = Some(0);
                } else {
                    apply_power(1, Some(br), &mut last_power);
                }
                apply_brightness(br, &mut last_br);
            }
            if let Some(flat) = init_flat {
                apply_flatmode(flat, &mut last_flat);
            }

            // B5: bounded-backoff recovery (5s -> 10s -> 30s -> 60s) from sysfs fallback back to
            // event-driven `poll(-1)` without ever altering the 200ms ON / 1000ms OFF fallback UX.
            const REOPEN_BACKOFF_SECS: [u64; 4] = [5, 10, 30, 60];
            let mut reopen_step: usize = 0;
            let mut next_reopen = Instant::now() + Duration::from_secs(REOPEN_BACKOFF_SECS[0]);
            let mut buf = [0u8; 1024];

            while !stop_bg.load(Ordering::Relaxed) {
                if let Some(mon) = monitor.take() {
                    let mut fatal_err = false;
                    while !stop_bg.load(Ordering::Relaxed) {
                        match mon.wait_and_dispatch(&mut buf, |ev| match ev {
                            DispFeatureEvent::Power(p) => {
                                apply_power(p, last_br, &mut last_power);
                            }
                            DispFeatureEvent::Brightness(br) => {
                                let inferred_power = if br > 0 { 1 } else { 0 };
                                if last_power != Some(inferred_power) {
                                    apply_power(inferred_power, Some(br), &mut last_power);
                                }
                                apply_brightness(br, &mut last_br);
                            }
                            DispFeatureEvent::BrightnessClone(_) => {}
                            DispFeatureEvent::FlatMode(flat) => {
                                apply_flatmode(flat, &mut last_flat);
                            }
                        }) {
                            Ok(true) => {}
                            Ok(false) => break,
                            Err(e) => {
                                cit_warn!("DisplayInfo: disp_feature poll/read error ({e}); switching to slow fallback with recovery");
                                fatal_err = true;
                                break;
                            }
                        }
                    }
                    *waker_bg.lock().unwrap() = None;
                    if stop_bg.load(Ordering::Relaxed) || !fatal_err {
                        break;
                    }
                    reopen_step = 0;
                    next_reopen = Instant::now() + Duration::from_secs(REOPEN_BACKOFF_SECS[0]);
                }

                // Adaptive slow fallback (200 ms screen-on / 1000 ms screen-off) with bounded-backoff
                // recovery back to event-driven `disp_feature`.
                if let Some(br) = ops.read_backlight() {
                    let power = if br > 0 { 1 } else { 0 };
                    apply_power(power, Some(br), &mut last_power);
                    apply_brightness(br, &mut last_br);
                }
                if let Some(flat) = ops.read_flatmode() {
                    apply_flatmode(flat, &mut last_flat);
                }

                if Instant::now() >= next_reopen {
                    match DispFeatureMonitor::open(DEFAULT_DISP_FEATURE_PATH, MI_DISP_PRIMARY) {
                        Ok(mon) => {
                            *waker_bg.lock().unwrap() = Some(mon.waker());
                            cit_info!(
                                "DisplayInfo: recovered event-driven {DEFAULT_DISP_FEATURE_PATH} (0 idle wakeups)"
                            );
                            reopen_step = 0;
                            // Sync sysfs once right after reopening so no edge is missed.
                            if let Some(br) = ops.read_backlight() {
                                let power = if br > 0 { 1 } else { 0 };
                                apply_power(power, Some(br), &mut last_power);
                                apply_brightness(br, &mut last_br);
                            }
                            if let Some(flat) = ops.read_flatmode() {
                                apply_flatmode(flat, &mut last_flat);
                            }
                            monitor = Some(mon);
                            continue;
                        }
                        Err(_) => {
                            reopen_step = (reopen_step + 1).min(REOPEN_BACKOFF_SECS.len() - 1);
                            next_reopen = Instant::now()
                                + Duration::from_secs(REOPEN_BACKOFF_SECS[reopen_step]);
                        }
                    }
                }

                let sleep_ms = if last_power == Some(1) { 200 } else { 1000 };
                thread::sleep(Duration::from_millis(sleep_ms));
            }
        })
        .expect("spawn DisplayInfo thread");

    DisplayInfoHandle {
        stop,
        waker: waker_slot,
        join: Some(join),
    }
}
