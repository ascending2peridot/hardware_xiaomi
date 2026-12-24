// SPDX-License-Identifier: Apache-2.0
//! Thread scheduling (`SCHED_FIFO` prio 2 ONLY on `cwb_dump`, `nice 10` on workers)
//! and end-to-end ALS/CWB/Display/QSH runtime pipeline.

use crate::aidl_service::{CitServiceCore, CwbDumpRequest};
use crate::log::{is_verbose, LogThrottle, DEFAULT_TELEMETRY_INTERVAL_NS};
use crate::ops::CitOps;
use crate::{cit_debug, cit_info, cit_warn};
use cit_core::als_pipeline::{
    build_input_data, process_als, AlsProcessorState, ProcessOutput,
};
use cit_core::config::PanelId;
use cit_core::cwb_tracker::{CwbAcquireError, CwbTracker};
use cit_core::display_state::{DisplayAction, DisplayStateMachine};
use cit_core::model_loader::{RgbGeomTables, WhiteModels};
use cit_core::rgb_parse::{RgbParseResult, RgbParser};
use cit_qsh::transport::{QshTransport, TransportError};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub const SCHED_FIFO: i32 = 1;
pub const CWB_DUMP_FIFO_PRIO: i32 = 2;
pub const WORKER_NICE_LEVEL: i32 = 10;

#[repr(C)]
struct SchedParam {
    sched_priority: i32,
}

extern "C" {
    fn sched_setscheduler(pid: i32, policy: i32, param: *const SchedParam) -> i32;
    fn setpriority(which: i32, who: u32, prio: i32) -> i32;
}

/// Applies `SCHED_FIFO` priority 2 to the calling thread (`cwb_dump` only, `13` D2).
/// Does NOT pin CPU affinity so kernel EAS retains power control.
pub fn apply_cwb_rt_priority() -> bool {
    let param = SchedParam {
        sched_priority: CWB_DUMP_FIFO_PRIO,
    };
    unsafe { sched_setscheduler(0, SCHED_FIFO, &param) == 0 }
}

/// Applies `nice 10` (`PRIO_PROCESS = 0`) to background worker threads.
pub fn apply_worker_nice() -> bool {
    unsafe { setpriority(0, 0, WORKER_NICE_LEVEL) == 0 }
}

#[derive(Debug, Clone, Copy)]
pub enum QshCommand {
    SetLux(f32),
    SetBacklight(u32),
    Shutdown,
}

/// Dedicated `qsh_io` worker decoupling ALS calculation from ADSP latency / SSR relookup.
pub struct QshWorkerHandle {
    tx: SyncSender<QshCommand>,
    join: Option<JoinHandle<()>>,
}

impl QshWorkerHandle {
    pub fn spawn<T: QshTransport + 'static>(mut transport: T) -> Self {
        let (tx, rx) = mpsc::sync_channel::<QshCommand>(32);
        let join = thread::Builder::new()
            .name("qsh_io".into())
            .spawn(move || {
                if apply_worker_nice() {
                    cit_info!("qsh_io: thread started (nice={WORKER_NICE_LEVEL})");
                } else {
                    cit_warn!("qsh_io: thread started (setpriority nice={WORKER_NICE_LEVEL} failed)");
                }
                let mut lux_ok_count: u64 = 0;
                let mut last_lux_log: Option<Instant> = None;
                let mut last_lux_logged_count: u64 = 0;
                let mut lux_err_count: u64 = 0;
                let mut last_err_log: Option<Instant> = None;
                let mut last_err_logged_count: u64 = 0;

                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        QshCommand::SetLux(lux) => match transport.set_lux(lux) {
                            Ok(ack) => {
                                lux_ok_count += 1;
                                let now = Instant::now();
                                let should_log = is_verbose()
                                    || last_lux_log.map_or(true, |t| now.duration_since(t) >= Duration::from_secs(5));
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
                                    || last_err_log.map_or(true, |t| now.duration_since(t) >= Duration::from_secs(5));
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
                        QshCommand::SetBacklight(state) => match transport.set_backlight(state) {
                            Ok(ack) => {
                                let ep = transport.transport_info().unwrap_or_default();
                                cit_info!(
                                    "qsh_io: set_backlight({state}) ACK txn={} report_id={} status={} {ep}",
                                    ack.txn_id,
                                    ack.report_id,
                                    ack.event.status
                                );
                            }
                            Err(e) => {
                                let ep = transport.transport_info().unwrap_or_default();
                                cit_warn!("qsh_io: set_backlight({state}) error: {e} {ep}");
                            }
                        },
                        QshCommand::Shutdown => break,
                    }
                }
            })
            .expect("spawn qsh_io thread");
        Self {
            tx,
            join: Some(join),
        }
    }

    pub fn send_lux_nonblocking(&self, lux: f32) -> bool {
        self.tx.try_send(QshCommand::SetLux(lux)).is_ok()
    }

    pub fn send_backlight_nonblocking(&self, state: u32) -> bool {
        self.tx.try_send(QshCommand::SetBacklight(state)).is_ok()
    }
}

impl Drop for QshWorkerHandle {
    fn drop(&mut self) {
        let _ = self.tx.try_send(QshCommand::Shutdown);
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
        if !self.send_lux_nonblocking(lux) {
            cit_warn!("qsh_io: command queue full, dropped set_lux({lux:.2})");
        }
    }

    fn dispatch_backlight(&self, state: u32) {
        if !self.send_backlight_nonblocking(state) {
            cit_warn!("qsh_io: command queue full, dropped set_backlight({state})");
        }
    }
}

/// Degraded fallback dispatcher used only on host builds without `AF_QIPCRTR` kernel support.
pub struct NoopQshDispatcher;

impl QshDispatcher for NoopQshDispatcher {
    fn dispatch_lux(&self, _lux: f32) {}
    fn dispatch_backlight(&self, _state: u32) {}
}

/// Synchronous, host-testable pipeline coordinator combining display state,
/// Q-04 CWB double-buffer tracker, `RgbParser`, `AlsProcessorState`, and `QshTransport`.
pub struct PipelineEngine {
    pub panel: PanelId,
    pub models: Arc<WhiteModels>,
    pub rgb_parser: RgbParser,
    pub display: DisplayStateMachine,
    pub cwb: CwbTracker,
    pub als: AlsProcessorState,
    pub last_rgb: Option<RgbParseResult>,
    pub last_cwb_brightness: i32,
}

impl PipelineEngine {
    pub fn new(
        panel: PanelId,
        service: &CitServiceCore,
        models: Arc<WhiteModels>,
        geom: &RgbGeomTables,
        cwb_handles: &[u64],
    ) -> Result<Self, &'static str> {
        let snap = service.snapshot();
        let rings = match panel {
            PanelId::PanelB => &geom.panel_b,
            PanelId::PanelA => &geom.panel_a,
        };
        let rgb_parser = RgbParser::new(&snap.config.cwb_info, rings, 2047)?;
        Ok(Self {
            panel,
            models,
            rgb_parser,
            display: DisplayStateMachine::default(),
            cwb: CwbTracker::new(cwb_handles),
            als: AlsProcessorState::default(),
            last_rgb: None,
            last_cwb_brightness: 0,
        })
    }

    fn apply_local_display_action(&mut self, act: DisplayAction, ops: &dyn CitOps) {
        match act {
            DisplayAction::SetTriggerCwb(enabled) => {
                ops.set_cwb_trigger_enabled(enabled);
                if !enabled {
                    self.cwb.set_display_power(false);
                }
            }
            DisplayAction::ClearCwbAndDropPostScreenOn { .. } => {
                self.last_rgb = None;
                self.cwb.set_display_power(true);
                ops.set_cwb_trigger_enabled(true);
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
        let slot = self
            .cwb
            .on_cwb_done(handle_id)
            .ok_or("unknown or non-inflight CWB handle")?;
        let parsed = self.rgb_parser.parse_frame_state5(
            brightness,
            timestamp_ns,
            frame_rgb,
            width,
            height,
            channels,
        );
        let _ = self.cwb.release_after_parse(slot);
        let res = parsed?;
        self.last_rgb = Some(res.clone());
        Ok(res)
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
            .parse_roi_state5(brightness, timestamp_ns, roi_rgb, 3);
        let _ = self.cwb.release_after_parse(slot);
        let res = parsed?;
        self.last_rgb = Some(res.clone());
        Ok(res)
    }

    fn compute_als_output(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
    ) -> Option<ProcessOutput> {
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
        let out = process_als(
            &mut self.als,
            &self.models,
            self.panel,
            5,
            &cali.cali_rows_a,
            &snap.config.ori_rows_b,
            &snap.config.channel_coef,
            &cali.channel_scale,
            &input.model_input,
            cwb_rgb,
        );
        self.als.last_reported_lux = out.output_lux;
        Some(out)
    }

    /// Executes ALS calculation synchronously and forwards final lux via `QshTransport`.
    pub fn on_sensor_sample(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
        qsh: &mut dyn QshTransport,
    ) -> Result<Option<ProcessOutput>, TransportError> {
        let Some(out) = self.compute_als_output(service, br51, br_clone, raw_sensor_f32) else {
            return Ok(None);
        };
        let _ = qsh.set_lux(out.output_lux)?;
        Ok(Some(out))
    }

    /// Executes ALS calculation and forwards final lux non-blockingly via `QshDispatcher`.
    pub fn on_sensor_sample_async(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
        qsh: &dyn QshDispatcher,
    ) -> Option<ProcessOutput> {
        let out = self.compute_als_output(service, br51, br_clone, raw_sensor_f32)?;
        qsh.dispatch_lux(out.output_lux);
        Some(out)
    }
}

/// Spawns the `cwb_dump` worker thread (`SCHED_FIFO` prio 2) sharing the unified `PipelineEngine`
/// (`CwbTracker` + `DisplayStateMachine`). Releases the mutex before calling `submit_cwb_buffer`
/// so synchronous `NotifyCWBBufferDone` callbacks cannot deadlock.
pub fn spawn_cwb_dump_worker(
    rx: Receiver<CwbDumpRequest>,
    pipeline: Arc<Mutex<PipelineEngine>>,
    ops: Arc<dyn CitOps>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("cwb_dump".into())
        .spawn(move || {
            if apply_cwb_rt_priority() {
                cit_info!("cwb_dump: thread started (SCHED_FIFO prio={CWB_DUMP_FIFO_PRIO})");
            } else {
                cit_warn!(
                    "cwb_dump: failed setting SCHED_FIFO prio={CWB_DUMP_FIFO_PRIO} (check CAP_SYS_NICE); running normal priority"
                );
            }
            let skip_throttle = LogThrottle::new(DEFAULT_TELEMETRY_INTERVAL_NS);
            let mut first_submit_logged = false;

            while let Ok(req) = rx.recv() {
                let acquired = {
                    let mut eng = pipeline.lock().unwrap();
                    eng.acquire_cwb_slot(req, ops.as_ref())
                };
                match acquired {
                    Ok(Some((slot, hid))) => {
                        if let Err(err) = ops.submit_cwb_buffer(hid) {
                            cit_warn!(
                                "cwb_dump: submit_cwb_buffer(slot={slot}, handle={hid}) failed: {err}"
                            );
                            let now_ns = ops.monotonic_time_ns();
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

/// Spawns the `DisplayInfo` background sysfs monitor thread (`nice 10`) mirroring stock `sub_ac89c`:
/// observes panel backlight and `flatmode_check` transitions and feeds them into `PipelineEngine`.
pub fn spawn_display_info_worker(
    pipeline: Arc<Mutex<PipelineEngine>>,
    ops: Arc<dyn CitOps>,
    qsh: Arc<dyn QshDispatcher>,
    stop: Arc<AtomicBool>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("DisplayInfo".into())
        .spawn(move || {
            let _ = apply_worker_nice();
            let init_br = ops.read_backlight();
            let init_flat = ops.read_flatmode();
            cit_info!(
                "DisplayInfo: thread started (nice={WORKER_NICE_LEVEL}, initial backlight={init_br:?}, flatmode={init_flat:?})"
            );
            let mut last_br: Option<i32> = None;
            let mut last_power: Option<i32> = None;
            let mut last_flat: Option<i32> = None;

            while !stop.load(Ordering::Relaxed) {
                if let Some(br) = ops.read_backlight() {
                    let power = if br > 0 { 1 } else { 0 };
                    let now_ns = ops.monotonic_time_ns();
                    if last_power != Some(power) {
                        cit_info!(
                            "DisplayInfo: power transition {:?} -> {power} (backlight={br})",
                            last_power
                        );
                        let info = [-1, -1, -1, -1, 0, power, -1, 0, 0, 0];
                        let mut eng = pipeline.lock().unwrap();
                        eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                        last_power = Some(power);
                    }
                    if last_br != Some(br) {
                        cit_debug!("DisplayInfo: brightness {:?} -> {br}", last_br);
                        let info = [-1, -1, br, -1, 0, -1, -1, 0, 0, 0];
                        let mut eng = pipeline.lock().unwrap();
                        eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                        last_br = Some(br);
                    }
                }
                if let Some(flat) = ops.read_flatmode() {
                    if last_flat != Some(flat) {
                        cit_info!("DisplayInfo: flatmode {:?} -> {flat}", last_flat);
                        let now_ns = ops.monotonic_time_ns();
                        let info = [-1, -1, -1, -1, 0, -1, flat, 0, 0, 0];
                        let mut eng = pipeline.lock().unwrap();
                        eng.handle_display_info_async(&info, now_ns, ops.as_ref(), qsh.as_ref());
                        last_flat = Some(flat);
                    }
                }
                thread::sleep(Duration::from_millis(50));
            }
        })
        .expect("spawn DisplayInfo thread")
}
