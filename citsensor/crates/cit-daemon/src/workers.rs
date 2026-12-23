// SPDX-License-Identifier: Apache-2.0
//! Thread scheduling (`SCHED_FIFO` prio 2 ONLY on `cwb_dump`, `nice 10` on workers)
//! and end-to-end ALS/CWB/Display/QSH runtime pipeline.

use crate::aidl_service::{CitServiceCore, CwbDumpRequest};
use crate::ops::CitOps;
use cit_core::als_pipeline::{
    build_input_data, process_als, AlsProcessorState, ProcessOutput,
};
use cit_core::config::PanelId;
use cit_core::cwb_tracker::{CwbAcquireError, CwbTracker};
use cit_core::display_state::{DisplayAction, DisplayStateMachine};
use cit_core::model_loader::{RgbGeomTables, WhiteModels};
use cit_core::rgb_parse::{RgbParseResult, RgbParser};
use cit_qsh::transport::{QshTransport, TransportError};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};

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
                let _ = apply_worker_nice();
                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        QshCommand::SetLux(lux) => {
                            if let Err(e) = transport.set_lux(lux) {
                                eprintln!("[cit-daemon][qsh_io] set_lux({lux}) error: {e}");
                            }
                        }
                        QshCommand::SetBacklight(state) => {
                            if let Err(e) = transport.set_backlight(state) {
                                eprintln!(
                                    "[cit-daemon][qsh_io] set_backlight({state}) error: {e}"
                                );
                            }
                        }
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
        })
    }

    /// Processes a display event, executes side effects via `CitOps` + `QshTransport`.
    pub fn handle_display_info(
        &mut self,
        info: &[i32; 10],
        ops: &dyn CitOps,
        qsh: &mut dyn QshTransport,
    ) -> Result<Vec<DisplayAction>, TransportError> {
        let now_ns = ops.monotonic_time_ns();
        let actions = self.display.on_display_info(info, now_ns);
        for act in &actions {
            match *act {
                DisplayAction::SetTriggerCwb(enabled) => {
                    ops.set_cwb_trigger_enabled(enabled);
                    if !enabled {
                        self.cwb.set_display_power(false);
                    }
                }
                DisplayAction::ClearCwbAndDropPostScreenOn { .. } => {
                    self.last_rgb = None;
                    self.cwb.set_display_power(true);
                }
                DisplayAction::SendBacklightOem { power_state, .. } => {
                    let _ = qsh.set_backlight(power_state.max(0) as u32)?;
                }
                DisplayAction::ResetSubClassFilters => {
                    self.als.reset_subclass_filters();
                }
            }
        }
        Ok(actions)
    }

    /// Requests a CWB dump respecting Q-04 in-flight ownership and post-`screen_on` drop.
    pub fn request_cwb_dump(
        &mut self,
        _req: CwbDumpRequest,
        ops: &dyn CitOps,
    ) -> Result<Option<(usize, u64)>, CwbAcquireError> {
        if self.display.should_drop_cwb_frame() {
            return Ok(None);
        }
        let now_ns = ops.monotonic_time_ns();
        let (slot, handle_id) = self.cwb.acquire_for_submit(now_ns)?;
        if ops.submit_cwb_buffer(handle_id).is_err() {
            self.cwb.on_cwb_error(Some(handle_id), now_ns);
            return Err(CwbAcquireError::BackoffActive);
        }
        Ok(Some((slot, handle_id)))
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

    /// Executes ALS calculation on incoming raw sensor event and forwards final lux via `QshTransport`.
    pub fn on_sensor_sample(
        &mut self,
        service: &CitServiceCore,
        br51: i32,
        br_clone: i32,
        raw_sensor_f32: [f32; 4],
        qsh: &mut dyn QshTransport,
    ) -> Result<Option<ProcessOutput>, TransportError> {
        let Some(rgb) = &self.last_rgb else {
            return Ok(None);
        };
        let snap = service.snapshot();
        let Some(cali) = &snap.cali else {
            return Ok(None);
        };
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
        let _ = qsh.set_lux(out.output_lux)?;
        self.als.last_reported_lux = out.output_lux;
        Ok(Some(out))
    }
}

/// Spawns the `cwb_dump` worker thread (`SCHED_FIFO` prio 2).
pub fn spawn_cwb_dump_worker(
    rx: Receiver<CwbDumpRequest>,
    ops: Arc<dyn CitOps>,
) -> JoinHandle<()> {
    thread::Builder::new()
        .name("cwb_dump".into())
        .spawn(move || {
            let _ = apply_cwb_rt_priority();
            let mut tracker = CwbTracker::new(&[17, 18]);
            while let Ok(_req) = rx.recv() {
                let now_ns = ops.monotonic_time_ns();
                if let Ok((_slot, hid)) = tracker.acquire_for_submit(now_ns) {
                    if ops.submit_cwb_buffer(hid).is_err() {
                        tracker.on_cwb_error(Some(hid), now_ns);
                    }
                }
            }
        })
        .expect("spawn cwb_dump thread")
}
