// SPDX-License-Identifier: Apache-2.0
//! Host end-to-end integration tests for `cit-daemon`:
//! - All 16 ICitSensorService methods + F1..F8 security negative tests
//! - Explicit `-ENOTSUP (-95)` enforcement for F6 / darkcal methods
//! - Full pipeline: DisplayInfo -> CWB double-buffer (Q-04) -> parseRgbData -> White_test -> process -> QSH set_lux

use cit_core::config::{parse_light_sensor_cali, parse_light_sensor_config, PanelId};
use cit_core::cwb_tracker::CwbAcquireError;
use cit_core::hall::{InputEvent, EV_SW, SW_LID};
use cit_core::model_loader::{load_rgb_geom_file, load_white_models_file};
use cit_core::persistence::write_atomic;
use cit_daemon::aidl_service::{
    CitServiceCore, CwbDumpRequest, RuntimeConfigSnapshot, ERR_INVAL, ERR_NOT_SUP, ERR_OK,
    LOCAL_CFG_CHANNEL_COEF, LOCAL_CFG_CHANNEL_SCALE,
};
use cit_daemon::disp_feature::{
    parse_disp_events, DispFeatureEvent, MI_DISP_EVENT_51_BRIGHTNESS, MI_DISP_EVENT_BACKLIGHT,
    MI_DISP_EVENT_BRIGHTNESS_CLONE, MI_DISP_EVENT_FLAT_MODE, MI_DISP_EVENT_POWER,
    REGISTERED_DISP_EVENTS,
};
use cit_daemon::ffi::{
    cit_rs_calibrate, cit_rs_channel_calibrate, cit_rs_collect_data, cit_rs_enable_log,
    cit_rs_get_calibrated, cit_rs_get_config, cit_rs_get_hall_event, cit_rs_get_reg_data,
    cit_rs_get_sensor_sn, cit_rs_init_hall_socket, cit_rs_mis_check, cit_rs_on_cwb_done,
    cit_rs_on_cwb_done_ex, cit_rs_on_cwb_error, cit_rs_on_display_info, cit_rs_on_sensor_sample,
    cit_rs_selftest, cit_rs_set_array_config, cit_rs_set_brightness, cit_rs_set_config,
    cit_rs_trigger_cwb_dump, clear_runtime, install_runtime, DaemonRuntime,
};
use cit_daemon::ops::CitOps;
use cit_daemon::workers::{spawn_cwb_dump_worker, PipelineEngine, QshWorkerHandle};
use cit_qsh::proto::{OemConfigEvent, Suid, OEM_CMD_SET_BACKLIGHT, OEM_CMD_SET_LUX, OEM_CONFIG_EVENT_MSG_ID};
use cit_qsh::transport::{OemAck, QshTransport, TransportError};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread;
use std::time::Duration;

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../../..")
        .canonicalize()
        .expect("repo root")
}

struct FakeCitOps {
    max_brightness: i32,
    written_brightness: AtomicI32,
    write_count: AtomicU64,
    submitted_handles: Mutex<Vec<u64>>,
    cwb_trigger_enabled: AtomicBool,
    hidl_sensor_enabled: AtomicBool,
    display_power_on: AtomicBool,
    hall_path: PathBuf,
    now_ns: AtomicU64,
}

impl FakeCitOps {
    fn new(hall_path: PathBuf) -> Self {
        Self {
            max_brightness: 2047,
            written_brightness: AtomicI32::new(-1),
            write_count: AtomicU64::new(0),
            submitted_handles: Mutex::new(Vec::new()),
            cwb_trigger_enabled: AtomicBool::new(true),
            hidl_sensor_enabled: AtomicBool::new(true),
            display_power_on: AtomicBool::new(true),
            hall_path,
            now_ns: AtomicU64::new(1_000_000_000),
        }
    }
}

impl CitOps for FakeCitOps {
    fn submit_cwb_buffer(&self, handle_id: u64) -> Result<(), i32> {
        self.submitted_handles.lock().unwrap().push(handle_id);
        Ok(())
    }

    fn set_cwb_trigger_enabled(&self, enabled: bool) {
        self.cwb_trigger_enabled.store(enabled, Ordering::SeqCst);
    }

    fn read_max_brightness(&self) -> Result<i32, i32> {
        Ok(self.max_brightness)
    }

    fn write_brightness(&self, value: i32) -> Result<(), i32> {
        self.written_brightness.store(value, Ordering::SeqCst);
        self.write_count.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    fn read_panel_id(&self) -> PanelId {
        PanelId::PanelB
    }

    fn hall_device_path(&self) -> PathBuf {
        self.hall_path.clone()
    }

    fn monotonic_time_ns(&self) -> u64 {
        self.now_ns.fetch_add(10_000_000, Ordering::SeqCst)
    }

    fn set_hidl_sensor_enabled(&self, enabled: bool) {
        self.hidl_sensor_enabled.store(enabled, Ordering::SeqCst);
    }

    fn on_display_power_changed(&self, screen_on: bool) {
        self.display_power_on.store(screen_on, Ordering::SeqCst);
    }
}

#[derive(Default, Clone)]
struct RecordingQsh {
    lux_log: Arc<Mutex<Vec<f32>>>,
    backlight_log: Arc<Mutex<Vec<u32>>>,
}

impl QshTransport for RecordingQsh {
    fn set_lux(&mut self, lux: f32) -> Result<OemAck, TransportError> {
        self.lux_log.lock().unwrap().push(lux);
        Ok(OemAck {
            txn_id: 1,
            report_id: 100,
            event: OemConfigEvent {
                suid: Suid::PERIDOT_DEFAULT,
                event_msg_id: OEM_CONFIG_EVENT_MSG_ID,
                timestamp: 1,
                status: 1,
                cmd: OEM_CMD_SET_LUX,
            },
        })
    }

    fn set_backlight(&mut self, state: u32) -> Result<OemAck, TransportError> {
        self.backlight_log.lock().unwrap().push(state);
        Ok(OemAck {
            txn_id: 1,
            report_id: 101,
            event: OemConfigEvent {
                suid: Suid::PERIDOT_DEFAULT,
                event_msg_id: OEM_CONFIG_EVENT_MSG_ID,
                timestamp: 1,
                status: 1,
                cmd: OEM_CMD_SET_BACKLIGHT,
            },
        })
    }
}

fn load_real_snapshot() -> RuntimeConfigSnapshot {
    let cfg = parse_light_sensor_config(
        &fs::read_to_string(
            repo_root().join("vendor/xiaomi/peridot/proprietary/odm/etc/sensors/config/lightSensorConfig.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let cali = parse_light_sensor_cali(
        &fs::read_to_string(
            repo_root().join("docs/citsensor/evidencias-runtime/107-lightSensorCali.json"),
        )
        .unwrap(),
    )
    .unwrap();
    RuntimeConfigSnapshot {
        config: cfg,
        cali: Some(cali),
    }
}

#[test]
fn test_all_16_aidl_methods_and_security_fixes_f1_to_f8() {
    let tmp = std::env::temp_dir().join(format!("cit_daemon_test_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp);
    let hall_file = tmp.join("hall_ev");
    let ev = InputEvent {
        tv_sec: 1,
        tv_usec: 2,
        kind: EV_SW,
        code: SW_LID,
        value: 1,
    };
    write_atomic(&hall_file, &ev.to_le_bytes()).unwrap();

    let ops = Arc::new(FakeCitOps::new(hall_file));
    let (cwb_tx, cwb_rx) = mpsc::sync_channel(8);
    let svc = CitServiceCore::new(ops.clone(), load_real_snapshot(), cwb_tx);

    // Tx 1 & 2: Hall (F8 safe O_RDONLY + Mutex)
    assert_eq!(svc.get_hall_event(), -1); // not initialized yet
    assert_eq!(svc.init_hall_socket(true), ERR_OK);
    assert_eq!(svc.get_hall_event(), 1);
    assert_eq!(svc.get_hall_event(), 3); // EOF
    assert_eq!(svc.init_hall_socket(false), ERR_OK);
    assert_eq!(svc.get_hall_event(), -1);

    // Tx 3, 4, 7, 8, 14, 15: Out-of-MVP methods MUST return -ENOTSUP (-95), never silent stock 0!
    assert_eq!(svc.calibrate(5, 1), ERR_NOT_SUP);
    assert_eq!(svc.channel_calibrate(5, 0, 1.0), ERR_NOT_SUP);
    assert_eq!(svc.selftest(5, 1), ERR_NOT_SUP);
    assert_eq!(svc.collect_data(5), ERR_NOT_SUP); // F5 disabled
    let mut sn = vec![0u16; 16];
    assert_eq!(svc.get_sensor_sn(5, &mut sn), ERR_NOT_SUP);
    assert_eq!(svc.get_reg_data(5), ERR_NOT_SUP);

    // Tx 5: getConfig (F1 OOB guard + valid local reads + QSH registry -ENOTSUP)
    let mut buf = vec![0.0f32; 4];
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_COEF, 10), ERR_INVAL); // OOB rejected!
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_COEF, -1), ERR_INVAL);
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_COEF, 4), ERR_OK);
    assert_eq!(buf[0], 1.297f32);
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_SCALE, 1), ERR_OK);
    assert_eq!(buf[0], 1.033781f32);
    assert_eq!(svc.get_config(5, &mut buf, 99, 1), ERR_NOT_SUP);

    // Tx 6: setConfig (COW snapshot semantics: prior Arc keeps old value; unique Arc mutates in place)
    assert_eq!(svc.set_config(5, LOCAL_CFG_CHANNEL_SCALE, f32::NAN), ERR_INVAL);
    let snap_before = svc.snapshot();
    assert_eq!(snap_before.cali.as_ref().unwrap().channel_scale[0], 1.033781);
    assert_eq!(svc.set_config(5, LOCAL_CFG_CHANNEL_SCALE, 1.05), ERR_OK);
    // Old snapshot held by concurrent reader MUST remain untouched (COW).
    assert_eq!(snap_before.cali.as_ref().unwrap().channel_scale[0], 1.033781);
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_SCALE, 1), ERR_OK);
    assert_eq!(buf[0], 1.05f32);
    drop(snap_before);
    // With unique ownership, Arc::make_mut updates in-place without cloning.
    let ptr_before = Arc::as_ptr(&svc.snapshot());
    assert_eq!(svc.set_config(5, LOCAL_CFG_CHANNEL_SCALE, 1.06), ERR_OK);
    let ptr_after = Arc::as_ptr(&svc.snapshot());
    assert_eq!(ptr_before, ptr_after);
    assert_eq!(svc.get_config(5, &mut buf, LOCAL_CFG_CHANNEL_SCALE, 1), ERR_OK);
    assert_eq!(buf[0], 1.06f32);
    assert_eq!(svc.set_config(5, 99, 1.0), ERR_NOT_SUP);

    // Tx 9: triggerCwbDump
    assert_eq!(svc.trigger_cwb_dump(1, 300, false), ERR_OK); // sensorType != 0 ignored
    assert!(cwb_rx.try_recv().is_err());
    assert_eq!(svc.trigger_cwb_dump(0, 300, true), ERR_OK);
    assert_eq!(
        cwb_rx.try_recv().unwrap(),
        CwbDumpRequest {
            brightness: 300,
            force: true
        }
    );

    // Tx 10 & 11: enableCitSensorServiceLog + getCalibrated
    svc.enable_log(true);
    assert!(svc.verbose_enabled());
    assert_eq!(svc.get_calibrated(), "0");

    // Tx 12: setBrightness (F3 security fix: reject invalid WITHOUT writing sysfs)
    assert_eq!(svc.set_brightness(-1), ERR_INVAL);
    assert_eq!(svc.set_brightness(2048), ERR_INVAL);
    assert_eq!(ops.write_count.load(Ordering::SeqCst), 0);
    assert_eq!(svc.set_brightness(512), ERR_OK);
    assert_eq!(ops.written_brightness.load(Ordering::SeqCst), 512);
    assert_eq!(ops.write_count.load(Ordering::SeqCst), 1);

    // Tx 13: setArrayConfig (F2 OOB read guard)
    let mut arr = vec![1.0f32; 4];
    assert_eq!(svc.set_array_config(5, &mut arr, 10), ERR_INVAL); // length > data.len()
    assert_eq!(svc.set_array_config(5, &mut arr, -1), ERR_INVAL);
    assert_eq!(svc.set_array_config(5, &mut arr, 64), ERR_INVAL); // > 63
    assert_eq!(svc.set_array_config(5, &mut arr, 4), ERR_NOT_SUP);

    // Tx 16: misCheck (explicitly disabled without libmisight)
    svc.mis_check();

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn test_end_to_end_pipeline_with_real_roi_and_q04_guard() {
    let ops = Arc::new(FakeCitOps::new(PathBuf::from("/dev/null")));
    let (cwb_tx, _cwb_rx) = mpsc::sync_channel(8);
    let svc = CitServiceCore::new(ops.clone(), load_real_snapshot(), cwb_tx);

    let models = Arc::new(
        load_white_models_file(
            &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_white_model.bin"),
        )
        .unwrap(),
    );
    let geom = load_rgb_geom_file(
        &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_rgb_geom.bin"),
    )
    .unwrap();

    let mut engine = PipelineEngine::new(PanelId::PanelB, &svc, models, &geom, &[17, 18]).unwrap();
    let mut qsh = RecordingQsh::default();

    // 1. Screen turns ON (0 -> 1): sends set_backlight(1) and arms single-frame drop.
    engine
        .handle_display_info(&[-1, -1, -1, -1, 0, 1, -1, 0, 0, 0], ops.as_ref(), &mut qsh)
        .unwrap();
    assert_eq!(*qsh.backlight_log.lock().unwrap(), vec![1]);

    // First CWB dump after screen_on is dropped (`63-logcat-display-real.txt`).
    assert_eq!(
        engine
            .request_cwb_dump(
                CwbDumpRequest {
                    brightness: 269,
                    force: false
                },
                ops.as_ref()
            )
            .unwrap(),
        None
    );

    // Next two CWB submits acquire handles 17 and 18 (double-buffering); 3rd rejected (Q-04!).
    let (_, h0) = engine
        .request_cwb_dump(
            CwbDumpRequest {
                brightness: 269,
                force: false,
            },
            ops.as_ref(),
        )
        .unwrap()
        .unwrap();
    let (_, h1) = engine
        .request_cwb_dump(
            CwbDumpRequest {
                brightness: 269,
                force: false,
            },
            ops.as_ref(),
        )
        .unwrap()
        .unwrap();
    assert_eq!((h0, h1), (17, 18));
    assert_eq!(
        engine.request_cwb_dump(
            CwbDumpRequest {
                brightness: 269,
                force: false
            },
            ops.as_ref()
        ),
        Err(CwbAcquireError::NoIdleSlot)
    );

    // 2. Feed real top-strip CWB capture `46-roi-same.bin.gz` (1280x125x3) at w1=269 -> parses & releases slot 17.
    let roi_gz = repo_root().join("docs/citsensor/evidencias-runtime/46-roi-same.bin.gz");
    let frame_strip = Command::new("gzip")
        .args(["-dc", roi_gz.to_str().unwrap()])
        .output()
        .unwrap()
        .stdout;
    let rgb = engine
        .on_cwb_buffer_done_frame(h0, 269, 1_000_000, &frame_strip, 1280, 125, 3)
        .unwrap();
    assert!(rgb.quadrants[0][0] > 35.0 && rgb.quadrants[0][0] < 36.0);

    // 3. Sensor sample triggers White_test + calibrate + process + QSH set_lux!
    let out = engine
        .on_sensor_sample(&svc, 269, 1000, [14905.264, 1947.3684, 19.0, 1024.0], &mut qsh)
        .unwrap()
        .unwrap();
    assert!(out.output_lux > 0.0 && out.output_lux.is_finite());
    assert_eq!(qsh.lux_log.lock().unwrap().len(), 1);
    assert_eq!(qsh.lux_log.lock().unwrap()[0], out.output_lux);

    // Identical consecutive sample is suppressed by event-driven change gate (no heartbeat).
    let _ = engine
        .on_sensor_sample(&svc, 269, 1000, [14905.264, 1947.3684, 19.0, 1024.0], &mut qsh)
        .unwrap()
        .unwrap();
    assert_eq!(qsh.lux_log.lock().unwrap().len(), 1);

    // B1: >5% change in unused raw channel 2 triggers `gate_triggered = true` while keeping
    // `output_lux` bit-identical -> must NOT emit duplicate QMI `SetLux` to ADSP.
    let out_b1 = engine
        .on_sensor_sample(&svc, 269, 1000, [14905.264, 1947.3684, 250.0, 1024.0], &mut qsh)
        .unwrap()
        .unwrap();
    assert!(out_b1.gate_triggered);
    assert_eq!(out_b1.output_lux.to_bits(), out.output_lux.to_bits());
    assert_eq!(qsh.lux_log.lock().unwrap().len(), 1);

    // 4. Screen OFF (1 -> 0) disables CWB trigger, sends set_backlight(0), disables HIDL sensor,
    //    notifies Gralloc power-off, clears in-flight state, and short-circuits sensor samples.
    engine
        .handle_display_info(&[-1, -1, -1, -1, 0, 0, -1, 0, 0, 0], ops.as_ref(), &mut qsh)
        .unwrap();
    assert!(!ops.cwb_trigger_enabled.load(Ordering::SeqCst));
    assert!(!ops.hidl_sensor_enabled.load(Ordering::SeqCst));
    assert!(!ops.display_power_on.load(Ordering::SeqCst));
    assert_eq!(*qsh.backlight_log.lock().unwrap(), vec![1, 0]);
    assert_eq!(engine.cwb.in_flight_count(), 0);
    assert!(engine
        .on_sensor_sample(&svc, 0, 0, [14905.264, 1947.3684, 19.0, 1024.0], &mut qsh)
        .unwrap()
        .is_none());

    // 5. Async `qsh_io` worker delivers commands without blocking caller (including B6 waiter gating).
    let rec = RecordingQsh::default();
    let lux_log = rec.lux_log.clone();
    let bl_log = rec.backlight_log.clone();
    {
        let worker = QshWorkerHandle::spawn(rec);
        assert!(worker.send_backlight_nonblocking(1));
        assert!(worker.send_lux_nonblocking(42.5));
        thread::sleep(Duration::from_millis(20));
        assert!(worker.send_lux_nonblocking(55.0));
        assert!(worker.send_backlight_nonblocking(0));
        thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(*bl_log.lock().unwrap(), vec![1, 0]);
    assert_eq!(lux_log.lock().unwrap()[0], 42.5);
}

static TEST_RUNTIME_LOCK: Mutex<()> = Mutex::new(());

#[test]
fn test_c_abi_aidl_dispatch_and_unified_runtime_callbacks() {
    let _rt_guard = TEST_RUNTIME_LOCK.lock().unwrap();
    let ops = Arc::new(FakeCitOps::new(PathBuf::from("/dev/null")));
    let (cwb_tx, cwb_rx) = mpsc::sync_channel(16);
    let svc = Arc::new(CitServiceCore::new(ops.clone(), load_real_snapshot(), cwb_tx));

    let models = Arc::new(
        load_white_models_file(
            &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_white_model.bin"),
        )
        .unwrap(),
    );
    let geom = load_rgb_geom_file(
        &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_rgb_geom.bin"),
    )
    .unwrap();

    let engine = Arc::new(Mutex::new(
        PipelineEngine::new(PanelId::PanelB, &svc, models, &geom, &[17, 18]).unwrap(),
    ));
    let rec = RecordingQsh::default();
    let lux_log = rec.lux_log.clone();
    let bl_log = rec.backlight_log.clone();
    let qsh = Arc::new(QshWorkerHandle::spawn(rec));

    install_runtime(Arc::new(DaemonRuntime {
        service: svc.clone(),
        pipeline: engine.clone(),
        ops: ops.clone(),
        qsh: qsh.clone(),
    }));
    let cwb_worker = spawn_cwb_dump_worker(cwb_rx, engine.clone(), ops.clone());

    // 1. Exercise all 16 `cit_rs_*` C ABI exports called by `shim/aidl_ndk_fallback.cpp`.
    assert_eq!(cit_rs_init_hall_socket(false), ERR_OK);
    assert_eq!(cit_rs_get_hall_event(), -1);
    assert_eq!(cit_rs_calibrate(5, 1), ERR_NOT_SUP);
    assert_eq!(cit_rs_channel_calibrate(5, 0, 1.0), ERR_NOT_SUP);
    let mut cfg_buf = [0.0f32; 4];
    assert_eq!(
        unsafe { cit_rs_get_config(5, cfg_buf.as_mut_ptr(), cfg_buf.len(), LOCAL_CFG_CHANNEL_COEF, 4) },
        ERR_OK
    );
    assert_eq!(cfg_buf[0], 1.297f32);
    assert_eq!(cit_rs_set_config(5, LOCAL_CFG_CHANNEL_SCALE, 1.05), ERR_OK);
    assert_eq!(cit_rs_selftest(5, 1), ERR_NOT_SUP);
    assert_eq!(cit_rs_collect_data(5), ERR_NOT_SUP);
    cit_rs_enable_log(true);
    let mut cal_buf = [0u8; 32];
    let cal_n = unsafe { cit_rs_get_calibrated(cal_buf.as_mut_ptr(), cal_buf.len()) };
    assert_eq!(&cal_buf[..cal_n as usize], b"0");
    assert_eq!(cit_rs_set_brightness(-5), ERR_INVAL); // F3 guard via C ABI
    assert_eq!(cit_rs_set_brightness(269), ERR_OK);
    let mut arr_buf = [1.0f32; 4];
    assert_eq!(
        unsafe { cit_rs_set_array_config(5, arr_buf.as_mut_ptr(), arr_buf.len(), 4) },
        ERR_NOT_SUP
    );
    let mut sn_buf = [0u16; 8];
    assert_eq!(unsafe { cit_rs_get_sensor_sn(5, sn_buf.as_mut_ptr(), sn_buf.len()) }, ERR_NOT_SUP);
    assert_eq!(cit_rs_get_reg_data(5), ERR_NOT_SUP);
    cit_rs_mis_check();

    // 2. Drive display ON -> brightness -> AIDL triggerCwbDump -> unified cwb_dump worker -> CWB done -> sensor sample -> QSH lux!
    let info_on = [-1, -1, -1, -1, 0, 1, -1, 0, 0, 0];
    let info_br = [-1, -1, 269, -1, 0, -1, -1, 0, 0, 0];
    unsafe {
        cit_rs_on_display_info(info_on.as_ptr(), 100, std::ptr::null_mut());
        cit_rs_on_display_info(info_br.as_ptr(), 200, std::ptr::null_mut());
    }
    // 1st trigger dropped post-screen-on; 2nd submits handle 17 via unified `cwb_dump` worker!
    assert_eq!(cit_rs_trigger_cwb_dump(0, 269, false), ERR_OK);
    assert_eq!(cit_rs_trigger_cwb_dump(0, 269, false), ERR_OK);
    thread::sleep(Duration::from_millis(30));
    assert_eq!(*ops.submitted_handles.lock().unwrap(), vec![17]);

    let roi_gz = repo_root().join("docs/citsensor/evidencias-runtime/46-roi-same.bin.gz");
    let frame_strip = Command::new("gzip")
        .args(["-dc", roi_gz.to_str().unwrap()])
        .output()
        .unwrap()
        .stdout;
    unsafe {
        cit_rs_on_cwb_done(
            17,
            frame_strip.as_ptr(),
            1280,
            125,
            1280,
            1_000_000,
            std::ptr::null_mut(),
        );
        cit_rs_on_sensor_sample(14905.264, 1947.3684, 19.0, 1024.0, 2_000_000, std::ptr::null_mut());
    }
    thread::sleep(Duration::from_millis(30));

    assert_eq!(*bl_log.lock().unwrap(), vec![1]);
    assert_eq!(lux_log.lock().unwrap().len(), 1);
    assert!(lux_log.lock().unwrap()[0] > 0.0 && lux_log.lock().unwrap()[0].is_finite());

    // Sample-driven auto-trigger should have submitted handle 18 after slot 17 completed.
    assert_eq!(*ops.submitted_handles.lock().unwrap(), vec![17, 18]);

    // While handle 18 is still in flight, another sensor sample must not submit a duplicate.
    unsafe {
        cit_rs_on_sensor_sample(14905.264, 1947.3684, 19.0, 1024.0, 3_000_000, std::ptr::null_mut());
    }
    thread::sleep(Duration::from_millis(30));
    assert_eq!(*ops.submitted_handles.lock().unwrap(), vec![17, 18]);

    // Also exercise error callback path cleanly on the in-flight handle 18.
    unsafe {
        cit_rs_on_cwb_error(18, -5, std::ptr::null_mut());
    }
    thread::sleep(Duration::from_millis(10));

    clear_runtime();
    drop(svc);
    let _ = cwb_worker.join();
}

#[test]
fn test_disp_feature_event_parser_and_strided_roi_validation() {
    // B2: `MI_DISP_EVENT_BRIGHTNESS_CLONE` is NOT subscribed in the kernel ioctl list,
    // while POWER, BACKLIGHT, 51_BRIGHTNESS (for HBM updates), and FLAT_MODE remain subscribed.
    assert!(!REGISTERED_DISP_EVENTS.contains(&MI_DISP_EVENT_BRIGHTNESS_CLONE));
    assert!(REGISTERED_DISP_EVENTS.contains(&MI_DISP_EVENT_POWER));
    assert!(REGISTERED_DISP_EVENTS.contains(&MI_DISP_EVENT_BACKLIGHT));
    assert!(REGISTERED_DISP_EVENTS.contains(&MI_DISP_EVENT_51_BRIGHTNESS));
    assert!(REGISTERED_DISP_EVENTS.contains(&MI_DISP_EVENT_FLAT_MODE));

    // Build packed kernel `struct disp_event_resp` records (12 B header + 4 B u32 payload):
    // 1. Primary display POWER = 0 (MI_DISP_POWER_ON -> logical 1)
    // 2. Primary display 51_BRIGHTNESS = 584
    // 3. Secondary display (disp_id = 1) FLAT_MODE = 1 (must be ignored for primary!)
    // 4. Primary display FLAT_MODE = 1
    // 5. Primary display POWER = 5 (MI_DISP_POWER_OFF -> logical 0)
    // 6. Trailing truncated garbage (must never panic)
    let mut pkt = Vec::new();
    let push_rec = |buf: &mut Vec<u8>, disp_id: i32, ev_type: u32, val: u32| {
        buf.extend_from_slice(&disp_id.to_le_bytes());
        buf.extend_from_slice(&ev_type.to_le_bytes());
        buf.extend_from_slice(&16u32.to_le_bytes());
        buf.extend_from_slice(&val.to_le_bytes());
    };
    push_rec(&mut pkt, 0, MI_DISP_EVENT_POWER, 0);
    push_rec(&mut pkt, 0, MI_DISP_EVENT_51_BRIGHTNESS, 584);
    push_rec(&mut pkt, 1, MI_DISP_EVENT_FLAT_MODE, 1);
    push_rec(&mut pkt, 0, MI_DISP_EVENT_FLAT_MODE, 1);
    push_rec(&mut pkt, 0, MI_DISP_EVENT_POWER, 5);
    pkt.extend_from_slice(&[0x00, 0x00, 0x00, 0x00, 0x01, 0x00]); // truncated tail

    let mut events = Vec::new();
    parse_disp_events(&pkt, 0, |ev| events.push(ev));
    assert_eq!(
        events,
        vec![
            DispFeatureEvent::Power(1),
            DispFeatureEvent::Brightness(584),
            DispFeatureEvent::FlatMode(1),
            DispFeatureEvent::Power(0),
        ]
    );

    // Verify `cit_rs_on_cwb_done_ex` returns 0 on valid aligned [820,0,970,128] strided ROI
    // and < 0 on invalid geometry (stride < width), enabling C++ automatic fallback.
    let _rt_guard = TEST_RUNTIME_LOCK.lock().unwrap();
    let ops = Arc::new(FakeCitOps::new(PathBuf::from("/dev/null")));
    let (cwb_tx, _cwb_rx) = mpsc::sync_channel(8);
    let svc = Arc::new(CitServiceCore::new(ops.clone(), load_real_snapshot(), cwb_tx));
    let models = Arc::new(
        load_white_models_file(
            &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_white_model.bin"),
        )
        .unwrap(),
    );
    let geom = load_rgb_geom_file(
        &repo_root().join("device/xiaomi/peridot/configs/citsensor/citsensor_rgb_geom.bin"),
    )
    .unwrap();
    let engine = Arc::new(Mutex::new(
        PipelineEngine::new(PanelId::PanelB, &svc, models, &geom, &[17, 18]).unwrap(),
    ));
    let qsh = Arc::new(QshWorkerHandle::spawn(RecordingQsh::default()));
    install_runtime(Arc::new(DaemonRuntime {
        service: svc.clone(),
        pipeline: engine.clone(),
        ops: ops.clone(),
        qsh: qsh.clone(),
    }));

    // Acquire slot 17
    {
        let mut eng = engine.lock().unwrap();
        let (_, hid) = eng.cwb.acquire_for_submit(1_000).unwrap();
        assert_eq!(hid, 17);
    }
    let roi_buf = vec![64u8; 192 * 128 * 3];
    let ok_rc = unsafe {
        cit_rs_on_cwb_done_ex(
            17,
            roi_buf.as_ptr(),
            820,
            0,
            150,
            128,
            192,
            2_000,
            std::ptr::null_mut(),
        )
    };
    assert_eq!(ok_rc, 0);

    // Invalid stride < width must return < 0 (triggers C++ ROI -> FullPanel fallback).
    let bad_rc = unsafe {
        cit_rs_on_cwb_done_ex(
            18,
            roi_buf.as_ptr(),
            820,
            0,
            150,
            128,
            128,
            3_000,
            std::ptr::null_mut(),
        )
    };
    assert!(bad_rc < 0);
    clear_runtime();
}
