// SPDX-License-Identifier: Apache-2.0
//! Clean-room `vendor.xiaomi.sensor.citsensorservice.aidl` entrypoint.
//! Deliberately does NOT install SIGSEGV/SIGFPE `_exit(0)` masks (F6 security fix)
//! so crashes produce standard Android tombstones.

use cit_core::config::{als_config_filename, parse_light_sensor_cali, parse_light_sensor_config, PanelId};
use cit_core::model_loader::{load_active_white_model_file, load_rgb_geom_file, ActiveWhiteModel};
use cit_core::rgb_parse::RgbParser;
use cit_daemon::aidl_service::{CitServiceCore, RuntimeConfigSnapshot};
use cit_daemon::ffi::{self, DaemonRuntime};
use cit_daemon::ops::AndroidCitOps;
use cit_daemon::workers::{
    spawn_cwb_dump_worker, spawn_display_info_worker, NoopQshDispatcher, PipelineEngine,
    QshDispatcher, QshWorkerHandle,
};
use cit_daemon::{cit_error, cit_info, cit_warn};
use cit_qsh::proto::Suid;
use cit_qsh::qrtr::QrtrSocket;
use cit_qsh::transport::QshClient;
use std::fs;
use std::path::Path;
use std::sync::atomic::AtomicBool;
use std::sync::{mpsc, Arc, Mutex};

const ODM_SENSOR_CONFIG_DIR: &str = "/odm/etc/sensors/config";
const PERSIST_CALI_PATH: &str = "/mnt/vendor/persist/sensors/lightSensorCali.json";
const WHITE_MODEL_FILE: &str = "citsensor_white_model.bin";
const RGB_GEOM_FILE: &str = "citsensor_rgb_geom.bin";

fn load_runtime_assets(
    cfg_dir: &Path,
    cali_path: &Path,
    panel: PanelId,
) -> Result<
    (
        RuntimeConfigSnapshot,
        ActiveWhiteModel,
        RgbParser,
    ),
    String,
> {
    let cfg_path = cfg_dir.join(als_config_filename(panel));
    let cfg_str = fs::read_to_string(&cfg_path)
        .map_err(|e| format!("failed reading {}: {e}", cfg_path.display()))?;
    let config = parse_light_sensor_config(&cfg_str).map_err(|e| e.to_string())?;

    let cali = match fs::read_to_string(cali_path) {
        Ok(s) => match parse_light_sensor_cali(&s) {
            Ok(c) => {
                cit_info!(
                    "Loaded calibration {}: rows_a={} scale0={:.6}",
                    cali_path.display(),
                    c.cali_rows_a.len(),
                    c.channel_scale.first().copied().unwrap_or(0.0)
                );
                Some(c)
            }
            Err(e) => {
                cit_warn!("Invalid {}: {e}", cali_path.display());
                None
            }
        },
        Err(e) => {
            cit_warn!("Cannot read {}: {e}", cali_path.display());
            None
        }
    };

    let model = load_active_white_model_file(&cfg_dir.join(WHITE_MODEL_FILE), panel)
        .map_err(|e| format!("white model load failed: {e}"))?;
    let geom = load_rgb_geom_file(&cfg_dir.join(RGB_GEOM_FILE))
        .map_err(|e| format!("rgb geom load failed: {e}"))?;
    let rings = match panel {
        PanelId::PanelB => &geom.panel_b,
        PanelId::PanelA => &geom.panel_a,
    };
    let rgb_parser = RgbParser::new(&config.cwb_info, rings, 2047)
        .map_err(|e| format!("rgb parser init failed: {e}"))?;

    cit_info!(
        "Loaded config {} (ori_rows={}, center={:?}, roi={:?}, pow_para={:?}) + active-panel transposed model/geom CRC OK",
        cfg_path.display(),
        config.ori_rows_b.len(),
        config.cwb_info.center,
        rgb_parser.roi_rect(),
        config.cwb_info.pow_para
    );

    Ok((RuntimeConfigSnapshot { config, cali }, model, rgb_parser))
}

fn open_qsh_dispatcher() -> Arc<dyn QshDispatcher> {
    match QrtrSocket::open() {
        Ok(sock) => {
            cit_info!("AF_QIPCRTR socket opened OK; spawning native QSH worker (svc 0x190)");
            let client = QshClient::new(sock, Suid::PERIDOT_DEFAULT);
            Arc::new(QshWorkerHandle::spawn(client))
        }
        Err(e) => {
            cit_warn!("AF_QIPCRTR open failed ({e}); QSH OEM TX degraded to no-op");
            Arc::new(NoopQshDispatcher)
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--version") {
        println!("vendor.xiaomi.sensor.citsensorservice.aidl clean-room 1.0.0");
        return;
    }

    let ops = Arc::new(AndroidCitOps::default());
    let panel = ops.panel_id;
    cit_info!("CitSensorService clean-room 1.0.0 starting (panel={panel:?})");
    let cfg_dir = Path::new(ODM_SENSOR_CONFIG_DIR);
    let cali_path = Path::new(PERSIST_CALI_PATH);

    let (snapshot, model, rgb_parser) = match load_runtime_assets(cfg_dir, cali_path, panel) {
        Ok(v) => v,
        Err(e) => {
            cit_error!("Fatal initialization error: {e}");
            std::process::exit(1);
        }
    };

    let (roi_x0, roi_y0, roi_w, roi_h) = rgb_parser.roi_rect();
    ffi::bridge_set_roi(roi_x0 as u32, roi_y0 as u32, roi_w as u32, roi_h as u32);

    if let Err(rc) = ffi::bridge_register_callbacks() {
        cit_warn!("bridge_register_callbacks returned {rc}");
    }
    if let Err(rc) = ffi::bridge_init() {
        cit_warn!("display/gralloc bridge init returned {rc}");
    }

    let cwb_handles = ffi::bridge_get_cwb_handles();
    cit_info!("CWB 2-slot handles registered: {cwb_handles:?}");
    let (cwb_tx, cwb_rx) = mpsc::sync_channel(16);
    let service = Arc::new(CitServiceCore::new(ops.clone(), snapshot, cwb_tx));

    let engine = Arc::new(Mutex::new(PipelineEngine::new_with_parser(
        panel,
        Arc::new(model),
        Arc::new(Mutex::new(rgb_parser)),
        &cwb_handles,
    )));

    let qsh = open_qsh_dispatcher();
    let runtime = Arc::new(DaemonRuntime {
        service: service.clone(),
        pipeline: engine.clone(),
        ops: ops.clone(),
        qsh: qsh.clone(),
    });
    ffi::install_runtime(runtime);

    let stop_flag = Arc::new(AtomicBool::new(false));
    let _cwb_worker = spawn_cwb_dump_worker(cwb_rx, engine.clone(), ops.clone());
    let mut display_worker = spawn_display_info_worker(
        engine.clone(),
        ops.clone(),
        qsh.clone(),
        stop_flag.clone(),
    );

    if let Err(rc) = ffi::hidl_sensors_start() {
        cit_warn!("HIDL sensor bridge start returned {rc}");
    } else {
        cit_info!("HIDL sensor bridge start requested OK");
    }

    #[cfg(android_soong)]
    {
        cit_info!(
            "Startup complete (calibrated={}); registering ICitSensorService/default",
            service.get_calibrated()
        );
        if let Err(rc) = ffi::aidl_ndk_run() {
            cit_error!("Fatal: ICitSensorService/default registration failed ({rc})");
            display_worker.shutdown();
            ffi::hidl_sensors_stop();
            ffi::bridge_shutdown();
            ffi::clear_runtime();
            std::process::exit(1);
        }
    }

    #[cfg(not(android_soong))]
    {
        cit_info!(
            "Host build ready; calibrated={}, cwb_handles={:?}",
            service.get_calibrated(),
            cwb_handles
        );
    }

    display_worker.shutdown();
    ffi::hidl_sensors_stop();
    ffi::bridge_shutdown();
    ffi::clear_runtime();
}
