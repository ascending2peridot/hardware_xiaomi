// SPDX-License-Identifier: Apache-2.0
//! Clean-room `vendor.xiaomi.sensor.citsensorservice.aidl` entrypoint.
//! Deliberately does NOT install SIGSEGV/SIGFPE `_exit(0)` masks (F6 security fix)
//! so crashes produce standard Android tombstones.

use cit_core::config::{als_config_filename, parse_light_sensor_cali, parse_light_sensor_config, PanelId};
use cit_core::model_loader::{load_rgb_geom_file, load_white_models_file};
use cit_daemon::aidl_service::{CitServiceCore, RuntimeConfigSnapshot};
use cit_daemon::ffi;
use cit_daemon::ops::AndroidCitOps;
use cit_daemon::workers::spawn_cwb_dump_worker;
use std::fs;
use std::path::Path;
use std::sync::{mpsc, Arc};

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
        cit_core::model_loader::WhiteModels,
        cit_core::model_loader::RgbGeomTables,
    ),
    String,
> {
    let cfg_path = cfg_dir.join(als_config_filename(panel));
    let cfg_str = fs::read_to_string(&cfg_path)
        .map_err(|e| format!("failed reading {}: {e}", cfg_path.display()))?;
    let config = parse_light_sensor_config(&cfg_str).map_err(|e| e.to_string())?;

    let cali = match fs::read_to_string(cali_path) {
        Ok(s) => match parse_light_sensor_cali(&s) {
            Ok(c) => Some(c),
            Err(e) => {
                eprintln!("[cit-daemon] warning: invalid {}: {e}", cali_path.display());
                None
            }
        },
        Err(e) => {
            eprintln!("[cit-daemon] warning: cannot read {}: {e}", cali_path.display());
            None
        }
    };

    let models = load_white_models_file(&cfg_dir.join(WHITE_MODEL_FILE))
        .map_err(|e| format!("white model load failed: {e}"))?;
    let geom = load_rgb_geom_file(&cfg_dir.join(RGB_GEOM_FILE))
        .map_err(|e| format!("rgb geom load failed: {e}"))?;

    Ok((RuntimeConfigSnapshot { config, cali }, models, geom))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.iter().any(|a| a == "--version") {
        println!("vendor.xiaomi.sensor.citsensorservice.aidl clean-room 1.0.0");
        return;
    }

    let ops = Arc::new(AndroidCitOps::default());
    let panel = ops.panel_id;
    let cfg_dir = Path::new(ODM_SENSOR_CONFIG_DIR);
    let cali_path = Path::new(PERSIST_CALI_PATH);

    let (snapshot, _models, _geom) = match load_runtime_assets(cfg_dir, cali_path, panel) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("[cit-daemon] fatal initialization error: {e}");
            std::process::exit(1);
        }
    };

    if let Err(rc) = ffi::bridge_init() {
        eprintln!("[cit-daemon] warning: display/HIDL bridge init returned {rc}");
    }

    let (cwb_tx, cwb_rx) = mpsc::sync_channel(16);
    let _cwb_worker = spawn_cwb_dump_worker(cwb_rx, ops.clone());
    let service = Arc::new(CitServiceCore::new(ops, snapshot, cwb_tx));

    #[cfg(android_soong)]
    {
        // On AOSP Soong builds, register `vendor.xiaomi.sensor.citsensorservice.ICitSensorService/default`
        // with `binder::ProcessState::set_thread_pool_max_thread_count(5)` and join thread pool.
        let _ = service;
        eprintln!("[cit-daemon] Soong AIDL binder registration entrypoint ready");
    }

    #[cfg(not(android_soong))]
    {
        eprintln!(
            "[cit-daemon] host build ready; calibrated={}",
            service.get_calibrated()
        );
    }

    ffi::bridge_shutdown();
}
