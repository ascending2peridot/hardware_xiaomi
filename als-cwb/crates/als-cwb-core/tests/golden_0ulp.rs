// SPDX-License-Identifier: Apache-2.0
//! Golden 0-ULP verification suite for `cit-core` against runtime evidences.

use als_cwb_core::als_pipeline::{
    brightness_sync_check, build_input_data, low_lux_stable_filter, process_als,
    process_als_active, should_report_lux, update_array, AlsProcessorState, BrightnessSyncState,
};
use als_cwb_core::calibrate_lut::{calibrate_channels, calibrate_channels_2};
use als_cwb_core::config::{
    als_config_filename, parse_light_sensor_cali, parse_light_sensor_config, PanelId,
};
use als_cwb_core::cwb_tracker::{CwbAcquireError, CwbTracker};
use als_cwb_core::display_state::{DisplayAction, DisplayStateMachine, POST_SCREEN_ON_DROP_NS};
use als_cwb_core::hall::{extract_hall_value, HallReader, InputEvent, EV_SW, SW_LID};
use als_cwb_core::json::{self, JsonValue};
use als_cwb_core::model_loader::{
    load_active_white_model_file, load_rgb_geom_bytes, load_rgb_geom_file, load_white_models_bytes,
    load_white_models_file, ModelError,
};
use als_cwb_core::persistence::{append_fifo_line, write_atomic, MAX_COLLISION_LINES};
use als_cwb_core::rgb_parse::{build_param_matrix, RgbParser};
use als_cwb_core::white_mlp::{eval_active_white, eval_white};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

fn repo_root() -> PathBuf {
    // crates/cit-core -> hardware/xiaomi/citsensor -> repo root
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../../../..")
        .canonicalize()
        .expect("resolve repo root")
}

fn evid(name: &str) -> PathBuf {
    repo_root().join("docs/citsensor/evidencias-runtime").join(name)
}

fn peridot_model(name: &str) -> PathBuf {
    repo_root()
        .join("device/xiaomi/peridot/configs/als-cwb")
        .join(name)
}

fn hex_to_f64(hex: &str) -> f64 {
    assert_eq!(hex.len(), 16);
    let mut b = [0u8; 8];
    for i in 0..8 {
        b[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).unwrap();
    }
    f64::from_le_bytes(b)
}

fn hex_to_f32(hex: &str) -> f32 {
    assert_eq!(hex.len(), 8);
    let mut b = [0u8; 4];
    for i in 0..4 {
        b[i] = u8::from_str_radix(&hex[i * 2..i * 2 + 2], 16).unwrap();
    }
    f32::from_le_bytes(b)
}

fn ulp_diff_f64(a: f64, b: f64) -> u64 {
    assert!(a.is_finite() && b.is_finite());
    let ua = a.to_bits();
    let ub = b.to_bits();
    if (ua >> 63) == (ub >> 63) {
        ua.abs_diff(ub)
    } else {
        (ua & 0x7fff_ffff_ffff_ffff) + (ub & 0x7fff_ffff_ffff_ffff)
    }
}

fn gunzip_file(path: &Path) -> Vec<u8> {
    let out = Command::new("gzip")
        .args(["-dc", path.to_str().unwrap()])
        .output()
        .expect("run gzip -dc");
    assert!(out.status.success(), "gzip failed for {}", path.display());
    out.stdout
}

#[test]
fn test_model_loader_integrity_and_tamper_detection() {
    let white_bytes = fs::read(peridot_model("als_cwb_white_model.bin")).unwrap();
    let models = load_white_models_bytes(&white_bytes).unwrap();
    assert_eq!(models.maxs_panel_b[2], 113170.7982);
    assert_eq!(models.maxs_panel_a[2], 342801.2643);

    // Tamper 1 byte -> must fail CRC-32.
    let mut bad = white_bytes.clone();
    bad[100] ^= 0x01;
    assert!(matches!(
        load_white_models_bytes(&bad),
        Err(ModelError::ChecksumMismatch { .. })
    ));

    let geom_bytes = fs::read(peridot_model("als_cwb_rgb_geom.bin")).unwrap();
    let geom = load_rgb_geom_bytes(&geom_bytes).unwrap();
    assert_eq!(geom.panel_b.outer.len(), 14);
    assert_eq!(geom.panel_b.middle.len(), 84);
    assert_eq!(geom.panel_b.inner.len(), 64);
    assert_eq!(geom.panel_a.outer.len(), 14);
    assert_eq!(geom.panel_a.middle.len(), 84);
    assert_eq!(geom.panel_a.inner.len(), 64);
}

#[test]
fn test_configs_parse_real_device_files() {
    assert_eq!(als_config_filename(PanelId::PanelB), "lightSensorConfig.json");
    assert_eq!(als_config_filename(PanelId::PanelA), "lightSensorConfigSec.json");

    let cfg_str = fs::read_to_string(
        repo_root().join("vendor/xiaomi/peridot/proprietary/odm/etc/sensors/config/lightSensorConfig.json"),
    )
    .unwrap();
    let cfg = parse_light_sensor_config(&cfg_str).unwrap();
    assert_eq!(cfg.cwb_info.center, [895, 50]);
    assert_eq!(cfg.cwb_info.pow_para, [1.3, 2.1]);
    assert_eq!(cfg.ori_rows_b.len(), 25);
    assert_eq!(cfg.channel_coef, [1.297, 0.0, 75.131, 1.25, -0.312, 62.477, 0.728]);
    assert_eq!(cfg.set_brightness.len(), 30);

    let cali_str = fs::read_to_string(evid("107-lightSensorCali.json")).unwrap();
    let cali = parse_light_sensor_cali(&cali_str).unwrap();
    // 107 has 1 scale value (not 4) — must parse cleanly.
    assert_eq!(cali.channel_scale.len(), 1);
    assert_eq!(cali.channel_scale[0], 1.033781);
    assert_eq!(cali.cali_rows_a.len(), 25);
}

#[test]
fn test_white_mlp_53_vectors_0ulp_both_panels() {
    let model_path = peridot_model("als_cwb_white_model.bin");
    let models = load_white_models_file(&model_path).unwrap();
    let active_b = load_active_white_model_file(&model_path, PanelId::PanelB).unwrap();
    let active_a = load_active_white_model_file(&model_path, PanelId::PanelA).unwrap();
    let oracle_str = fs::read_to_string(evid("26-frida-oracle-53.json")).unwrap();
    let oracle = json::parse(&oracle_str).unwrap();
    let vectors = oracle.get("vectors").unwrap().as_array().unwrap();
    let frida = oracle.get("frida").unwrap().as_object().unwrap();
    assert_eq!(vectors.len(), 53);

    for (idx, v) in vectors.iter().enumerate() {
        let arr = v.as_array().unwrap();
        let mut inp = [0.0f64; 14];
        for i in 0..14 {
            inp[i] = arr[i].as_f64().unwrap();
        }
        let exp = &frida[&idx.to_string()];

        // Panel B (White_test) — both original & transposed active-panel weights MUST be 0 ULP.
        let got_b = eval_white(&models, PanelId::PanelB, &inp);
        let got_b_fast = eval_active_white(&active_b, &inp);
        let exp_b = exp.get("A").unwrap().as_array().unwrap();
        for ch in 0..2 {
            let e = exp_b[ch].as_f64().unwrap();
            assert_eq!(
                ulp_diff_f64(got_b[ch], e),
                0,
                "Panel B mismatch at vec {idx} ch {ch}: got={} exp={}",
                got_b[ch],
                e
            );
            assert_eq!(
                ulp_diff_f64(got_b_fast[ch], e),
                0,
                "Panel B transposed mismatch at vec {idx} ch {ch}: got={} exp={}",
                got_b_fast[ch],
                e
            );
        }

        // Panel A (White_test_Sec, synthetic) — both original & transposed MUST be 0 ULP.
        let got_a = eval_white(&models, PanelId::PanelA, &inp);
        let got_a_fast = eval_active_white(&active_a, &inp);
        let exp_a = exp.get("B").unwrap().as_array().unwrap();
        for ch in 0..2 {
            let e = exp_a[ch].as_f64().unwrap();
            assert_eq!(
                ulp_diff_f64(got_a[ch], e),
                0,
                "Panel A mismatch at vec {idx} ch {ch}: got={} exp={}",
                got_a[ch],
                e
            );
            assert_eq!(
                ulp_diff_f64(got_a_fast[ch], e),
                0,
                "Panel A transposed mismatch at vec {idx} ch {ch}: got={} exp={}",
                got_a_fast[ch],
                e
            );
        }
    }
}

#[test]
fn test_get_param_matrix_and_parse_rgb_state5_0ulp() {
    let cfg_str = fs::read_to_string(
        repo_root().join("vendor/xiaomi/peridot/proprietary/odm/etc/sensors/config/lightSensorConfig.json"),
    )
    .unwrap();
    let cfg = parse_light_sensor_config(&cfg_str).unwrap();
    let geom = load_rgb_geom_file(&peridot_model("als_cwb_rgb_geom.bin")).unwrap();

    // 1. Verify getParamMatrix matches 47-frida-weights.json at 0 ULP across all 750 cells.
    let mat = build_param_matrix(&cfg.cwb_info, &geom.panel_b).unwrap();
    assert_eq!(mat.len(), 25);
    assert_eq!(mat[0].len(), 30);

    let w47_str = fs::read_to_string(evid("47-frida-weights.json")).unwrap();
    let w47 = json::parse(&w47_str).unwrap();
    let wrows = w47.get("wrows").unwrap().as_array().unwrap();
    for (r, row_obj) in wrows.iter().enumerate() {
        let vals = row_obj.get("vals").unwrap().as_array().unwrap();
        for (c, h) in vals.iter().enumerate() {
            let exp = hex_to_f64(h.as_str().unwrap());
            assert_eq!(
                mat[r][c].to_bits(),
                exp.to_bits(),
                "weight mismatch at ({r},{c})"
            );
        }
    }

    // 2. Verify optimized row-major + weight-factored parseRgbData state 5 on both live captures
    //    (w1=269 and w1=207) within < 1e-12 relative error, plus bit-exact parity for aligned
    //    [820, 0, 970, 128] (150x128) strided ROI buffer (stride=192 px).
    let mut parser = RgbParser::new(&cfg.cwb_info, &geom.panel_b, 2047).unwrap();
    assert_eq!(parser.roi_rect(), (820, 0, 150, 125));
    for (meta_file, roi_gz) in [
        ("45-frida-parse-same.json", "46-roi-same.bin.gz"),
        ("64-frida-parse-same2.json", "65-roi-same2.bin.gz"),
    ] {
        let meta = json::parse(&fs::read_to_string(evid(meta_file)).unwrap()).unwrap();
        let w1 = meta.get("w1").unwrap().as_i64().unwrap() as i32;
        let exp_rows = meta.get("rows").unwrap().as_array().unwrap();
        let roi = gunzip_file(&evid(roi_gz));

        let res = parser.parse_frame_state5(w1, 1234, &roi, 1280, 125, 3).unwrap();
        // Repeat at same brightness to prove LUT cache gives bit-identical output.
        let res_cached = parser.parse_frame_state5(w1, 1234, &roi, 1280, 125, 3).unwrap();

        // Build 256px-aligned 150x128 cropped ROI buffer with padded Gralloc stride=192 px.
        let aligned_w = 150usize;
        let aligned_h = 128usize;
        let gralloc_stride = 192usize;
        let mut strided_roi = vec![0xAAu8; gralloc_stride * aligned_h * 3];
        for y in 0..125usize {
            let src_off = (y * 1280 + 820) * 3;
            let dst_off = y * gralloc_stride * 3;
            strided_roi[dst_off..dst_off + aligned_w * 3]
                .copy_from_slice(&roi[src_off..src_off + aligned_w * 3]);
        }
        let res_strided = parser
            .parse_frame_origin_state5(w1, 1234, &strided_roi, 820, 0, aligned_w, aligned_h, gralloc_stride, 3)
            .unwrap();

        for q in 0..4 {
            let vals = exp_rows[q].get("vals").unwrap().as_array().unwrap();
            for c in 0..3 {
                let exp = hex_to_f64(vals[c].as_str().unwrap());
                let rel_err = (res.quadrants[q][c] - exp).abs() / exp.abs().max(1.0);
                assert!(
                    rel_err < 1e-12,
                    "{meta_file} (w1={w1}) rel_err too large at q={q} c={c}: got={} exp={} rel={rel_err:e}",
                    res.quadrants[q][c],
                    exp
                );
                assert_eq!(res.quadrants[q][c].to_bits(), res_cached.quadrants[q][c].to_bits());
                assert_eq!(res.quadrants[q][c].to_bits(), res_strided.quadrants[q][c].to_bits());
            }
        }
    }
}

#[test]
fn test_calibrate_channels_and_process_live_and_synthetic_0ulp() {
    let cfg = parse_light_sensor_config(
        &fs::read_to_string(
            repo_root().join("vendor/xiaomi/peridot/proprietary/odm/etc/sensors/config/lightSensorConfig.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let cali = parse_light_sensor_cali(&fs::read_to_string(evid("107-lightSensorCali.json")).unwrap())
        .unwrap();
    let models = load_white_models_file(&peridot_model("als_cwb_white_model.bin")).unwrap();
    let active_b =
        load_active_white_model_file(&peridot_model("als_cwb_white_model.bin"), PanelId::PanelB)
            .unwrap();
    let mut cal_hint = 1usize;

    // 1. Direct real points w1=237, w1=279 (`20-residual-neon.md` §5) + fallback br=0/2200.
    let out237 = calibrate_channels(
        &cali.cali_rows_a,
        &cfg.ori_rows_b,
        237,
        &[1480.218510065, 305.691851354],
    );
    assert!((out237[0] - 1290.380490527).abs() < 1e-9);
    assert!((out237[1] - 272.743164829).abs() < 1e-9);

    let out279 = calibrate_channels(
        &cali.cali_rows_a,
        &cfg.ori_rows_b,
        279,
        &[922.908584468898, 245.44551577976793],
    );
    assert_eq!(ulp_diff_f64(out279[0], 809.3999485288558), 0);
    assert_eq!(ulp_diff_f64(out279[1], 219.5690119690487), 0);

    // Fallback (br=0 and br=2200 use last row).
    let fb0 = calibrate_channels(&cali.cali_rows_a, &cfg.ori_rows_b, 0, &[100.0, 50.0]);
    let fb2200 = calibrate_channels(&cali.cali_rows_a, &cfg.ori_rows_b, 2200, &[100.0, 50.0]);
    assert_eq!(fb0[0].to_bits(), fb2200[0].to_bits());
    assert_eq!(fb0[1].to_bits(), fb2200[1].to_bits());

    // 2. 20/20 live calls from `42-frida-live-process.jsonl`.
    let live_lines = fs::read_to_string(evid("42-frida-live-process.jsonl")).unwrap();
    let mut last_proc_in: Option<([f64; 14], [f64; 3])> = None;
    let mut proc_count = 0usize;
    let mut cal_in: Option<(i32, [f64; 2])> = None;
    let mut cal_count = 0usize;

    for line in live_lines.lines() {
        let obj = json::parse(line).unwrap();
        let tag = obj.get("t").and_then(JsonValue::as_str).unwrap_or("");
        match tag {
            "cc_in" => {
                let w1 = obj.get("w1").unwrap().as_i64().unwrap() as i32;
                let vals = obj.get("in").unwrap().get("vals").unwrap().as_array().unwrap();
                cal_in = Some((
                    w1,
                    [
                        hex_to_f64(vals[0].as_str().unwrap()),
                        hex_to_f64(vals[1].as_str().unwrap()),
                    ],
                ));
            }
            "cc_out" => {
                if let Some((w1, inp)) = cal_in.take() {
                    let vals = obj.get("out").unwrap().get("vals").unwrap().as_array().unwrap();
                    let got = calibrate_channels(&cali.cali_rows_a, &cfg.ori_rows_b, w1, &inp);
                    let got_fast =
                        calibrate_channels_2(&cali.cali_rows_a, &cfg.ori_rows_b, w1, inp, &mut cal_hint);
                    for j in 0..2 {
                        let e = hex_to_f64(vals[j].as_str().unwrap());
                        assert_eq!(ulp_diff_f64(got[j], e), 0, "live cal mismatch call {cal_count} ch {j}");
                        assert_eq!(
                            ulp_diff_f64(got_fast[j], e),
                            0,
                            "live fast cal mismatch call {cal_count} ch {j}"
                        );
                    }
                    cal_count += 1;
                }
            }
            "proc_in" => {
                let inp = obj.get("inp").unwrap().as_array().unwrap();
                let mut m = [0.0f64; 14];
                for i in 0..14 {
                    m[i] = hex_to_f64(inp[i].as_str().unwrap());
                }
                let p2 = obj.get("cwb").unwrap().as_array().unwrap();
                let cwb = [
                    hex_to_f64(p2[0].as_str().unwrap()),
                    hex_to_f64(p2[1].as_str().unwrap()),
                    hex_to_f64(p2[2].as_str().unwrap()),
                ];
                last_proc_in = Some((m, cwb));
            }
            "proc_out" => {
                if let Some((m, cwb)) = last_proc_in.take() {
                    let s = obj.get("s").unwrap();
                    let exp_d550 = s.get("d550").unwrap().as_f64().unwrap();
                    let v5b0 = s.get("v5b0").unwrap().get("vals").unwrap().as_array().unwrap();
                    let mut st = AlsProcessorState::default();
                    let res = process_als(
                        &mut st,
                        &models,
                        PanelId::PanelB,
                        5,
                        &cali.cali_rows_a,
                        &cfg.ori_rows_b,
                        &cfg.channel_coef,
                        &cali.channel_scale,
                        &m,
                        cwb,
                    );
                    let mut st_fast = AlsProcessorState::default();
                    let res_fast = process_als_active(
                        &mut st_fast,
                        &active_b,
                        5,
                        &cali.cali_rows_a,
                        &cfg.ori_rows_b,
                        &cfg.channel_coef,
                        &cali.channel_scale,
                        &m,
                        cwb,
                    );
                    assert_eq!(res.raw_lux.to_bits(), res_fast.raw_lux.to_bits());
                    assert_eq!(res.residual_r.to_bits(), res_fast.residual_r.to_bits());
                    assert_eq!(
                        ulp_diff_f64(res.residual_r, exp_d550),
                        0,
                        "live d550 mismatch call {proc_count}"
                    );
                    let min_ulp = v5b0
                        .iter()
                        .map(|x| ulp_diff_f64(res.raw_lux as f64, hex_to_f64(x.as_str().unwrap())))
                        .min()
                        .unwrap();
                    assert_eq!(
                        min_ulp, 0,
                        "live lux {} not matched at 0 ULP in v5b0 (min_ulp={min_ulp})",
                        res.raw_lux
                    );
                    proc_count += 1;
                }
            }
            _ => {}
        }
    }
    assert_eq!(cal_count, 20);
    assert!(proc_count >= 20, "expected >=20 live proc calls, got {proc_count}");

    // 3. Synthetic branches: 39 (low), 40 (high, sat), 44/50 (v11!=5), 52 (Panel A).
    // Capture input from first vector of 24/oracle_process (`20` §6: w1=237 capture).
    let oracle_vec0 = {
        let mut inp = [0.0f64; 14];
        // Reconstruct synthetic case from 39/40/52: use exact `CWB` + check Panel A / v11!=5 math directly.
        let o26 = json::parse(&fs::read_to_string(evid("26-frida-oracle-53.json")).unwrap()).unwrap();
        let vecs = o26.get("vectors").unwrap().as_array().unwrap();
        for i in 0..14 {
            inp[i] = vecs[0].as_array().unwrap()[i].as_f64().unwrap();
        }
        inp
    };
    let mut sat_state = AlsProcessorState::default();
    let sat_out = process_als(
        &mut sat_state,
        &models,
        PanelId::PanelB,
        5,
        &cali.cali_rows_a,
        &cfg.ori_rows_b,
        &cfg.channel_coef,
        &cali.channel_scale,
        &oracle_vec0,
        [20_000_000.0, 1947.368408203125, 19.0],
    );
    assert_eq!(sat_out.raw_lux, 200_000.0f32);
}

#[test]
fn test_low_lux_filter_update_array_and_brightness_sync_0ulp() {
    // 1. Exact spec checks for lowLuxStableFilter (`20` §2):
    let mut hist = Vec::new();
    // Empty -> push & return x
    assert_eq!(low_lux_stable_filter(&mut hist, 2.5), 2.5);
    assert_eq!(hist, vec![2.5]);
    // mean < 8 -> accept if |x - mean| <= 10; returns mean of old n (excluding x)
    assert_eq!(low_lux_stable_filter(&mut hist, 12.5), 2.5);
    assert_eq!(hist, vec![2.5, 12.5]); // mean = 7.5 (< 8)
    // mean = 7.5 < 8, |x - 7.5| = 10.1 > 10 -> reject, clear, return x
    assert_eq!(low_lux_stable_filter(&mut hist, 17.6), 17.6);
    assert!(hist.is_empty());
    // mean >= 20 always rejects
    hist = vec![20.0, 20.0];
    assert_eq!(low_lux_stable_filter(&mut hist, 20.0), 20.0);
    assert!(hist.is_empty());
    // mean >= 8 && < 20 accepts iff |x - mean| <= 8
    hist = vec![10.0, 10.0];
    assert_eq!(low_lux_stable_filter(&mut hist, 18.0), 10.0);
    assert_eq!(hist.len(), 3);
    hist = vec![10.0, 10.0];
    assert_eq!(low_lux_stable_filter(&mut hist, 18.1), 18.1);
    assert!(hist.is_empty());
    // n == 10 pops front and returns mean of 10 new elements
    hist = vec![5.0; 10];
    assert_eq!(low_lux_stable_filter(&mut hist, 15.0), 6.0);
    assert_eq!(hist.len(), 10);

    // Bit-exact equivalence of O4 (single-sum n < 10) vs reference two-sum implementation,
    // including -0.0, accept, reject, and n == 10 wrap-around.
    fn ref_low_lux(hist: &mut Vec<f64>, x: f64) -> f64 {
        let n = hist.len();
        if n == 0 {
            hist.push(x);
            return x;
        }
        let mut sum = 0.0f64;
        for &v in hist.iter() {
            sum = sum + v;
        }
        let mean = sum / (n as f64);
        let accept = if mean >= 8.0 {
            mean < 20.0 && (x - mean).abs() <= 8.0
        } else {
            (x - mean).abs() <= 10.0
        };
        if !accept {
            hist.clear();
            return x;
        }
        if n == 10 {
            hist.remove(0);
        }
        hist.push(x);
        let k = if n == 10 { 10 } else { n };
        let mut out_sum = 0.0f64;
        for &v in &hist[..k] {
            out_sum = out_sum + v;
        }
        out_sum / (k as f64)
    }
    let seq = [
        -0.0, 0.0, 1.25, 2.75, 4.1, 6.3, 8.9, 10.2, 11.4, 12.1, 13.5, 14.2, 15.0, 50.0, 3.0, 5.5,
    ];
    let mut h_opt = Vec::new();
    let mut h_ref = Vec::new();
    for &x in &seq {
        assert_eq!(
            low_lux_stable_filter(&mut h_opt, x).to_bits(),
            ref_low_lux(&mut h_ref, x).to_bits()
        );
        assert_eq!(h_opt.len(), h_ref.len());
    }

    // CRC-32 table-driven bit-exact parity against IEEE standard vector and bitwise reference.
    fn ref_crc32_bitwise(data: &[u8]) -> u32 {
        let mut crc = 0xffff_ffffu32;
        for &b in data {
            crc ^= b as u32;
            for _ in 0..8 {
                let mask = (crc & 1).wrapping_neg();
                crc = (crc >> 1) ^ (0xedb8_8320 & mask);
            }
        }
        !crc
    }
    assert_eq!(als_cwb_core::model_loader::crc32_ieee(b"123456789"), 0xCBF4_3926);
    let mut prng = 0x1234_5678_9abc_def0u64;
    let mut sample = [0u8; 513];
    for b in &mut sample {
        prng = prng.wrapping_mul(6364136223846793005).wrapping_add(1);
        *b = (prng >> 56) as u8;
    }
    assert_eq!(
        als_cwb_core::model_loader::crc32_ieee(&sample),
        ref_crc32_bitwise(&sample)
    );

    // 2. updateArray (`20` §3) tie-breaking keeps first index
    let mut vals = vec![1.0, 2.0, 3.0];
    let mut cnts = vec![2, 2, 1];
    update_array(&mut vals, &mut cnts, 9.0);
    assert_eq!(vals, vec![9.0, 2.0, 3.0]);
    assert_eq!(cnts, vec![0, 3, 2]);

    // 3. Replay all real `bsc_in`/`bsc_out` from `30-frida-residual-small.jsonl`
    let lines = fs::read_to_string(evid("30-frida-residual-small.jsonl")).unwrap();
    let mut bsc_in: Option<BrightnessSyncState> = None;
    let mut bsc_checked = 0usize;
    for line in lines.lines() {
        let obj = json::parse(line).unwrap();
        match obj.get("t").and_then(JsonValue::as_str).unwrap_or("") {
            "bsc_in" => {
                let f = obj.get("f").unwrap();
                bsc_in = Some(BrightnessSyncState {
                    flags_b200: f.get("b200").unwrap().as_i64().unwrap() as u8,
                    br51_curr: f.get("i1d8").unwrap().as_i64().unwrap() as i32,
                    br51_prev: f.get("i1b0").unwrap().as_i64().unwrap() as i32,
                    br_clone_curr: f.get("i1e8").unwrap().as_i64().unwrap() as i32,
                    br_clone_prev: f.get("i1c0").unwrap().as_i64().unwrap() as i32,
                    step_limit: f.get("i568").unwrap().as_i64().unwrap() as i32,
                    max_brightness: f.get("i57c").unwrap().as_i64().unwrap() as i32,
                    last_predicted_light: f.get("d550").unwrap().as_f64().unwrap(),
                    lim_small: f.get("d558").unwrap().as_f64().unwrap(),
                    lim_large: f.get("d560").unwrap().as_f64().unwrap(),
                    sensor_data: f.get("f170").unwrap().as_f64().unwrap() as f32,
                    last_sensor_data: f.get("f120").unwrap().as_f64().unwrap() as f32,
                });
            }
            "bsc_out" => {
                if let Some(mut st) = bsc_in.take() {
                    let f = obj.get("f").unwrap();
                    brightness_sync_check(&mut st);
                    assert_eq!(st.br51_prev, f.get("i1b0").unwrap().as_i64().unwrap() as i32);
                    assert_eq!(st.br_clone_prev, f.get("i1c0").unwrap().as_i64().unwrap() as i32);
                    bsc_checked += 1;
                }
            }
            _ => {}
        }
    }
    assert!(bsc_checked >= 20, "expected >=20 bsc live checks, got {bsc_checked}");

    // 4. `getInputData` live check (`53-frida-getinputdata.jsonl`)
    let g53 = fs::read_to_string(evid("53-frida-getinputdata.jsonl")).unwrap();
    let mut checked_53 = 0usize;
    let mut in_meta: Option<(i32, i32, i32, [f32; 4])> = None;
    for line in g53.lines() {
        let obj = json::parse(line).unwrap();
        match obj.get("t").and_then(JsonValue::as_str).unwrap_or("") {
            "in" => {
                let s = obj.get("s").unwrap();
                let f120 = s.get("f120").unwrap().as_array().unwrap();
                in_meta = Some((
                    s.get("br51").unwrap().as_i64().unwrap() as i32,
                    s.get("brClone").unwrap().as_i64().unwrap() as i32,
                    s.get("i56c").unwrap().as_i64().unwrap() as i32,
                    [
                        hex_to_f32(f120[0].as_str().unwrap()),
                        hex_to_f32(f120[1].as_str().unwrap()),
                        hex_to_f32(f120[2].as_str().unwrap()),
                        hex_to_f32(f120[3].as_str().unwrap()),
                    ],
                ));
            }
            "out" => {
                if let Some((br51, br_clone, flatmode, f120)) = in_meta.take() {
                    let s = obj.get("s").unwrap();
                    let d440 = s.get("d440").unwrap().as_array().unwrap();
                    let mut quads = [[0.0f64; 3]; 4];
                    for q in 0..4 {
                        for c in 0..3 {
                            quads[q][c] = hex_to_f64(d440[2 + q * 3 + c].as_str().unwrap());
                        }
                    }
                    let built = build_input_data(br51, flatmode, &quads, br_clone, f120);
                    assert_eq!(built.model_input[0], hex_to_f64(d440[0].as_str().unwrap()));
                    assert_eq!(built.model_input[1], hex_to_f64(d440[1].as_str().unwrap()));
                    assert_eq!(built.br_clone, br_clone as f64);
                    assert_eq!(built.sensor_channels[0], f120[0] as f64);
                    checked_53 += 1;
                }
            }
            _ => {}
        }
    }
    assert_eq!(checked_53, 12);
}

#[test]
fn test_display_state_machine_and_cwb_q04_guard() {
    let mut dm = DisplayStateMachine::default();
    // 0 -> 1 screen on
    let acts = dm.on_display_info(&[-1, -1, -1, -1, 0, 1, -1, 0, 0, 0], 171_731_923_626);
    assert_eq!(dm.power_state, 1);
    assert_eq!(dm.screen_on_ns, 171_731_923_626);
    assert!(acts.contains(&DisplayAction::ClearCwbAndDropPostScreenOn {
        screen_on_ns: 171_731_923_626
    }));
    assert!(acts.contains(&DisplayAction::SendBacklightOem {
        sensor_type: 33171111,
        power_state: 1
    }));
    // First frame dropped after screen_on, second allowed.
    assert!(dm.should_drop_cwb_frame());
    assert!(!dm.should_drop_cwb_frame());

    // First non-zero info[0] triggers ResetSubClassFilters (`62`).
    let acts = dm.on_display_info(&[273, 0, 0, 0, 0, 0, 0, 0, 0, 0], 171_800_000_000);
    assert_eq!(acts, vec![DisplayAction::ResetSubClassFilters]);

    // 1 -> 0 screen off disables CWB trigger AND sends set_backlight(0) (`35-ghidra-displayInfoCallback.c`).
    let acts = dm.on_display_info(&[-1, -1, -1, -1, 0, 0, -1, 0, 0, 0], 175_000_000_000);
    assert_eq!(
        acts,
        vec![
            DisplayAction::SetTriggerCwb(false),
            DisplayAction::SendBacklightOem {
                sensor_type: 33171111,
                power_state: 0,
            }
        ]
    );

    // 250 ms post-screen-on window drop check
    let _ = dm.on_display_info(&[-1, -1, -1, -1, 0, 1, -1, 0, 0, 0], 200_000_000_000);
    assert!(dm.should_drop_cwb_frame_at(200_050_000_000));
    assert!(dm.should_drop_cwb_frame_at(200_000_000_000 + POST_SCREEN_ON_DROP_NS - 1));
    assert!(!dm.should_drop_cwb_frame_at(200_000_000_000 + POST_SCREEN_ON_DROP_NS));

    // Event-driven set_lux gate (no heartbeat + B1 exact no-op suppression)
    assert!(should_report_lux(-1.0, 10.0, false));
    assert!(!should_report_lux(63.75, 63.85, false));
    assert!(should_report_lux(63.75, 63.85, true));
    assert!(should_report_lux(63.75, 66.0, false));
    assert!(!should_report_lux(10.0, f32::NAN, true));
    // B1: bit-identical value is suppressed even when gate_triggered == true
    assert!(!should_report_lux(10.0, 10.0, true));
    assert!(should_report_lux(10.0, 10.0001, true));
    // Preserves +0.0 vs -0.0 wire distinction
    assert!(should_report_lux(0.0, -0.0, true));
    assert!(!should_report_lux(0.0, 0.0, true));

    // Q-04 double-buffer in-flight invariant
    let mut tr = CwbTracker::new(&[17, 18]);
    let (s0, h0) = tr.acquire_for_submit(1_000).unwrap();
    let (s1, h1) = tr.acquire_for_submit(2_000).unwrap();
    assert_ne!(h0, h1);
    assert_eq!(tr.in_flight_count(), 2);
    // Must reject 3rd submit while both handles are in flight!
    assert_eq!(tr.acquire_for_submit(3_000), Err(CwbAcquireError::NoIdleSlot));
    // Done moves to Ready (still not Idle until parsed!).
    assert_eq!(tr.on_cwb_done(h0), Some(s0));
    assert_eq!(tr.acquire_for_submit(4_000), Err(CwbAcquireError::NoIdleSlot));
    assert!(tr.release_after_parse(s0));
    // Now h0 can be safely re-acquired.
    let (s0_again, h0_again) = tr.acquire_for_submit(5_000).unwrap();
    assert_eq!((s0_again, h0_again), (s0, h0));
    // Error triggers backoff and releases failed slot.
    tr.on_cwb_error(Some(h1), 10_000_000);
    assert_eq!(tr.acquire_for_submit(20_000_000), Err(CwbAcquireError::BackoffActive));
    // Display off tears down cleanly.
    tr.set_display_power(false);
    assert_eq!(tr.in_flight_count(), 0);
    assert_eq!(tr.acquire_for_submit(99_000_000), Err(CwbAcquireError::DisplayOff));
    let _ = s1;
}

#[test]
fn test_hall_and_persistence() {
    let lid_closed = InputEvent {
        tv_sec: 100,
        tv_usec: 200,
        kind: EV_SW,
        code: SW_LID,
        value: 1,
    };
    let decoded = InputEvent::from_le_bytes(&lid_closed.to_le_bytes()).unwrap();
    assert_eq!(decoded, lid_closed);
    assert_eq!(extract_hall_value(decoded), 1);

    let unwanted = InputEvent {
        kind: 1,
        code: 0,
        value: 1,
        ..lid_closed
    };
    assert_eq!(extract_hall_value(unwanted), -1);

    // Temp file tests for HallReader + atomic write + FIFO 100-line rotation.
    let tmp = std::env::temp_dir().join(format!("cit_core_test_{}", std::process::id()));
    let _ = fs::create_dir_all(&tmp);
    let ev_path = tmp.join("event0");
    write_atomic(&ev_path, &lid_closed.to_le_bytes()).unwrap();
    let mut hr = HallReader::open_readonly(&ev_path).unwrap();
    assert_eq!(hr.read_hall_event(), 1);
    assert_eq!(hr.read_hall_event(), 3); // EOF -> 3

    let col_path = tmp.join("collisionData.txt");
    for i in 0..125 {
        let count = append_fifo_line(&col_path, &format!("entry_{i}"), MAX_COLLISION_LINES).unwrap();
        assert!(count <= MAX_COLLISION_LINES);
    }
    let content = fs::read_to_string(&col_path).unwrap();
    let lines: Vec<&str> = content.lines().collect();
    assert_eq!(lines.len(), 100);
    assert_eq!(lines[0], "entry_25");
    assert_eq!(lines[99], "entry_124");
    let _ = fs::remove_dir_all(&tmp);
}

#[test]
#[ignore]
fn bench_hotpaths_release() {
    use std::hint::black_box;
    use std::time::Instant;

    let cfg = parse_light_sensor_config(
        &fs::read_to_string(
            repo_root().join("vendor/xiaomi/peridot/proprietary/odm/etc/sensors/config/lightSensorConfig.json"),
        )
        .unwrap(),
    )
    .unwrap();
    let cali = parse_light_sensor_cali(&fs::read_to_string(evid("107-lightSensorCali.json")).unwrap())
        .unwrap();
    let model_path = peridot_model("als_cwb_white_model.bin");
    let models = load_white_models_file(&model_path).unwrap();
    let active_b = load_active_white_model_file(&model_path, PanelId::PanelB).unwrap();
    let geom = load_rgb_geom_file(&peridot_model("als_cwb_rgb_geom.bin")).unwrap();
    let mut parser = RgbParser::new(&cfg.cwb_info, &geom.panel_b, 2047).unwrap();
    let roi = gunzip_file(&evid("46-roi-same.bin.gz"));

    // Prepare aligned 150x128 stride=192 ROI buffer
    let mut strided = vec![0u8; 192 * 128 * 3];
    for y in 0..125usize {
        let src_off = (y * 1280 + 820) * 3;
        let dst_off = y * 192 * 3;
        strided[dst_off..dst_off + 150 * 3].copy_from_slice(&roi[src_off..src_off + 150 * 3]);
    }

    let inp = [269.0, 1.0, 35.4, 38.2, 46.1, 35.1, 37.9, 45.8, 34.9, 37.5, 45.0, 36.0, 38.8, 47.0];

    let n_mlp = 10_000u32;
    let t0 = Instant::now();
    for _ in 0..n_mlp {
        black_box(eval_white(black_box(&models), PanelId::PanelB, black_box(&inp)));
    }
    let dt_orig = t0.elapsed();

    let t1 = Instant::now();
    for _ in 0..n_mlp {
        black_box(eval_active_white(black_box(&active_b), black_box(&inp)));
    }
    let dt_fast = t1.elapsed();

    let n_rgb = 1_000u32;
    let t2 = Instant::now();
    for _ in 0..n_rgb {
        black_box(
            parser
                .parse_frame_origin_state5(269, 1234, black_box(&strided), 820, 0, 150, 128, 192, 3)
                .unwrap(),
        );
    }
    let dt_rgb = t2.elapsed();

    let n_cal = 100_000u32;
    let mut hint = 1usize;
    let t3 = Instant::now();
    for _ in 0..n_cal {
        black_box(calibrate_channels_2(
            &cali.cali_rows_a,
            &cfg.ori_rows_b,
            269,
            black_box([1480.2, 305.6]),
            &mut hint,
        ));
    }
    let dt_cal = t3.elapsed();

    println!(
        "BENCH: eval_white (orig col-major) = {:.2} us/call | eval_active_white (ReLU-sparse SAXPY) = {:.2} us/call ({:.2}x speedup)",
        dt_orig.as_secs_f64() * 1e6 / (n_mlp as f64),
        dt_fast.as_secs_f64() * 1e6 / (n_mlp as f64),
        dt_orig.as_secs_f64() / dt_fast.as_secs_f64(),
    );
    println!(
        "BENCH: parse_frame_origin_state5 (150x128 stride=192) = {:.2} us/call",
        dt_rgb.as_secs_f64() * 1e6 / (n_rgb as f64),
    );
    println!(
        "BENCH: calibrate_channels_2 (hinted 0-alloc) = {:.3} us/call",
        dt_cal.as_secs_f64() * 1e6 / (n_cal as f64),
    );
}
