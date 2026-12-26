// SPDX-License-Identifier: Apache-2.0
//! Byte-for-byte wire replay tests against real POCO F6 captures (`92`, `94`, `96`, `103`, `106`).

use als_cwb_qsh::mock::MockQrtr;
use als_cwb_qsh::proto::{
    decode_oem_config_event, encode_oem_config_request, encode_oem_config_request_into,
    OemConfigCmd, Suid, OEM_CMD_SET_BACKLIGHT, OEM_CMD_SET_LUX, OEM_CONFIG_EVENT_MSG_ID,
};
use als_cwb_qsh::qmi::{
    decode_sns_client_report_ind, decode_sns_client_resp, encode_sns_client_req,
    encode_sns_client_req_into, TlvIter,
};
use als_cwb_qsh::qrtr::{QrtrAddr, QrtrCtrlPkt, QRTR_TYPE_DEL_SERVER, QRTR_TYPE_NEW_LOOKUP, SNS_CLIENT_SVC_ID};
use als_cwb_qsh::transport::{QshClient, QshTransport, TransportError};
use std::time::Duration;

fn unhex(s: &str) -> Vec<u8> {
    assert_eq!(s.len() % 2, 0);
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

#[test]
fn test_wire_bytes_exact_match_92_94_96() {
    // 1. Lookup packet matches `24-qmi-native-spec.md` §1 (`0x0a`, service `0x190`).
    let lookup = QrtrCtrlPkt::new_lookup(SNS_CLIENT_SVC_ID, 0).encode();
    assert_eq!(
        lookup.as_slice(),
        unhex("0a00000090010000000000000000000000000000").as_slice()
    );
    assert_eq!(lookup[0], QRTR_TYPE_NEW_LOOKUP as u8);

    // 2. `92-frida-native-qmi.jsonl` L4: set_backlight(1), txn_id=1 -> exact 51 bytes!
    let p92 = encode_oem_config_request(Suid::PERIDOT_DEFAULT, OemConfigCmd::SetBacklight(1));
    assert_eq!(p92.len(), 39);
    let q92 = encode_sns_client_req(1, &p92).unwrap();
    assert_eq!(
        q92,
        unhex("00010020002c0001290027000a12099877172cb9df39ef11bd16dd48fc9aa65715000800001a04080110012206120408054801")
    );

    // 3. `94-frida-native-setlux.jsonl` L3: set_lux(13.839872), txn_id=1 -> exact 54 bytes!
    let p94 = encode_oem_config_request(Suid::PERIDOT_DEFAULT, OemConfigCmd::SetLux(13.839872));
    assert_eq!(p94.len(), 42);
    let q94 = encode_sns_client_req(1, &p94).unwrap();
    assert_eq!(
        q94,
        unhex("00010020002f00012c002a000a12099877172cb9df39ef11bd16dd48fc9aa65715000800001a040801100122091207080f5d1e705d41")
    );

    // 4. `96-frida-native-txn.jsonl` L4: set_backlight(1), txn_id=0x1234 -> exact 51 bytes!
    let q96 = encode_sns_client_req(0x1234, &p92).unwrap();
    assert_eq!(
        q96,
        unhex("00341220002c0001290027000a12099877172cb9df39ef11bd16dd48fc9aa65715000800001a04080110012206120408054801")
    );

    // 5. Zero-allocation stack encoders + TlvIter match byte-for-byte.
    let mut p_stack = [0u8; 64];
    let p_len = encode_oem_config_request_into(
        Suid::PERIDOT_DEFAULT,
        OemConfigCmd::SetLux(13.839872),
        &mut p_stack,
    );
    assert_eq!(&p_stack[..p_len], p94.as_slice());
    let mut q_stack = [0u8; 128];
    let q_len = encode_sns_client_req_into(1, &p_stack[..p_len], &mut q_stack).unwrap();
    assert_eq!(&q_stack[..q_len], q94.as_slice());
    let tlvs: Vec<_> = TlvIter::new(&q_stack[7..q_len]).map(Result::unwrap).collect();
    assert_eq!(tlvs.len(), 1);
    assert_eq!(tlvs[0].tag, 0x01);
}

#[test]
fn test_full_replay_92_94_96_with_terminator_draining() {
    let server = QrtrAddr { node: 5, port: 21 };
    let mut mock = MockQrtr::default();

    // Replay `92` (lookup -> NEW_SERVER -> set_backlight -> terminator -> resp 1076 -> ind 1076 cmd 5)
    mock.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    mock.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000000000000000000000000000000000000"),
    );
    mock.push_rx(
        server,
        unhex("0201002000190002040000000000100800340400000000000011040000000000"),
    );
    mock.push_rx(
        server,
        unhex("04010021003a000108003404000000000000022c002a000a12099877172cb9df39ef11bd16dd48fc9aa65712140d0108000011fbe152340d0000001a0408011005"),
    );

    let mut client = QshClient::new(mock, Suid::PERIDOT_DEFAULT).with_timeout(Duration::from_millis(200));
    let ack = client.set_backlight(1).unwrap();
    assert_eq!(client.server_addr(), Some(server));
    assert_eq!(ack.txn_id, 1);
    assert_eq!(ack.report_id, 1076);
    assert_eq!(ack.event.event_msg_id, OEM_CONFIG_EVENT_MSG_ID);
    assert_eq!(ack.event.status, 1);
    assert_eq!(ack.event.cmd, OEM_CMD_SET_BACKLIGHT);

    // Replay `94` (`set_lux` 13.839872 -> report_id 1104, cmd 15)
    let mut mock2 = MockQrtr::default();
    mock2.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    mock2.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000000000000000000000000000000000000"),
    );
    mock2.push_rx(
        server,
        unhex("0201002000190002040000000000100800500400000000000011040000000000"),
    );
    mock2.push_rx(
        server,
        unhex("04010021003a000108005004000000000000022c002a000a12099877172cb9df39ef11bd16dd48fc9aa65712140d0108000011bda4b7930d0000001a040801100f"),
    );
    let mut client2 = QshClient::new(mock2, Suid::PERIDOT_DEFAULT).with_timeout(Duration::from_millis(200));
    let ack2 = client2.set_lux(13.839872).unwrap();
    assert_eq!(ack2.report_id, 1104);
    assert_eq!(ack2.event.cmd, OEM_CMD_SET_LUX);

    // Replay `96` (`txn_id = 0x1234` echoed in response, indication has `txn_id = 1`)
    let mut mock3 = MockQrtr::default();
    mock3.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    mock3.push_rx(
        server,
        unhex("02341220001900020400000000001008007d0400000000000011040000000000"),
    );
    mock3.push_rx(
        server,
        unhex("04010021003a000108007d04000000000000022c002a000a12099877172cb9df39ef11bd16dd48fc9aa65712140d0108000011fd3e43f90d0000001a0408011005"),
    );
    let mut client3 = QshClient::new(mock3, Suid::PERIDOT_DEFAULT)
        .with_initial_txn_id(0x1234)
        .with_timeout(Duration::from_millis(200));
    let ack3 = client3.set_backlight(1).unwrap();
    assert_eq!(ack3.txn_id, 0x1234);
    assert_eq!(ack3.report_id, 0x047d);
}

#[test]
fn test_adsp_ssr_del_server_triggers_relookup_and_recovers() {
    // Replays `103-frida-adsp-ssr-monitor.jsonl` DEL_SERVER (0x05) followed by NEW_SERVER (0x04)
    // and post-SSR QMI response (`106`: report_id = 0x35 = 53, cmd 5).
    let server = QrtrAddr { node: 5, port: 21 };
    let del_pkt = unhex("0500000090010000010000000500000015000000");
    assert_eq!(QrtrCtrlPkt::decode(&del_pkt).unwrap().cmd, QRTR_TYPE_DEL_SERVER);

    let mut mock = MockQrtr::default();
    // Initial lookup succeeds -> (5, 21)
    mock.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    // During first request, ADSP SSR fires DEL_SERVER
    mock.push_rx(QrtrAddr::CTRL, del_pkt);
    // Automatic relookup gets NEW_SERVER (5, 21)
    mock.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    // Retried request uses txn_id = 2 -> response with txn_id=2, report_id=53 (0x35)
    mock.push_rx(
        server,
        unhex("0202002000190002040000000000100800350000000000000011040000000000"),
    );
    mock.push_rx(
        server,
        unhex("04010021003a000108003500000000000000022c002a000a12099877172cb9df39ef11bd16dd48fc9aa65712140d010800001101000000000000001a0408011005"),
    );

    let mut client = QshClient::new(mock, Suid::PERIDOT_DEFAULT).with_timeout(Duration::from_millis(200));
    let ack = client.set_backlight(1).unwrap();
    assert_eq!(client.relookup_count(), 1);
    assert_eq!(ack.txn_id, 2);
    assert_eq!(ack.report_id, 53);
    assert_eq!(ack.event.cmd, OEM_CMD_SET_BACKLIGHT);
}

#[test]
fn test_malformed_qmi_and_proto_buffers_never_panic() {
    // F4 mitigation: truncated/corrupted lengths must return Err, never panic.
    let bad_inputs: &[&[u8]] = &[
        &[],
        &[0x02, 0x01],
        &[0x02, 0x01, 0x00, 0x20, 0x00, 0xff, 0xff, 0x02],
        &[0x04, 0x01, 0x00, 0x21, 0x00, 0x05, 0x00, 0x02, 0x02, 0x00, 0xff, 0xff],
    ];
    for b in bad_inputs {
        assert!(decode_sns_client_resp(b).is_err());
        assert!(decode_sns_client_report_ind(b).is_err());
    }
    let bad_proto: &[&[u8]] = &[&[], &[0x0a, 0xff], &[0x12, 0x05, 0x0d], &[0xff; 16]];
    for b in bad_proto {
        assert!(decode_oem_config_event(b).is_err());
    }

    // Timeout path returns TransportError::Timeout cleanly.
    let mock = MockQrtr::default();
    let mut client = QshClient::new(mock, Suid::PERIDOT_DEFAULT).with_timeout(Duration::from_millis(10));
    assert!(matches!(client.set_lux(10.0), Err(TransportError::Timeout)));
}

#[test]
fn test_unrelated_indications_and_proto3_default_status_do_not_break_set_lux() {
    let server = QrtrAddr { node: 5, port: 21 };
    let mut mock = MockQrtr::default();

    mock.push_rx(
        QrtrAddr::CTRL,
        unhex("0400000090010000010000000500000015000000"),
    );
    // Unrelated indication (event_msg_id = 0x80 = 128, payload without oem_event.status)
    // queued on the persistent QRTR socket ahead of our real set_lux response/indication.
    mock.push_rx(
        server,
        unhex("04010021003600010800160000000000000002280026000a12099877172cb9df39ef11bd16dd48fc9aa65712100d800000001101000000000000001a00"),
    );
    // Real set_lux response (txn=1, report_id=1104)
    mock.push_rx(
        server,
        unhex("0201002000190002040000000000100800500400000000000011040000000000"),
    );
    // Real set_lux 0x801 indication with proto3 default status=0 omitted (payload = 0x10 0x0f -> cmd=15 only)
    mock.push_rx(
        server,
        unhex("040100210038000108005004000000000000022a0028000a12099877172cb9df39ef11bd16dd48fc9aa65712120d0108000011bda4b7930d0000001a02100f"),
    );

    let mut client = QshClient::new(mock, Suid::PERIDOT_DEFAULT).with_timeout(Duration::from_millis(200));
    let ack = client.set_lux(4.13).unwrap();
    assert_eq!(ack.report_id, 1104);
    assert_eq!(ack.event.event_msg_id, OEM_CONFIG_EVENT_MSG_ID);
    assert_eq!(ack.event.status, 0);
    assert_eq!(ack.event.cmd, OEM_CMD_SET_LUX);
    assert!(client
        .transport_info()
        .unwrap()
        .contains("skipped_ind=1 last_skip=0x80"));
}
