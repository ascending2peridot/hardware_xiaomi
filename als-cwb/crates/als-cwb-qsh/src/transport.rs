// SPDX-License-Identifier: Apache-2.0
//! Native `QshClient` state machine: QRTR lookup (`0x190`), kernel terminator draining,
//! `DEL_SERVER` (ADSP SSR) detection + automatic relookup, `txn_id` / `report_id` correlation,
//! and 7-second operation timeout (`24-qmi-native-spec.md`, `103`–`106`).

use crate::proto::{
    decode_oem_config_event, encode_oem_config_request_into, OemConfigCmd, OemConfigEvent, Suid,
    OEM_CONFIG_EVENT_MSG_ID,
};
use crate::qmi::{
    decode_sns_client_report_ind, decode_sns_client_resp, encode_sns_client_req_into,
    parse_header, QmiError, QMI_CTL_IND, QMI_CTL_RESP, SNS_CLIENT_REPORT_IND_MSG_ID,
    SNS_CLIENT_REQ_MSG_ID,
};
use crate::qrtr::{
    QrtrAddr, QrtrCtrlPkt, QrtrError, QrtrIo, QRTR_TYPE_DEL_SERVER, QRTR_TYPE_NEW_SERVER,
    SNS_CLIENT_SVC_ID,
};
use std::fmt;
use std::time::{Duration, Instant};

pub const DEFAULT_OEM_TIMEOUT: Duration = Duration::from_secs(7);

#[derive(Debug)]
pub enum TransportError {
    Qrtr(QrtrError),
    Qmi(QmiError),
    Proto(crate::proto::ProtoError),
    QmiResultNonZero(u32),
    ServerRemoved,
    Timeout,
}

impl fmt::Display for TransportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "QSH transport error: {self:?}")
    }
}

impl std::error::Error for TransportError {}

impl From<QrtrError> for TransportError {
    fn from(e: QrtrError) -> Self {
        match e {
            QrtrError::Timeout => TransportError::Timeout,
            QrtrError::ServerRemoved => TransportError::ServerRemoved,
            other => TransportError::Qrtr(other),
        }
    }
}

impl From<QmiError> for TransportError {
    fn from(e: QmiError) -> Self {
        TransportError::Qmi(e)
    }
}

impl From<crate::proto::ProtoError> for TransportError {
    fn from(e: crate::proto::ProtoError) -> Self {
        TransportError::Proto(e)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OemAck {
    pub txn_id: u16,
    pub report_id: u64,
    pub event: OemConfigEvent,
}

pub trait QshTransport: Send {
    fn set_lux(&mut self, lux: f32) -> Result<OemAck, TransportError>;
    fn set_backlight(&mut self, state: u32) -> Result<OemAck, TransportError>;

    /// Optional diagnostic summary (resolved QRTR endpoint and SSR relookup count) for logcat.
    fn transport_info(&self) -> Option<String> {
        None
    }
}

pub struct QshClient<T: QrtrIo> {
    io: T,
    suid: Suid,
    server: Option<QrtrAddr>,
    next_txn_id: u16,
    timeout: Duration,
    rx_buf: [u8; 1024],
    relookup_count: u64,
    skipped_indications: u64,
    last_skipped_event_id: Option<u32>,
}

impl<T: QrtrIo> QshClient<T> {
    pub fn new(io: T, suid: Suid) -> Self {
        Self {
            io,
            suid,
            server: None,
            next_txn_id: 1,
            timeout: DEFAULT_OEM_TIMEOUT,
            rx_buf: [0u8; 1024],
            relookup_count: 0,
            skipped_indications: 0,
            last_skipped_event_id: None,
        }
    }

    pub fn with_timeout(mut self, timeout: Duration) -> Self {
        self.timeout = timeout;
        self
    }

    pub fn with_initial_txn_id(mut self, txn_id: u16) -> Self {
        self.next_txn_id = if txn_id == 0 { 1 } else { txn_id };
        self
    }

    pub fn server_addr(&self) -> Option<QrtrAddr> {
        self.server
    }

    pub fn relookup_count(&self) -> u64 {
        self.relookup_count
    }

    fn alloc_txn_id(&mut self) -> u16 {
        let id = self.next_txn_id;
        self.next_txn_id = self.next_txn_id.wrapping_add(1);
        if self.next_txn_id == 0 {
            self.next_txn_id = 1;
        }
        id
    }

    /// Sends `QRTR_TYPE_NEW_LOOKUP (0x0a)` for `SNS_CLIENT_SVC (0x190)` and resolves `(node, port)`.
    /// Explicitly handles `NEW_SERVER` (`0x04`), ignores terminator (`service == 0`), and rejects `DEL_SERVER` (`0x05`).
    pub fn lookup_server(&mut self) -> Result<QrtrAddr, TransportError> {
        let req = QrtrCtrlPkt::new_lookup(SNS_CLIENT_SVC_ID, 0).encode();
        self.io.send_to(QrtrAddr::CTRL, &req)?;

        let deadline = Instant::now() + self.timeout;

        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let (n, src) = self.io.recv_from(&mut self.rx_buf, rem)?;
            if src != QrtrAddr::CTRL {
                continue;
            }
            if let Some(pkt) = QrtrCtrlPkt::decode(&self.rx_buf[..n]) {
                if pkt.is_lookup_terminator() {
                    return Err(TransportError::Qrtr(QrtrError::ServiceNotFound));
                }
                if pkt.cmd == QRTR_TYPE_NEW_SERVER && pkt.service == SNS_CLIENT_SVC_ID {
                    let addr = QrtrAddr {
                        node: pkt.node,
                        port: pkt.port,
                    };
                    self.server = Some(addr);
                    // Return immediately; any trailing terminator packet is also safely drained
                    // by the RX loop in `send_oem_once`.
                    return Ok(addr);
                }
                if pkt.cmd == QRTR_TYPE_DEL_SERVER && pkt.service == SNS_CLIENT_SVC_ID {
                    self.server = None;
                }
            }
        }
        Err(TransportError::Timeout)
    }

    /// Executes an OEM config request with 1 automatic relookup retry if `DEL_SERVER` (ADSP SSR)
    /// invalidates the cached endpoint.
    pub fn send_oem(&mut self, cmd: OemConfigCmd) -> Result<OemAck, TransportError> {
        match self.send_oem_once(cmd) {
            Ok(ack) => Ok(ack),
            Err(TransportError::ServerRemoved) => {
                self.server = None;
                self.relookup_count += 1;
                let _ = self.lookup_server()?;
                self.send_oem_once(cmd)
            }
            Err(e) => Err(e),
        }
    }

    fn send_oem_once(&mut self, cmd: OemConfigCmd) -> Result<OemAck, TransportError> {
        let server = match self.server {
            Some(addr) => addr,
            None => self.lookup_server()?,
        };

        let txn_id = self.alloc_txn_id();
        let mut proto_buf = [0u8; 64];
        let proto_len = encode_oem_config_request_into(self.suid, cmd, &mut proto_buf);
        let mut qmi_buf = [0u8; 128];
        let qmi_len = encode_sns_client_req_into(txn_id, &proto_buf[..proto_len], &mut qmi_buf)?;
        self.io.send_to(server, &qmi_buf[..qmi_len])?;

        let deadline = Instant::now() + self.timeout;
        let mut resp_report_id: Option<u64> = None;
        let mut pending_events: [Option<(u64, OemConfigEvent)>; 8] = Default::default();
        let mut pending_len: usize = 0;

        while Instant::now() < deadline {
            let rem = deadline.saturating_duration_since(Instant::now());
            let (n, src) = self.io.recv_from(&mut self.rx_buf, rem)?;

            // Control plane packets (terminator draining + DEL_SERVER detection)
            if src == QrtrAddr::CTRL {
                if let Some(pkt) = QrtrCtrlPkt::decode(&self.rx_buf[..n]) {
                    if pkt.is_lookup_terminator() {
                        continue;
                    }
                    if pkt.cmd == QRTR_TYPE_DEL_SERVER && pkt.service == SNS_CLIENT_SVC_ID {
                        self.server = None;
                        return Err(TransportError::ServerRemoved);
                    }
                }
                continue;
            }

            if src != server {
                continue;
            }

            let pkt = &self.rx_buf[..n];
            let (hdr, _) = match parse_header(pkt) {
                Ok(h) => h,
                Err(_) => continue,
            };

            if hdr.ctl == QMI_CTL_RESP && hdr.msg_id == SNS_CLIENT_REQ_MSG_ID {
                let resp = decode_sns_client_resp(pkt)?;
                if resp.txn_id != txn_id {
                    continue;
                }
                if resp.result != 0 {
                    return Err(TransportError::QmiResultNonZero(resp.result));
                }
                let rid = resp.report_id.ok_or(QmiError::MissingTlv(0x10))?;
                resp_report_id = Some(rid);
                for slot in &mut pending_events[..pending_len] {
                    if let Some((ev_rid, _)) = slot {
                        if *ev_rid == rid {
                            let (_, ev) = slot.take().unwrap();
                            return Ok(OemAck {
                                txn_id,
                                report_id: rid,
                                event: ev,
                            });
                        }
                    }
                }
            } else if hdr.ctl == QMI_CTL_IND && hdr.msg_id == SNS_CLIENT_REPORT_IND_MSG_ID {
                let ind = match decode_sns_client_report_ind(pkt) {
                    Ok(i) => i,
                    Err(_) => {
                        self.skipped_indications += 1;
                        continue;
                    }
                };
                let ev = match decode_oem_config_event(ind.event_msg_bytes) {
                    Ok(e) => e,
                    Err(_) => {
                        self.skipped_indications += 1;
                        continue;
                    }
                };
                if ev.event_msg_id != OEM_CONFIG_EVENT_MSG_ID {
                    self.skipped_indications += 1;
                    self.last_skipped_event_id = Some(ev.event_msg_id);
                    continue;
                }
                if let Some(expected_rid) = resp_report_id {
                    if ind.report_id == expected_rid {
                        return Ok(OemAck {
                            txn_id,
                            report_id: ind.report_id,
                            event: ev,
                        });
                    }
                    self.skipped_indications += 1;
                    continue;
                }
                if pending_len < pending_events.len() {
                    pending_events[pending_len] = Some((ind.report_id, ev));
                    pending_len += 1;
                }
            }
        }

        Err(TransportError::Timeout)
    }
}

impl<T: QrtrIo> QshTransport for QshClient<T> {
    fn set_lux(&mut self, lux: f32) -> Result<OemAck, TransportError> {
        self.send_oem(OemConfigCmd::SetLux(lux))
    }

    fn set_backlight(&mut self, state: u32) -> Result<OemAck, TransportError> {
        self.send_oem(OemConfigCmd::SetBacklight(state))
    }

    fn transport_info(&self) -> Option<String> {
        let ep = match self.server {
            Some(a) => format!("node={} port={}", a.node, a.port),
            None => "unresolved".to_string(),
        };
        let skip = match self.last_skipped_event_id {
            Some(id) => format!(" skipped_ind={} last_skip=0x{:x}", self.skipped_indications, id),
            None if self.skipped_indications > 0 => {
                format!(" skipped_ind={}", self.skipped_indications)
            }
            None => String::new(),
        };
        Some(format!("{ep} relookups={}{skip}", self.relookup_count))
    }
}
