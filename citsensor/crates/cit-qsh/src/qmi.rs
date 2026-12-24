// SPDX-License-Identifier: Apache-2.0
//! QMI 7-byte header and TLV encoder/decoder with strict bounds checks (mitigates F4).
//! Matches `24-qmi-native-spec.md` §2 and evidences `85`, `92`, `94`, `96`.

use std::fmt;

pub const QMI_HEADER_LEN: usize = 7;

pub const QMI_CTL_REQ: u8 = 0x00;
pub const QMI_CTL_RESP: u8 = 0x02;
pub const QMI_CTL_IND: u8 = 0x04;

pub const SNS_CLIENT_REQ_MSG_ID: u16 = 0x0020;
pub const SNS_CLIENT_REPORT_IND_MSG_ID: u16 = 0x0021;
pub const SNS_CLIENT_JUMBO_REPORT_IND_MSG_ID: u16 = 0x0022;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QmiHeader {
    pub ctl: u8,
    pub txn_id: u16,
    pub msg_id: u16,
    pub msg_len: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QmiTlv<'a> {
    pub tag: u8,
    pub val: &'a [u8],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SnsClientResp {
    pub txn_id: u16,
    pub result: u32,
    pub report_id: Option<u64>,
    pub extra_status: Option<u32>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SnsClientReportInd<'a> {
    pub txn_id: u16,
    pub report_id: u64,
    pub event_msg_bytes: &'a [u8],
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum QmiError {
    Truncated,
    PayloadLengthMismatch,
    UnexpectedMsg { ctl: u8, msg_id: u16 },
    MissingTlv(u8),
    InvalidTlvLength(u8),
    PayloadTooLarge,
}

impl fmt::Display for QmiError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "QMI codec error: {self:?}")
    }
}

impl std::error::Error for QmiError {}

pub fn parse_header(buf: &[u8]) -> Result<(QmiHeader, &[u8]), QmiError> {
    if buf.len() < QMI_HEADER_LEN {
        return Err(QmiError::Truncated);
    }
    let hdr = QmiHeader {
        ctl: buf[0],
        txn_id: u16::from_le_bytes([buf[1], buf[2]]),
        msg_id: u16::from_le_bytes([buf[3], buf[4]]),
        msg_len: u16::from_le_bytes([buf[5], buf[6]]),
    };
    let expected_total = QMI_HEADER_LEN + (hdr.msg_len as usize);
    if buf.len() < expected_total {
        return Err(QmiError::PayloadLengthMismatch);
    }
    Ok((hdr, &buf[QMI_HEADER_LEN..expected_total]))
}

/// Zero-allocation iterator over QMI TLVs inside a validated QMI message body.
pub struct TlvIter<'a> {
    rest: &'a [u8],
}

impl<'a> TlvIter<'a> {
    #[inline]
    pub fn new(body: &'a [u8]) -> Self {
        Self { rest: body }
    }
}

impl<'a> Iterator for TlvIter<'a> {
    type Item = Result<QmiTlv<'a>, QmiError>;

    #[inline]
    fn next(&mut self) -> Option<Self::Item> {
        if self.rest.is_empty() {
            return None;
        }
        if self.rest.len() < 3 {
            self.rest = &[];
            return Some(Err(QmiError::Truncated));
        }
        let tag = self.rest[0];
        let len = u16::from_le_bytes([self.rest[1], self.rest[2]]) as usize;
        let tail = &self.rest[3..];
        if tail.len() < len {
            self.rest = &[];
            return Some(Err(QmiError::InvalidTlvLength(tag)));
        }
        let val = &tail[..len];
        self.rest = &tail[len..];
        Some(Ok(QmiTlv { tag, val }))
    }
}

pub fn iter_tlvs<'a>(body: &'a [u8]) -> Result<Vec<QmiTlv<'a>>, QmiError> {
    TlvIter::new(body).collect()
}

/// Zero-allocation encoder for `SNS_CLIENT_REQ_V01` (`ctl=0x00, msg_id=0x0020`) into a caller buffer.
pub fn encode_sns_client_req_into(
    txn_id: u16,
    proto_payload: &[u8],
    out: &mut [u8],
) -> Result<usize, QmiError> {
    let proto_len = u16::try_from(proto_payload.len()).map_err(|_| QmiError::PayloadTooLarge)?;
    let tlv_val_len = proto_len
        .checked_add(2)
        .ok_or(QmiError::PayloadTooLarge)?;
    let msg_len = tlv_val_len
        .checked_add(3)
        .ok_or(QmiError::PayloadTooLarge)?;
    let total = QMI_HEADER_LEN + (msg_len as usize);
    if out.len() < total {
        return Err(QmiError::PayloadTooLarge);
    }

    out[0] = QMI_CTL_REQ;
    out[1..3].copy_from_slice(&txn_id.to_le_bytes());
    out[3..5].copy_from_slice(&SNS_CLIENT_REQ_MSG_ID.to_le_bytes());
    out[5..7].copy_from_slice(&msg_len.to_le_bytes());
    // TLV 0x01
    out[7] = 0x01;
    out[8..10].copy_from_slice(&tlv_val_len.to_le_bytes());
    out[10..12].copy_from_slice(&proto_len.to_le_bytes());
    out[12..total].copy_from_slice(proto_payload);
    Ok(total)
}

/// Encodes `SNS_CLIENT_REQ_V01` (`ctl=0x00, msg_id=0x0020`):
/// TLV `0x01` = `u16(N LE)` + `N` bytes of `sns_client_request_msg`.
pub fn encode_sns_client_req(txn_id: u16, proto_payload: &[u8]) -> Result<Vec<u8>, QmiError> {
    let total = QMI_HEADER_LEN + 5 + proto_payload.len();
    let mut out = vec![0u8; total];
    let n = encode_sns_client_req_into(txn_id, proto_payload, &mut out)?;
    out.truncate(n);
    Ok(out)
}

/// Decodes `SNS_CLIENT_RESP_V01` (`ctl=0x02, msg_id=0x0020`) with zero heap allocations.
pub fn decode_sns_client_resp(buf: &[u8]) -> Result<SnsClientResp, QmiError> {
    let (hdr, body) = parse_header(buf)?;
    if hdr.ctl != QMI_CTL_RESP || hdr.msg_id != SNS_CLIENT_REQ_MSG_ID {
        return Err(QmiError::UnexpectedMsg {
            ctl: hdr.ctl,
            msg_id: hdr.msg_id,
        });
    }
    let mut result: Option<u32> = None;
    let mut report_id: Option<u64> = None;
    let mut extra_status: Option<u32> = None;

    for tlv in TlvIter::new(body) {
        let tlv = tlv?;
        match tlv.tag {
            0x02 => {
                if tlv.val.len() != 4 {
                    return Err(QmiError::InvalidTlvLength(0x02));
                }
                result = Some(u32::from_le_bytes(tlv.val.try_into().unwrap()));
            }
            0x10 => {
                if tlv.val.len() != 8 {
                    return Err(QmiError::InvalidTlvLength(0x10));
                }
                report_id = Some(u64::from_le_bytes(tlv.val.try_into().unwrap()));
            }
            0x11 => {
                if tlv.val.len() != 4 {
                    return Err(QmiError::InvalidTlvLength(0x11));
                }
                extra_status = Some(u32::from_le_bytes(tlv.val.try_into().unwrap()));
            }
            _ => {}
        }
    }

    Ok(SnsClientResp {
        txn_id: hdr.txn_id,
        result: result.ok_or(QmiError::MissingTlv(0x02))?,
        report_id,
        extra_status,
    })
}

/// Decodes `SNS_CLIENT_REPORT_IND_V01` (`ctl=0x04, msg_id=0x0021`) with zero heap allocations.
pub fn decode_sns_client_report_ind(buf: &[u8]) -> Result<SnsClientReportInd<'_>, QmiError> {
    let (hdr, body) = parse_header(buf)?;
    if hdr.ctl != QMI_CTL_IND || hdr.msg_id != SNS_CLIENT_REPORT_IND_MSG_ID {
        return Err(QmiError::UnexpectedMsg {
            ctl: hdr.ctl,
            msg_id: hdr.msg_id,
        });
    }
    let mut report_id: Option<u64> = None;
    let mut event_msg_bytes: Option<&[u8]> = None;

    for tlv in TlvIter::new(body) {
        let tlv = tlv?;
        match tlv.tag {
            0x01 => {
                if tlv.val.len() != 8 {
                    return Err(QmiError::InvalidTlvLength(0x01));
                }
                report_id = Some(u64::from_le_bytes(tlv.val.try_into().unwrap()));
            }
            0x02 => {
                if tlv.val.len() < 2 {
                    return Err(QmiError::InvalidTlvLength(0x02));
                }
                let inner_len = u16::from_le_bytes([tlv.val[0], tlv.val[1]]) as usize;
                if tlv.val.len() < 2 + inner_len {
                    return Err(QmiError::InvalidTlvLength(0x02));
                }
                event_msg_bytes = Some(&tlv.val[2..2 + inner_len]);
            }
            _ => {}
        }
    }

    Ok(SnsClientReportInd {
        txn_id: hdr.txn_id,
        report_id: report_id.ok_or(QmiError::MissingTlv(0x01))?,
        event_msg_bytes: event_msg_bytes.ok_or(QmiError::MissingTlv(0x02))?,
    })
}
