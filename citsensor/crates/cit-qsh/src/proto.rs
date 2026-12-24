// SPDX-License-Identifier: Apache-2.0
//! Zero-dependency protobuf wire codec for normal-path QSH OEM messages:
//! - `sns_client_request_msg` (`set_lux` cmd 15 = 42 B, `set_backlight` cmd 5 = 39 B)
//! - `sns_client_event_msg` (event `0x801`, `sns_physical_sensor_oem_config_event`)
//! Verified byte-for-byte against evidences `68`, `83`, `92`, `93`, `94`, `96`.

use std::fmt;

pub const OEM_CONFIG_REQ_MSG_ID: u32 = 0x0800;
pub const OEM_CONFIG_EVENT_MSG_ID: u32 = 0x0801;

pub const OEM_CMD_SET_BACKLIGHT: u32 = 5;
pub const OEM_CMD_SET_LUX: u32 = 15;

/// `sns_std_suid` wire representation (two fixed64 values stored in wire byte order).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Suid {
    pub low_bytes: [u8; 8],
    pub high_bytes: [u8; 8],
}

impl Suid {
    /// Constant SUID observed across reboots on POCO F6 (`peridot`, `99-reboot-comparison.txt`).
    pub const PERIDOT_DEFAULT: Self = Self {
        low_bytes: [0x98, 0x77, 0x17, 0x2c, 0xb9, 0xdf, 0x39, 0xef],
        high_bytes: [0xbd, 0x16, 0xdd, 0x48, 0xfc, 0x9a, 0xa6, 0x57],
    };
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OemConfigCmd {
    /// `set_lux` (cmd = 15, field 11 = float32).
    SetLux(f32),
    /// `set_backlight` (cmd = 5, field 9 = varint u32 0/1).
    SetBacklight(u32),
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OemConfigEvent {
    pub suid: Suid,
    pub event_msg_id: u32,
    pub timestamp: u64,
    pub status: u32,
    pub cmd: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ProtoError {
    Truncated,
    InvalidWireType(u8),
    VarintOverflow,
    MissingField(&'static str),
}

impl fmt::Display for ProtoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "protobuf codec error: {self:?}")
    }
}

impl std::error::Error for ProtoError {}

fn write_varint(out: &mut Vec<u8>, mut v: u64) {
    loop {
        let mut byte = (v & 0x7f) as u8;
        v >>= 7;
        if v != 0 {
            byte |= 0x80;
        }
        out.push(byte);
        if v == 0 {
            break;
        }
    }
}

fn read_varint(buf: &[u8], pos: &mut usize) -> Result<u64, ProtoError> {
    let mut val = 0u64;
    let mut shift = 0u32;
    loop {
        let b = *buf.get(*pos).ok_or(ProtoError::Truncated)?;
        *pos += 1;
        if shift >= 64 {
            return Err(ProtoError::VarintOverflow);
        }
        val |= ((b & 0x7f) as u64) << shift;
        if (b & 0x80) == 0 {
            return Ok(val);
        }
        shift += 7;
    }
}

fn read_bytes<'a>(buf: &'a [u8], pos: &mut usize) -> Result<&'a [u8], ProtoError> {
    let len = read_varint(buf, pos)? as usize;
    let end = pos.checked_add(len).ok_or(ProtoError::Truncated)?;
    if end > buf.len() {
        return Err(ProtoError::Truncated);
    }
    let slice = &buf[*pos..end];
    *pos = end;
    Ok(slice)
}

fn skip_field(buf: &[u8], pos: &mut usize, wire_type: u8) -> Result<(), ProtoError> {
    match wire_type {
        0 => {
            let _ = read_varint(buf, pos)?;
            Ok(())
        }
        1 => {
            if *pos + 8 > buf.len() {
                return Err(ProtoError::Truncated);
            }
            *pos += 8;
            Ok(())
        }
        2 => {
            let _ = read_bytes(buf, pos)?;
            Ok(())
        }
        5 => {
            if *pos + 4 > buf.len() {
                return Err(ProtoError::Truncated);
            }
            *pos += 4;
            Ok(())
        }
        wt => Err(ProtoError::InvalidWireType(wt)),
    }
}

/// Encodes `sns_client_request_msg` envelope (42 B for `SetLux`, 39 B for `SetBacklight`).
pub fn encode_oem_config_request(suid: Suid, cmd: OemConfigCmd) -> Vec<u8> {
    let mut oem_payload = Vec::with_capacity(8);
    match cmd {
        OemConfigCmd::SetLux(lux) => {
            // field 1 (varint) = 15 (0x08 0x0f)
            oem_payload.push(0x08);
            write_varint(&mut oem_payload, OEM_CMD_SET_LUX as u64);
            // field 11 (fixed32 float, tag (11<<3)|5 = 0x5d)
            oem_payload.push(0x5d);
            oem_payload.extend_from_slice(&lux.to_le_bytes());
        }
        OemConfigCmd::SetBacklight(state) => {
            // field 1 (varint) = 5 (0x08 0x05)
            oem_payload.push(0x08);
            write_varint(&mut oem_payload, OEM_CMD_SET_BACKLIGHT as u64);
            // field 9 (varint, tag (9<<3)|0 = 0x48)
            oem_payload.push(0x48);
            write_varint(&mut oem_payload, state as u64);
        }
    }

    // sns_std_request: field 2 (0x12) = length-delimited oem_payload
    let mut std_req = Vec::with_capacity(2 + oem_payload.len());
    std_req.push(0x12);
    write_varint(&mut std_req, oem_payload.len() as u64);
    std_req.extend_from_slice(&oem_payload);

    let mut out = Vec::with_capacity(42);
    // field 1 (0x0a): sns_std_suid (len 18 = 0x12)
    out.push(0x0a);
    out.push(18);
    out.push(0x09); // fixed64 low
    out.extend_from_slice(&suid.low_bytes);
    out.push(0x11); // fixed64 high
    out.extend_from_slice(&suid.high_bytes);

    // field 2 (0x15): fixed32 msg_id = 0x0800
    out.push(0x15);
    out.extend_from_slice(&OEM_CONFIG_REQ_MSG_ID.to_le_bytes());

    // field 3 (0x1a): suspend_config { field1=1, field2=1 }
    out.extend_from_slice(&[0x1a, 0x04, 0x08, 0x01, 0x10, 0x01]);

    // field 4 (0x22): sns_std_request
    out.push(0x22);
    write_varint(&mut out, std_req.len() as u64);
    out.extend_from_slice(&std_req);
    out
}

/// Decodes `sns_client_event_msg` containing one or more `sns_client_event` entries.
/// Prioritizes any entry with `event_msg_id == 0x0801` (`sns_physical_sensor_oem_config_event`),
/// tolerating Proto3 default-zero omission of `status`/`cmd`. Non-`0x0801` entries are returned
/// cleanly with `status = 0, cmd = 0` so the transport loop can skip them without aborting.
pub fn decode_oem_config_event(buf: &[u8]) -> Result<OemConfigEvent, ProtoError> {
    let mut pos = 0usize;
    let mut suid_low: Option<[u8; 8]> = None;
    let mut suid_high: Option<[u8; 8]> = None;
    let mut matched_oem: Option<(u32, u64, u32, u32)> = None;
    let mut fallback_ev: Option<(u32, u64)> = None;

    while pos < buf.len() {
        let tag = read_varint(buf, &mut pos)?;
        let field = (tag >> 3) as u32;
        let wt = (tag & 0x07) as u8;
        match (field, wt) {
            (1, 2) => {
                // sns_std_suid
                let sub = read_bytes(buf, &mut pos)?;
                let mut sp = 0usize;
                while sp < sub.len() {
                    let stag = read_varint(sub, &mut sp)?;
                    let sf = (stag >> 3) as u32;
                    let swt = (stag & 0x07) as u8;
                    match (sf, swt) {
                        (1, 1) => {
                            if sp + 8 > sub.len() {
                                return Err(ProtoError::Truncated);
                            }
                            suid_low = Some(sub[sp..sp + 8].try_into().unwrap());
                            sp += 8;
                        }
                        (2, 1) => {
                            if sp + 8 > sub.len() {
                                return Err(ProtoError::Truncated);
                            }
                            suid_high = Some(sub[sp..sp + 8].try_into().unwrap());
                            sp += 8;
                        }
                        _ => skip_field(sub, &mut sp, swt)?,
                    }
                }
            }
            (2, 2) => {
                // repeated sns_client_event_msg_sns_client_event
                let ev = read_bytes(buf, &mut pos)?;
                let mut ep = 0usize;
                let mut ev_msg_id: Option<u32> = None;
                let mut ev_ts: u64 = 0;
                let mut ev_payload: Option<&[u8]> = None;
                while ep < ev.len() {
                    let etag = read_varint(ev, &mut ep)?;
                    let ef = (etag >> 3) as u32;
                    let ewt = (etag & 0x07) as u8;
                    match (ef, ewt) {
                        (1, 5) => {
                            if ep + 4 > ev.len() {
                                return Err(ProtoError::Truncated);
                            }
                            ev_msg_id =
                                Some(u32::from_le_bytes(ev[ep..ep + 4].try_into().unwrap()));
                            ep += 4;
                        }
                        (2, 1) => {
                            if ep + 8 > ev.len() {
                                return Err(ProtoError::Truncated);
                            }
                            ev_ts = u64::from_le_bytes(ev[ep..ep + 8].try_into().unwrap());
                            ep += 8;
                        }
                        (3, 2) => {
                            ev_payload = Some(read_bytes(ev, &mut ep)?);
                        }
                        _ => skip_field(ev, &mut ep, ewt)?,
                    }
                }
                if let Some(mid) = ev_msg_id {
                    if mid == OEM_CONFIG_EVENT_MSG_ID {
                        let mut status: u32 = 0;
                        let mut cmd: u32 = 0;
                        if let Some(pl) = ev_payload {
                            let mut pp = 0usize;
                            while pp < pl.len() {
                                let ptag = read_varint(pl, &mut pp)?;
                                let pf = (ptag >> 3) as u32;
                                let pwt = (ptag & 0x07) as u8;
                                match (pf, pwt) {
                                    (1, 0) => status = read_varint(pl, &mut pp)? as u32,
                                    (2, 0) => cmd = read_varint(pl, &mut pp)? as u32,
                                    _ => skip_field(pl, &mut pp, pwt)?,
                                }
                            }
                        }
                        matched_oem = Some((mid, ev_ts, status, cmd));
                    } else if fallback_ev.is_none() {
                        fallback_ev = Some((mid, ev_ts));
                    }
                }
            }
            _ => skip_field(buf, &mut pos, wt)?,
        }
    }

    let suid = Suid {
        low_bytes: suid_low.ok_or(ProtoError::MissingField("suid.low"))?,
        high_bytes: suid_high.ok_or(ProtoError::MissingField("suid.high"))?,
    };

    if let Some((mid, ts, status, cmd)) = matched_oem {
        Ok(OemConfigEvent {
            suid,
            event_msg_id: mid,
            timestamp: ts,
            status,
            cmd,
        })
    } else if let Some((mid, ts)) = fallback_ev {
        Ok(OemConfigEvent {
            suid,
            event_msg_id: mid,
            timestamp: ts,
            status: 0,
            cmd: 0,
        })
    } else {
        Err(ProtoError::MissingField("event_msg_id"))
    }
}
