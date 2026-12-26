// SPDX-License-Identifier: Apache-2.0
//! Clean-room Hall sensor `evdev` (`input_event`) parser and `O_RDONLY` reader.
//! Fixes F8 (`O_RDWR` / `strcpy` / `this+0x50` UAF race from `05-hall-e-input.md` §9).

use std::fs::File;
use std::io::{self, Read};
use std::path::Path;

pub const EV_SW: u16 = 5;
pub const SW_LID: u16 = 0;
/// Size of Linux 64-bit `struct input_event` (`timeval` 16 B + `type` 2 B + `code` 2 B + `value` 4 B).
pub const INPUT_EVENT_SIZE: usize = 24;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputEvent {
    pub tv_sec: i64,
    pub tv_usec: i64,
    pub kind: u16,
    pub code: u16,
    pub value: i32,
}

impl InputEvent {
    pub fn from_le_bytes(buf: &[u8]) -> Option<Self> {
        if buf.len() < INPUT_EVENT_SIZE {
            return None;
        }
        Some(Self {
            tv_sec: i64::from_le_bytes(buf[0..8].try_into().ok()?),
            tv_usec: i64::from_le_bytes(buf[8..16].try_into().ok()?),
            kind: u16::from_le_bytes(buf[16..18].try_into().ok()?),
            code: u16::from_le_bytes(buf[18..20].try_into().ok()?),
            value: i32::from_le_bytes(buf[20..24].try_into().ok()?),
        })
    }

    pub fn to_le_bytes(&self) -> [u8; INPUT_EVENT_SIZE] {
        let mut out = [0u8; INPUT_EVENT_SIZE];
        out[0..8].copy_from_slice(&self.tv_sec.to_le_bytes());
        out[8..16].copy_from_slice(&self.tv_usec.to_le_bytes());
        out[16..18].copy_from_slice(&self.kind.to_le_bytes());
        out[18..20].copy_from_slice(&self.code.to_le_bytes());
        out[20..24].copy_from_slice(&self.value.to_le_bytes());
        out
    }
}

/// Evaluates one decoded `input_event` according to `ICitSensorService::getHallEvent` (`03` §7.3):
/// only `EV_SW (5)` + `SW_LID (0)` returns `value`; all other events return `-1`.
pub fn extract_hall_value(ev: InputEvent) -> i32 {
    if ev.kind == EV_SW && ev.code == SW_LID {
        ev.value
    } else {
        -1
    }
}

/// Safe `O_RDONLY` Hall reader owned behind a `Mutex` (eliminating `this+0x50` UAF).
pub struct HallReader {
    file: File,
}

impl HallReader {
    pub fn open_readonly(path: &Path) -> io::Result<Self> {
        let file = File::open(path)?; // O_RDONLY
        Ok(Self { file })
    }

    /// Reads one `input_event` and returns Hall value (`>= 0`), `3` on EOF/no-data, or `-1` on unwanted event/error.
    pub fn read_hall_event(&mut self) -> i32 {
        let mut buf = [0u8; INPUT_EVENT_SIZE];
        match self.file.read(&mut buf) {
            Ok(0) => 3,
            Ok(n) if n == INPUT_EVENT_SIZE => match InputEvent::from_le_bytes(&buf) {
                Some(ev) => extract_hall_value(ev),
                None => -1,
            },
            _ => -1,
        }
    }
}
