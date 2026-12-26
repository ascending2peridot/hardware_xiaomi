// SPDX-License-Identifier: Apache-2.0
//! Event-driven listener for `/dev/mi_display/disp_feature` (`MI_DISP_IOCTL_REGISTER_EVENT` +
//! blocking `poll()`/`read()`), eliminating 20 Hz sysfs polling wakeups on POCO F6 (`peridot`).
//!
//! ABI verified directly against kernel `include/uapi/display/drm/mi_disp.h`,
//! `msm/mi_disp/mi_disp_file.c`, `include/uapi/display/drm/sde_drm.h`, and stock `0xb3764`.

use std::ffi::CString;
use std::io;
use std::os::fd::RawFd;

pub const DEFAULT_DISP_FEATURE_PATH: &str = "/dev/mi_display/disp_feature";
pub const MI_DISP_PRIMARY: u32 = 0;

pub const MI_DISP_EVENT_POWER: u32 = 0;
pub const MI_DISP_EVENT_BACKLIGHT: u32 = 1;
pub const MI_DISP_EVENT_BRIGHTNESS_CLONE: u32 = 5;
pub const MI_DISP_EVENT_51_BRIGHTNESS: u32 = 6;
pub const MI_DISP_EVENT_FLAT_MODE: u32 = 12;

/// Kernel `disp_feature` events subscribed by the daemon.
/// Excludes `MI_DISP_EVENT_BRIGHTNESS_CLONE` (B2: unused by clean-room worker, avoids
/// wasted kernel `kzalloc` and wakeups when external writers touch `brightness_clone`).
/// Keeps both `BACKLIGHT` and `51_BRIGHTNESS` because `DISP_FEATURE_HBM_BACKLIGHT` updates
/// call `dsi_panel_update_backlight` directly without emitting `MI_DISP_EVENT_BACKLIGHT`.
pub const REGISTERED_DISP_EVENTS: [u32; 4] = [
    MI_DISP_EVENT_POWER,
    MI_DISP_EVENT_BACKLIGHT,
    MI_DISP_EVENT_51_BRIGHTNESS,
    MI_DISP_EVENT_FLAT_MODE,
];

/// `SDE_MODE_DPMS_ON` / `MI_DISP_POWER_ON` == 0; LP1 (1), LP2 (2), OFF (5) are non-active.
pub const MI_DISP_POWER_ON: u32 = 0;

/// `_IOW('D', 0x07, struct disp_event_req)` (12-byte request struct).
pub const MI_DISP_IOCTL_REGISTER_EVENT: std::ffi::c_ulong = 0x400c_4407;

const O_RDONLY: i32 = 0;
const O_CLOEXEC: i32 = 0o2000000;
const O_NONBLOCK: i32 = 0o4000;
const POLLIN: i16 = 0x0001;

#[repr(C)]
#[derive(Clone, Copy)]
struct DispEventReq {
    flag: u32,
    disp_id: u32,
    event_type: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

extern "C" {
    fn open(path: *const std::ffi::c_char, oflag: i32, ...) -> i32;
    fn ioctl(fd: i32, request: std::ffi::c_ulong, ...) -> i32;
    fn read(fd: i32, buf: *mut u8, count: usize) -> isize;
    fn write(fd: i32, buf: *const u8, count: usize) -> isize;
    fn poll(fds: *mut PollFd, nfds: usize, timeout_ms: i32) -> i32;
    fn pipe2(fds: *mut i32, flags: i32) -> i32;
    fn close(fd: i32) -> i32;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DispFeatureEvent {
    /// Logical display power (`1` = ON, `0` = OFF/LP1/LP2).
    Power(i32),
    /// Panel 51/backlight brightness level (`0..=max_brightness`).
    Brightness(i32),
    /// Panel `brightness_clone` value.
    BrightnessClone(i32),
    /// Panel `flat_mode` (`0` or `1`).
    FlatMode(i32),
}

/// Zero-allocation parser for a `read()` buffer of packed `struct disp_event_resp` records.
/// Header layout (12 B): `disp_id: i32`, `event_type: u32`, `length: u32` (total record bytes).
pub fn parse_disp_events<F>(buf: &[u8], expected_disp_id: i32, mut on_event: F)
where
    F: FnMut(DispFeatureEvent),
{
    let mut off = 0usize;
    while off + 12 <= buf.len() {
        let disp_id = i32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
        let event_type = u32::from_le_bytes(buf[off + 4..off + 8].try_into().unwrap());
        let length = u32::from_le_bytes(buf[off + 8..off + 12].try_into().unwrap()) as usize;

        if length < 12 || off + length > buf.len() {
            break;
        }
        let payload = &buf[off + 12..off + length];
        off += length;

        if disp_id != expected_disp_id {
            continue;
        }
        let val = match payload.len() {
            4 => u32::from_le_bytes(payload.try_into().unwrap()),
            2 => u16::from_le_bytes(payload.try_into().unwrap()) as u32,
            1 => payload[0] as u32,
            _ => continue,
        };

        match event_type {
            MI_DISP_EVENT_POWER => {
                let logical_power = if val == MI_DISP_POWER_ON { 1 } else { 0 };
                on_event(DispFeatureEvent::Power(logical_power));
            }
            MI_DISP_EVENT_BACKLIGHT | MI_DISP_EVENT_51_BRIGHTNESS => {
                on_event(DispFeatureEvent::Brightness(val as i32));
            }
            MI_DISP_EVENT_BRIGHTNESS_CLONE => {
                on_event(DispFeatureEvent::BrightnessClone(val as i32));
            }
            MI_DISP_EVENT_FLAT_MODE => {
                on_event(DispFeatureEvent::FlatMode(val as i32));
            }
            _ => {}
        }
    }
}

/// Thread-safe wakeup handle allowing clean shutdown of a blocking `DispFeatureMonitor::poll_once`.
#[derive(Clone)]
pub struct DispFeatureWaker {
    tx_fd: RawFd,
}

impl DispFeatureWaker {
    pub fn wake(&self) {
        if self.tx_fd >= 0 {
            let b = [1u8; 1];
            unsafe {
                let _ = write(self.tx_fd, b.as_ptr(), 1);
            }
        }
    }
}

/// Blocking event-driven `/dev/mi_display/disp_feature` client.
pub struct DispFeatureMonitor {
    dev_fd: RawFd,
    wake_rx: RawFd,
    wake_tx: RawFd,
    disp_id: i32,
}

impl DispFeatureMonitor {
    pub fn open(path: &str, disp_id: u32) -> io::Result<Self> {
        let cpath = CString::new(path)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid device path"))?;
        let dev_fd = unsafe { open(cpath.as_ptr(), O_RDONLY | O_CLOEXEC) };
        if dev_fd < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut registered_any = false;
        for ev in REGISTERED_DISP_EVENTS {
            let req = DispEventReq {
                flag: 0,
                disp_id,
                event_type: ev,
            };
            let rc = unsafe { ioctl(dev_fd, MI_DISP_IOCTL_REGISTER_EVENT, &req) };
            if rc == 0 {
                registered_any = true;
            }
        }
        if !registered_any {
            let err = io::Error::last_os_error();
            unsafe { close(dev_fd) };
            return Err(err);
        }

        let mut fds = [-1i32; 2];
        if unsafe { pipe2(fds.as_mut_ptr(), O_CLOEXEC | O_NONBLOCK) } < 0 {
            let err = io::Error::last_os_error();
            unsafe { close(dev_fd) };
            return Err(err);
        }

        Ok(Self {
            dev_fd,
            wake_rx: fds[0],
            wake_tx: fds[1],
            disp_id: disp_id as i32,
        })
    }

    pub fn waker(&self) -> DispFeatureWaker {
        DispFeatureWaker {
            tx_fd: self.wake_tx,
        }
    }

    /// Blocks indefinitely (`timeout = -1`, 0 wakeups in idle) until display events arrive
    /// or `waker().wake()` signals shutdown. Returns `Ok(false)` on wakeup/EOF.
    pub fn wait_and_dispatch<F>(&self, buf: &mut [u8; 1024], mut on_event: F) -> io::Result<bool>
    where
        F: FnMut(DispFeatureEvent),
    {
        let mut pfds = [
            PollFd {
                fd: self.dev_fd,
                events: POLLIN,
                revents: 0,
            },
            PollFd {
                fd: self.wake_rx,
                events: POLLIN,
                revents: 0,
            },
        ];

        let rc = unsafe { poll(pfds.as_mut_ptr(), pfds.len(), -1) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                return Ok(true);
            }
            return Err(err);
        }
        if (pfds[1].revents & POLLIN) != 0 {
            return Ok(false);
        }
        if (pfds[0].revents & POLLIN) != 0 {
            let n = unsafe { read(self.dev_fd, buf.as_mut_ptr(), buf.len()) };
            if n < 0 {
                let err = io::Error::last_os_error();
                if err.kind() == io::ErrorKind::Interrupted
                    || err.kind() == io::ErrorKind::WouldBlock
                {
                    return Ok(true);
                }
                return Err(err);
            }
            if n == 0 {
                return Ok(false);
            }
            parse_disp_events(&buf[..n as usize], self.disp_id, &mut on_event);
        }
        Ok(true)
    }
}

impl Drop for DispFeatureMonitor {
    fn drop(&mut self) {
        if self.dev_fd >= 0 {
            unsafe { close(self.dev_fd) };
        }
        if self.wake_rx >= 0 {
            unsafe { close(self.wake_rx) };
        }
        if self.wake_tx >= 0 {
            unsafe { close(self.wake_tx) };
        }
    }
}
