// SPDX-License-Identifier: Apache-2.0
//! Zero-dependency logger targeting Android `liblog` (`__android_log_write`) on device
//! with `LOG_TAG = "CitSensorService"` and `stderr` fallback on host builds.
//!
//! Includes a lock-free `LogThrottle` so first-occurrence "proof of life" events always
//! appear immediately in `logcat -s CitSensorService` while hotpath telemetry is rate-limited
//! (default 5 s) unless verbose logging is enabled via `enableCitSensorServiceLog(true)`.

use std::fmt::{self, Write as _};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

pub const ANDROID_LOG_DEBUG: i32 = 3;
pub const ANDROID_LOG_INFO: i32 = 4;
pub const ANDROID_LOG_WARN: i32 = 5;
pub const ANDROID_LOG_ERROR: i32 = 6;

/// Reduced telemetry cadence (60 s instead of 5 s) to minimize `logd` wakeups during normal use.
pub const DEFAULT_TELEMETRY_INTERVAL_NS: u64 = 60_000_000_000;

static VERBOSE: AtomicBool = AtomicBool::new(false);

pub fn set_verbose(enabled: bool) {
    VERBOSE.store(enabled, Ordering::Relaxed);
}

pub fn is_verbose() -> bool {
    VERBOSE.load(Ordering::Relaxed)
}

#[cfg(android_soong)]
extern "C" {
    fn __android_log_write(prio: i32, tag: *const std::ffi::c_char, text: *const std::ffi::c_char)
        -> i32;
}

struct StackLogBuf {
    buf: [u8; 512],
    len: usize,
}

impl StackLogBuf {
    #[inline]
    fn new() -> Self {
        Self {
            buf: [0u8; 512],
            len: 0,
        }
    }

    #[cfg(not(android_soong))]
    #[inline]
    fn as_str(&self) -> &str {
        std::str::from_utf8(&self.buf[..self.len]).unwrap_or("")
    }

    #[cfg(android_soong)]
    #[inline]
    fn finish_cstr(&mut self) -> *const std::ffi::c_char {
        let end = self.len.min(self.buf.len() - 1);
        self.buf[end] = 0;
        self.buf.as_ptr().cast()
    }
}

impl fmt::Write for StackLogBuf {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let max_len = self.buf.len() - 1;
        for b in s.bytes() {
            if self.len >= max_len {
                break;
            }
            self.buf[self.len] = if b == 0 { b' ' } else { b };
            self.len += 1;
        }
        Ok(())
    }
}

/// Zero-allocation formatted logger writing directly into a 512-byte stack buffer.
pub fn write_fmt(prio: i32, args: fmt::Arguments<'_>) {
    let mut stack = StackLogBuf::new();
    let _ = stack.write_fmt(args);
    #[cfg(android_soong)]
    {
        const TAG: &[u8] = b"CitSensorService\0";
        let ptr = stack.finish_cstr();
        unsafe {
            __android_log_write(prio, TAG.as_ptr().cast(), ptr);
        }
    }
    #[cfg(not(android_soong))]
    {
        let lvl = match prio {
            ANDROID_LOG_DEBUG => 'D',
            ANDROID_LOG_INFO => 'I',
            ANDROID_LOG_WARN => 'W',
            ANDROID_LOG_ERROR => 'E',
            _ => 'I',
        };
        eprintln!("[CitSensorService][{lvl}] {}", stack.as_str());
    }
}

pub fn write_log(prio: i32, msg: &str) {
    write_fmt(prio, format_args!("{msg}"));
}

/// Lock-free rate limiter for hotpath telemetry and repeated error messages.
/// Always permits the very first event (`last_ns == 0`) or any event when verbose mode is active.
pub struct LogThrottle {
    interval_ns: u64,
    last_ns: AtomicU64,
    suppressed: AtomicU64,
}

impl LogThrottle {
    pub const fn new(interval_ns: u64) -> Self {
        Self {
            interval_ns,
            last_ns: AtomicU64::new(0),
            suppressed: AtomicU64::new(0),
        }
    }

    /// Returns `Some(suppressed_since_last)` when the caller should emit a log line.
    pub fn check(&self, now_ns: u64) -> Option<u64> {
        let ts = now_ns.max(1);
        if is_verbose() {
            self.last_ns.store(ts, Ordering::Relaxed);
            return Some(self.suppressed.swap(0, Ordering::Relaxed));
        }
        let prev = self.last_ns.load(Ordering::Relaxed);
        if prev == 0 || ts.saturating_sub(prev) >= self.interval_ns {
            if self
                .last_ns
                .compare_exchange(prev, ts, Ordering::Relaxed, Ordering::Relaxed)
                .is_ok()
            {
                return Some(self.suppressed.swap(0, Ordering::Relaxed));
            }
        }
        self.suppressed.fetch_add(1, Ordering::Relaxed);
        None
    }
}

#[macro_export]
macro_rules! cit_info {
    ($($arg:tt)*) => {
        $crate::log::write_fmt($crate::log::ANDROID_LOG_INFO, format_args!($($arg)*))
    };
}

#[macro_export]
macro_rules! cit_warn {
    ($($arg:tt)*) => {
        $crate::log::write_fmt($crate::log::ANDROID_LOG_WARN, format_args!($($arg)*))
    };
}

#[macro_export]
macro_rules! cit_error {
    ($($arg:tt)*) => {
        $crate::log::write_fmt($crate::log::ANDROID_LOG_ERROR, format_args!($($arg)*))
    };
}

#[macro_export]
macro_rules! cit_debug {
    ($($arg:tt)*) => {
        if $crate::log::is_verbose() {
            $crate::log::write_fmt($crate::log::ANDROID_LOG_DEBUG, format_args!($($arg)*));
        }
    };
}
