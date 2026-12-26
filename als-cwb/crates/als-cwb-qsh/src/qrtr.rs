// SPDX-License-Identifier: Apache-2.0
//! QRTR (`AF_QIPCRTR = 42`) control protocol and Linux/Android socket backend.
//! Validated against `24-qmi-native-spec.md`, `83`, `92`, `94`, `96`, `103`, `106`.

use std::fmt;
use std::io;
use std::os::fd::RawFd;
use std::time::Duration;

pub const AF_QIPCRTR: i32 = 42;
pub const SOCK_DGRAM_CLOEXEC: i32 = 2 | 0o2000000; // SOCK_DGRAM | SOCK_CLOEXEC on Linux/Android

pub const QRTR_NODE_LOCAL: u32 = 1;
pub const QRTR_PORT_CTRL: u32 = 0xffff_fffe;
pub const SNS_CLIENT_SVC_ID: u32 = 0x0190;

pub const QRTR_TYPE_NEW_SERVER: u32 = 0x04;
pub const QRTR_TYPE_DEL_SERVER: u32 = 0x05;
pub const QRTR_TYPE_NEW_LOOKUP: u32 = 0x0a;

pub const QRTR_CTRL_PKT_LEN: usize = 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QrtrAddr {
    pub node: u32,
    pub port: u32,
}

impl QrtrAddr {
    pub const CTRL: Self = Self {
        node: QRTR_NODE_LOCAL,
        port: QRTR_PORT_CTRL,
    };
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QrtrCtrlPkt {
    pub cmd: u32,
    pub service: u32,
    pub instance: u32,
    pub node: u32,
    pub port: u32,
}

impl QrtrCtrlPkt {
    pub fn new_lookup(service: u32, instance: u32) -> Self {
        Self {
            cmd: QRTR_TYPE_NEW_LOOKUP,
            service,
            instance,
            node: 0,
            port: 0,
        }
    }

    pub fn encode(&self) -> [u8; QRTR_CTRL_PKT_LEN] {
        let mut out = [0u8; QRTR_CTRL_PKT_LEN];
        out[0..4].copy_from_slice(&self.cmd.to_le_bytes());
        out[4..8].copy_from_slice(&self.service.to_le_bytes());
        out[8..12].copy_from_slice(&self.instance.to_le_bytes());
        out[12..16].copy_from_slice(&self.node.to_le_bytes());
        out[16..20].copy_from_slice(&self.port.to_le_bytes());
        out
    }

    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() < QRTR_CTRL_PKT_LEN {
            return None;
        }
        Some(Self {
            cmd: u32::from_le_bytes(buf[0..4].try_into().ok()?),
            service: u32::from_le_bytes(buf[4..8].try_into().ok()?),
            instance: u32::from_le_bytes(buf[8..12].try_into().ok()?),
            node: u32::from_le_bytes(buf[12..16].try_into().ok()?),
            port: u32::from_le_bytes(buf[16..20].try_into().ok()?),
        })
    }

    /// Returns true for the kernel's lookup-terminator packet (`NEW_SERVER` with `service == 0`).
    pub fn is_lookup_terminator(&self) -> bool {
        self.cmd == QRTR_TYPE_NEW_SERVER && self.service == 0
    }
}

#[derive(Debug)]
pub enum QrtrError {
    Io(io::Error),
    Timeout,
    ServerRemoved,
    ServiceNotFound,
}

impl fmt::Display for QrtrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            QrtrError::Io(e) => write!(f, "QRTR I/O error: {e}"),
            QrtrError::Timeout => write!(f, "QRTR timeout"),
            QrtrError::ServerRemoved => write!(f, "QRTR server removed (DEL_SERVER / SSR)"),
            QrtrError::ServiceNotFound => write!(f, "QRTR service 0x190 not found"),
        }
    }
}

impl std::error::Error for QrtrError {}

/// Abstract QRTR datagram I/O trait so `QshClient` can run over real Linux `AF_QIPCRTR`
/// sockets on device and over deterministic replay mocks in host CI tests.
pub trait QrtrIo: Send {
    fn send_to(&mut self, addr: QrtrAddr, payload: &[u8]) -> Result<usize, QrtrError>;
    fn recv_from(
        &mut self,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<(usize, QrtrAddr), QrtrError>;
}

#[repr(C)]
#[derive(Clone, Copy)]
struct SockAddrQrtr {
    sq_family: u16,
    sq_node: u32,
    sq_port: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct PollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

const POLLIN: i16 = 0x0001;

extern "C" {
    fn socket(domain: i32, ty: i32, protocol: i32) -> i32;
    fn bind(sockfd: i32, addr: *const SockAddrQrtr, addrlen: u32) -> i32;
    fn sendto(
        sockfd: i32,
        buf: *const u8,
        len: usize,
        flags: i32,
        dest_addr: *const SockAddrQrtr,
        addrlen: u32,
    ) -> isize;
    fn recvfrom(
        sockfd: i32,
        buf: *mut u8,
        len: usize,
        flags: i32,
        src_addr: *mut SockAddrQrtr,
        addrlen: *mut u32,
    ) -> isize;
    fn poll(fds: *mut PollFd, nfds: usize, timeout_ms: i32) -> i32;
    fn close(fd: i32) -> i32;
}

/// Real Linux/Android `AF_QIPCRTR` datagram socket (`SOCK_DGRAM | SOCK_CLOEXEC`).
pub struct QrtrSocket {
    fd: RawFd,
}

impl QrtrSocket {
    pub fn open() -> Result<Self, QrtrError> {
        let fd = unsafe { socket(AF_QIPCRTR, SOCK_DGRAM_CLOEXEC, 0) };
        if fd < 0 {
            return Err(QrtrError::Io(io::Error::last_os_error()));
        }
        let local = SockAddrQrtr {
            sq_family: AF_QIPCRTR as u16,
            sq_node: QRTR_NODE_LOCAL,
            sq_port: 0,
        };
        let rc = unsafe { bind(fd, &local, std::mem::size_of::<SockAddrQrtr>() as u32) };
        if rc < 0 {
            let err = io::Error::last_os_error();
            unsafe { close(fd) };
            return Err(QrtrError::Io(err));
        }
        Ok(Self { fd })
    }
}

impl Drop for QrtrSocket {
    fn drop(&mut self) {
        if self.fd >= 0 {
            unsafe { close(self.fd) };
        }
    }
}

impl QrtrIo for QrtrSocket {
    fn send_to(&mut self, addr: QrtrAddr, payload: &[u8]) -> Result<usize, QrtrError> {
        let sa = SockAddrQrtr {
            sq_family: AF_QIPCRTR as u16,
            sq_node: addr.node,
            sq_port: addr.port,
        };
        let n = unsafe {
            sendto(
                self.fd,
                payload.as_ptr(),
                payload.len(),
                0,
                &sa,
                std::mem::size_of::<SockAddrQrtr>() as u32,
            )
        };
        if n < 0 {
            Err(QrtrError::Io(io::Error::last_os_error()))
        } else {
            Ok(n as usize)
        }
    }

    fn recv_from(
        &mut self,
        buf: &mut [u8],
        timeout: Duration,
    ) -> Result<(usize, QrtrAddr), QrtrError> {
        let timeout_ms = timeout.as_millis().min(i32::MAX as u128) as i32;
        let mut pfd = PollFd {
            fd: self.fd,
            events: POLLIN,
            revents: 0,
        };
        let prc = unsafe { poll(&mut pfd, 1, timeout_ms) };
        if prc < 0 {
            return Err(QrtrError::Io(io::Error::last_os_error()));
        }
        if prc == 0 {
            return Err(QrtrError::Timeout);
        }

        let mut sa = SockAddrQrtr {
            sq_family: 0,
            sq_node: 0,
            sq_port: 0,
        };
        let mut alen = std::mem::size_of::<SockAddrQrtr>() as u32;
        let n = unsafe {
            recvfrom(
                self.fd,
                buf.as_mut_ptr(),
                buf.len(),
                0,
                &mut sa,
                &mut alen,
            )
        };
        if n < 0 {
            Err(QrtrError::Io(io::Error::last_os_error()))
        } else {
            Ok((
                n as usize,
                QrtrAddr {
                    node: sa.sq_node,
                    port: sa.sq_port,
                },
            ))
        }
    }
}
