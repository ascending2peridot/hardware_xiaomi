// SPDX-License-Identifier: Apache-2.0
//! Deterministic mock QRTR transport for host/CI replay testing.

use crate::qrtr::{QrtrAddr, QrtrError, QrtrIo};
use std::collections::VecDeque;
use std::time::Duration;

#[derive(Debug)]
pub struct MockQrtr {
    pub tx_log: Vec<(QrtrAddr, Vec<u8>)>,
    pub rx_queue: VecDeque<Result<(QrtrAddr, Vec<u8>), QrtrError>>,
}

impl Default for MockQrtr {
    fn default() -> Self {
        Self {
            tx_log: Vec::new(),
            rx_queue: VecDeque::new(),
        }
    }
}

impl MockQrtr {
    pub fn push_rx(&mut self, src: QrtrAddr, bytes: Vec<u8>) {
        self.rx_queue.push_back(Ok((src, bytes)));
    }

    pub fn push_err(&mut self, err: QrtrError) {
        self.rx_queue.push_back(Err(err));
    }
}

impl QrtrIo for MockQrtr {
    fn send_to(&mut self, addr: QrtrAddr, payload: &[u8]) -> Result<usize, QrtrError> {
        self.tx_log.push((addr, payload.to_vec()));
        Ok(payload.len())
    }

    fn recv_from(
        &mut self,
        buf: &mut [u8],
        _timeout: Duration,
    ) -> Result<(usize, QrtrAddr), QrtrError> {
        match self.rx_queue.pop_front() {
            Some(Ok((src, data))) => {
                let n = data.len().min(buf.len());
                buf[..n].copy_from_slice(&data[..n]);
                Ok((n, src))
            }
            Some(Err(e)) => Err(e),
            None => Err(QrtrError::Timeout),
        }
    }
}
