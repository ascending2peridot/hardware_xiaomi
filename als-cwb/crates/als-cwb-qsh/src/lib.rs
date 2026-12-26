// SPDX-License-Identifier: Apache-2.0
//! Native clean-room QSH/QMI transport over QRTR (`AF_QIPCRTR=42`).
//! Zero dependency on `libqsh`, `libsnsapi`, `libqmi_cci`, or `libprotobuf-cpp-lite`.

pub mod mock;
pub mod proto;
pub mod qmi;
pub mod qrtr;
pub mod transport;
