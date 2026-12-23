// SPDX-License-Identifier: Apache-2.0
//! Clean-room core algorithms, configuration, state machines, and persistence
//! for CitSensorService. Zero external crate dependencies, zero FFI.

pub mod als_pipeline;
pub mod calibrate_lut;
pub mod config;
pub mod cwb_tracker;
pub mod display_state;
pub mod hall;
pub mod json;
pub mod model_loader;
pub mod persistence;
pub mod rgb_parse;
pub mod white_mlp;
