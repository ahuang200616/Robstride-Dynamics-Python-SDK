//! Core RobStride CAN driver and arm controller.

pub mod arm;
pub mod bus;
pub mod cli;
pub mod config;
pub mod error;
pub mod model;
pub mod motor;
pub mod protocol;

#[cfg(feature = "python")]
mod python;

pub use error::{Error, Result};
