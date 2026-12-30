//! Cleanroom Novatek HDAL FFI definitions and runtime `libhdal.so` loader.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` ABI specifications.

pub mod audio;
pub mod loader;
pub mod md;
pub mod pending_side_a;
pub mod types;

pub use audio::*;
pub use loader::{HdalApi, HdalLoadError};
pub use types::*;
