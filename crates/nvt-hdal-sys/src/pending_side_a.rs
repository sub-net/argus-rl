//! Residual optional ABI items not required by Milestone 1 / Milestone 2.
//!
//! All Milestone 1 & Milestone 2 HDAL items (Q1–Q4) have been verified `[V]` in
//! `abi-spec/{04,05,06,07,09,10,11}` and promoted into `crate::types` / `crate::loader`:
//! - Flashed FDT 128 MiB media budget + DRAM mode (`out_func = 0`, `in_func = 0`, uncompressed
//!   `RAW12` `0x410c_0000` on default `SIE1`; `RAW12_NRX` requires `SIE2` remap) due to NA51089
//!   2688 px max direct-stripe width (`06` §1, `09` §1/1.1/1.2)
//! - `IPC_56064M8MP` MIPI-CSI pinmux (`serial_if_pinmux = 0xf01`, `cmd_if_pinmux = 0x01`,
//!   `sensor_pinmux = 0x220`, `pin_map = [0, 1, 2, 3, -1, -1, -1, -1]`) (`06` §1, `09` §2)
//! - `/usr/lib/libhdal.so` (no `DT_SONAME`) + cache coherency rules (`04` §4/6)
//! - `REQUEST_IFRAME` two-step `set(15)` + `start()` and synchronous `TRIG_SNAPSHOT` (`id 16`)
//!   with `source_output = 1` + pool `0x64` (`05` §4)
//! - `HD_ERR_TIMEDOUT = -15`, `HD_VIDEOPROC_CTRL_FUNC_3DNR = 0x0001_0000`, 1-arg `hd_*_unbind`
//!   (`06` §2, `07` §1/6, `11` §2.3/4.2)

/// Invalid-block sentinel check note for `hd_common_mem_get_block`.
/// `crate::types::is_invalid_vb_blk` rejects `0` and `0xffff_f000..=0xffff_ffff` (`-4095..=-1`)
/// while accepting valid 32-bit ARMv7 kernel VA block handles (`0xc000_0000..0xf000_0000`).
pub const _SIDE_A_NOTE_VB_INVALID_BLK: () = ();
