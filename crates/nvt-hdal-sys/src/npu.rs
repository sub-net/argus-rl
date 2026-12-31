//! Cleanroom `/dev/nvt_ai_module0` (`kdrv_ai.ko`) NPU ioctl ABI and `.nvtm` v1 constants.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` kernel ABI specifications
//! (`abi-spec/13-kdrv-ai-npu.md`).

use core::ffi::CStr;
use core::mem::{offset_of, size_of};

/// Kernel character device path for the Novatek CNN/NPU accelerator (`13` §1). `[V]`
pub const NVT_AI_MODULE0_DEV_PATH: &CStr = c"/dev/nvt_ai_module0";

/// Userspace `engine` selectors mapped by `nvt_ai_drv_ioctl` (`13` §1). `[V]`
pub const AI_ENGINE_CNN0: u32 = 0; // 0xd001 (primary CNN accelerator)
pub const AI_ENGINE_NUE: u32 = 1; // 0xd002 (neural utility engine)
pub const AI_ENGINE_NUE2: u32 = 2; // 0xd003 (image preprocessor)
pub const AI_ENGINE_CNN1: u32 = 3; // 0xd004 (absent on single-CNN NA51089)

/// `AiModeInfo::mode` execution modes (`13` §3.2). `[V]`
pub const KDRV_AI_MODE_APP: u32 = 0;
pub const KDRV_AI_MODE_LL: u32 = 1;
pub const KDRV_AI_MODE_FC: u32 = 2;
pub const KDRV_AI_MODE_PREPROC: u32 = 3;

/// Maximum valid `net_id` slot in `AiMapMem` (`0..=127`; `13` §3.1). `[V]`
pub const AI_MAX_NET_ID: u32 = 127;

// ---------------------------------------------------------------------------
// `/dev/nvt_ai_module0` ioctl command constants (`'M'` = 0x4d; `13` §2) `[V]`
//
// NOTE: Every `_IOC` encodes size = 4 (`0xc004_4d__`) while the kernel dispatcher
// copies the exact struct size documented below. Cast via `cmd as libc::Ioctl`.
// ---------------------------------------------------------------------------

/// `AI_IOC_OPEN` (4 B `{ engine: u32 }`): `kdrv_ai_open(0, dev_id)`. `[V]`
pub const AI_IOC_OPEN: u32 = 0xc004_4d07;
/// `AI_IOC_CLOSE` (4 B `{ engine: u32 }`): `kdrv_ai_close(0, dev_id)`. `[V]`
pub const AI_IOC_CLOSE: u32 = 0xc004_4d08;
/// `AI_IOC_SET_MODE` (12 B `AiModeInfo`): `kdrv_ai_set(dev_id << 8, 1, &mode)`. `[V]`
pub const AI_IOC_SET_MODE: u32 = 0xc004_4d0a;
/// `AI_IOC_SET_LL` (16 B `AiLlInfo`): translate `ll_head` uva->kva and stage LL head. `[V]`
pub const AI_IOC_SET_LL: u32 = 0xc004_4d0c;
/// `AI_IOC_TRIGGER` (20 B `AiTrigInfo`): `kdrv_ai_trigger(dev_id << 8, &trig, 0, 0)`. `[V]`
pub const AI_IOC_TRIGGER: u32 = 0xc004_4d10;
/// `AI_IOC_WAITDONE` (20 B `AiTrigInfo`): wait for async trigger (`nonblock = 1`). `[V]`
pub const AI_IOC_WAITDONE: u32 = 0xc004_4d11;
/// `AI_IOC_RESET` (20 B `AiTrigInfo`): `kdrv_ai_reset(dev_id << 8, &trig)`. `[V]`
pub const AI_IOC_RESET: u32 = 0xc004_4d12;
/// `AI_IOC_SET_MAP_ADDR` (20 B `AiMapMem`): register VA/PA arena mapping for `net_id`. `[V]`
pub const AI_IOC_SET_MAP_ADDR: u32 = 0xc004_4d13;
/// `AI_IOC_ENG_INIT` (0 B): `nue_init() + cnn_init() + nue2_init()`. `[V]`
pub const AI_IOC_ENG_INIT: u32 = 0xc004_4d15;
/// `AI_IOC_ENG_UNINIT` (0 B): `nue_uninit() + cnn_uninit() + nue2_uninit()`. `[V]`
pub const AI_IOC_ENG_UNINIT: u32 = 0xc004_4d16;

// ---------------------------------------------------------------------------
// Verified `#[repr(C)]` wire structs (`13` §3, little-endian ILP32) `[V]`
// ---------------------------------------------------------------------------

/// 20-byte (`0x14`) DMA arena VA/PA registration for `AI_IOC_SET_MAP_ADDR` (`0xc004_4d13`). `[V]`
///
/// All four address fields (`user_pa`, `user_va`, `kernel_pa`, `kernel_va`) must be non-zero.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AiMapMem {
    pub user_pa: u32,
    pub user_va: u32,
    pub kernel_pa: u32,
    pub kernel_va: u32,
    pub net_id: u32,
}

/// 12-byte (`0x0c`) execution mode record for `AI_IOC_SET_MODE` (`0xc004_4d0a`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AiModeInfo {
    pub mode: u32,
    pub engine: u32,
    pub net_id: u32,
}

/// 16-byte (`0x10`) linked-list staging record for `AI_IOC_SET_LL` (`0xc004_4d0c`). `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AiLlInfo {
    /// Userspace VA of `AiLlHead` inside the mapped DMA arena (`>= AiMapMem::user_va`).
    pub ll_head_user_va: u32,
    pub num_heads: u32,
    pub engine: u32,
    pub net_id: u32,
}

/// 16-byte (`0x10`) in-arena linked-list head read by `kdrv_ai` during `AI_IOC_SET_LL`. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AiLlHead {
    /// Execution mode (`KDRV_AI_MODE_LL = 1`).
    pub mode: u32,
    /// Kernel virtual address of the compiled CNN LL program (`arena_kernel_va + program_offset`).
    pub parm_addr_kva: u32,
    /// Byte length of the compiled CNN LL program.
    pub parm_size: u32,
    /// Hardware engine (`AI_ENGINE_CNN0 = 0`).
    pub engine: u32,
}

/// 20-byte (`0x14`) trigger/wait/reset payload for `AI_IOC_{TRIGGER,WAITDONE,RESET}`. `[V]`
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AiTrigInfo {
    /// `0` = blocking synchronous wait; `1` = async (follow with `AI_IOC_WAITDONE`).
    pub nonblock: u32,
    pub timeout_ms: u32,
    /// `0` = normal `cnn_ll_start()` (recommended); `1` = `cnn_ll_isr_start()`.
    pub isr_trig: u32,
    pub engine: u32,
    pub net_id: u32,
}

// ---------------------------------------------------------------------------
// Open `.nvtm` v1 binary model container constants (`13` §5) `[I]`
// ---------------------------------------------------------------------------

pub const NVTM_MAGIC: [u8; 4] = *b"NVTM";
pub const NVTM_VERSION_1: u32 = 1;
pub const NVTM_HEADER_SIZE: usize = 32;
pub const NVTM_TENSOR_DESC_SIZE: usize = 48;

pub const NVTM_TENSOR_FLAG_INPUT: u8 = 1 << 0;
pub const NVTM_TENSOR_FLAG_SIGNED: u8 = 1 << 1;
pub const NVTM_TENSOR_FLAG_PLANAR_RGB_U8: u8 = 1 << 2;
pub const NVTM_TENSOR_FLAG_PLANAR_YUV_I8: u8 = 1 << 3;

/// Bit 31 set in a relocation entry denotes a 64-bit jump patch `+= (arena_pa as u64) << 8`.
pub const NVTM_RELOC_JUMP_BIT: u32 = 0x8000_0000;

// ---------------------------------------------------------------------------
// Compile-time size & field-offset assertions (`13` §3 `[V]`)
// ---------------------------------------------------------------------------

const _: () = {
    assert!(size_of::<AiMapMem>() == 0x14);
    assert!(offset_of!(AiMapMem, user_pa) == 0x00);
    assert!(offset_of!(AiMapMem, user_va) == 0x04);
    assert!(offset_of!(AiMapMem, kernel_pa) == 0x08);
    assert!(offset_of!(AiMapMem, kernel_va) == 0x0c);
    assert!(offset_of!(AiMapMem, net_id) == 0x10);

    assert!(size_of::<AiModeInfo>() == 0x0c);
    assert!(offset_of!(AiModeInfo, mode) == 0x00);
    assert!(offset_of!(AiModeInfo, engine) == 0x04);
    assert!(offset_of!(AiModeInfo, net_id) == 0x08);

    assert!(size_of::<AiLlInfo>() == 0x10);
    assert!(offset_of!(AiLlInfo, ll_head_user_va) == 0x00);
    assert!(offset_of!(AiLlInfo, num_heads) == 0x04);
    assert!(offset_of!(AiLlInfo, engine) == 0x08);
    assert!(offset_of!(AiLlInfo, net_id) == 0x0c);

    assert!(size_of::<AiLlHead>() == 0x10);
    assert!(offset_of!(AiLlHead, mode) == 0x00);
    assert!(offset_of!(AiLlHead, parm_addr_kva) == 0x04);
    assert!(offset_of!(AiLlHead, parm_size) == 0x08);
    assert!(offset_of!(AiLlHead, engine) == 0x0c);

    assert!(size_of::<AiTrigInfo>() == 0x14);
    assert!(offset_of!(AiTrigInfo, nonblock) == 0x00);
    assert!(offset_of!(AiTrigInfo, timeout_ms) == 0x04);
    assert!(offset_of!(AiTrigInfo, isr_trig) == 0x08);
    assert!(offset_of!(AiTrigInfo, engine) == 0x0c);
    assert!(offset_of!(AiTrigInfo, net_id) == 0x10);
};
