//! Cleanroom Novatek NA51089 / NT98566 CNN/NPU runtime (`/dev/nvt_ai_module0`),
//! `.nvtm` v1 binary model container loader, NV12 preprocessor, and pure-Rust YOLOv8 DFL+NMS decoder.
//!
//! Derived strictly from cleanroom `IPC_56064M8MP` kernel ABI specifications
//! (`abi-spec/13-kdrv-ai-npu.md`, `04-nvtmpp-ioctl.md`, `10-motion-detect-md.md`).
//! Pure `std` + `libc` only; zero external crates.

use core::fmt;
use core::ptr;
use core::slice;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use nvt_hdal_sys::{
    AI_ENGINE_CNN0, AI_IOC_CLOSE, AI_IOC_ENG_INIT, AI_IOC_ENG_UNINIT, AI_IOC_OPEN, AI_IOC_SET_LL,
    AI_IOC_SET_MAP_ADDR, AI_IOC_SET_MODE, AI_IOC_TRIGGER, AiLlHead, AiLlInfo, AiMapMem, AiModeInfo,
    AiTrigInfo, KDRV_AI_MODE_LL, NVTM_HEADER_SIZE, NVTM_MAGIC, NVTM_RELOC_JUMP_BIT,
    NVTM_TENSOR_DESC_SIZE, NVTM_TENSOR_FLAG_INPUT, NVTM_TENSOR_FLAG_PLANAR_RGB_U8,
    NVTM_TENSOR_FLAG_PLANAR_YUV_I8, NVTM_TENSOR_FLAG_SIGNED, NVTM_VERSION_1,
};

/// Upper safety bound on `.nvtm` v1 CMA arena allocations (64 MiB).
pub const NVTM_MAX_ARENA_SIZE: usize = 64 * 1024 * 1024;
/// Upper safety bound on `.nvtm` tensor descriptor count.
pub const NVTM_MAX_TENSORS: usize = 256;
/// Upper safety bound on `.nvtm` blob count.
pub const NVTM_MAX_BLOBS: usize = 4096;
/// Upper safety bound on `.nvtm` relocation count.
pub const NVTM_MAX_RELOCATIONS: usize = 1_048_576;

/// Default synchronous trigger timeout in milliseconds (`13` §3.4).
pub const DEFAULT_NPU_TIMEOUT_MS: u32 = 1000;

/// Structured error returned by `.nvtm` parsing, NPU execution, and post-processing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NpuError {
    /// `.nvtm` container failed magic/version/bounds/consistency validation.
    InvalidModel(&'static str),
    /// Invalid runtime input buffer or dimensions.
    InvalidInput(&'static str),
    /// Kernel ioctl or device operation failed with raw status/errno.
    Driver { op: &'static str, code: i32 },
    /// Live hardware transport is unsupported on this target architecture.
    UnsupportedTarget,
}

impl fmt::Display for NpuError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidModel(msg) => write!(f, "invalid .nvtm model: {msg}"),
            Self::InvalidInput(msg) => write!(f, "invalid NPU input: {msg}"),
            Self::Driver { op, code } => write!(f, "NPU driver error in {op}: {code}"),
            Self::UnsupportedTarget => write!(f, "live NPU transport unsupported on this target"),
        }
    }
}

impl std::error::Error for NpuError {}

pub type NpuResult<T> = std::result::Result<T, NpuError>;

// ---------------------------------------------------------------------------
// Strict, zero-unsafe `.nvtm` v1 container parser (`13` §5)
// ---------------------------------------------------------------------------

/// Input pixel encoding expected by an `.nvtm` model's input tensor (`13` §5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NvtmInputFormat {
    /// Planar `R, G, B` `u8` (`flags` bit 2).
    PlanarRgbU8,
    /// Planar BT.601 `Y - 128, U - 128, V - 128` `i8` (`flags` bit 3).
    PlanarYuvI8,
    /// Raw untagged bytes (caller supplies exact tensor byte layout).
    Raw,
}

/// Parsed `.nvtm` v1 tensor descriptor (48 B on disk; `13` §5).
#[derive(Debug, Clone, PartialEq)]
pub struct NvtmTensor {
    pub name: String,
    pub arena_offset: u32,
    pub c: u16,
    pub h: u16,
    pub w: u16,
    pub elem_bytes: u8,
    pub flags: u8,
    pub scale: f32,
}

impl NvtmTensor {
    #[inline]
    pub fn is_input(&self) -> bool {
        (self.flags & NVTM_TENSOR_FLAG_INPUT) != 0
    }

    #[inline]
    pub fn is_signed(&self) -> bool {
        (self.flags & NVTM_TENSOR_FLAG_SIGNED) != 0
    }

    #[inline]
    pub fn input_format(&self) -> NvtmInputFormat {
        if (self.flags & NVTM_TENSOR_FLAG_PLANAR_RGB_U8) != 0 {
            NvtmInputFormat::PlanarRgbU8
        } else if (self.flags & NVTM_TENSOR_FLAG_PLANAR_YUV_I8) != 0 {
            NvtmInputFormat::PlanarYuvI8
        } else {
            NvtmInputFormat::Raw
        }
    }

    #[inline]
    pub fn element_count(&self) -> usize {
        usize::from(self.c) * usize::from(self.h) * usize::from(self.w)
    }

    #[inline]
    pub fn byte_len(&self) -> usize {
        self.element_count() * usize::from(self.elem_bytes)
    }
}

/// Parsed `.nvtm` v1 binary blob to copy into the CMA arena at `arena_offset`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NvtmBlob {
    pub arena_offset: u32,
    pub data: Vec<u8>,
}

/// Parsed `.nvtm` v1 physical-address relocation entry (`13` §5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NvtmReloc {
    /// Byte offset inside the DMA arena (`bit 31` stripped).
    pub offset: u32,
    /// `false` -> patch `u32 += arena_pa`; `true` -> patch `u64 += (arena_pa as u64) << 8`.
    pub is_jump: bool,
}

/// Validated `.nvtm` v1 model ready to load onto an [`NpuEngine`].
#[derive(Debug, Clone, PartialEq)]
pub struct NvtmModel {
    arena_size: u32,
    program_offset: u32,
    program_size: u32,
    tensors: Vec<NvtmTensor>,
    blobs: Vec<NvtmBlob>,
    relocations: Vec<NvtmReloc>,
    input_index: usize,
}

impl NvtmModel {
    /// Strictly parses and validates an `.nvtm` v1 binary image with zero `unsafe`.
    pub fn parse(bytes: &[u8]) -> NpuResult<Self> {
        if bytes.len() < NVTM_HEADER_SIZE {
            return Err(NpuError::InvalidModel("file shorter than 32-byte header"));
        }
        if bytes[0..4] != NVTM_MAGIC {
            return Err(NpuError::InvalidModel("bad magic (expected 'NVTM')"));
        }
        let version = read_u32_le(bytes, 4)?;
        if version != NVTM_VERSION_1 {
            return Err(NpuError::InvalidModel("unsupported .nvtm version"));
        }
        let arena_size = read_u32_le(bytes, 8)?;
        let program_offset = read_u32_le(bytes, 12)?;
        let program_size = read_u32_le(bytes, 16)?;
        let num_tensors = read_u32_le(bytes, 20)? as usize;
        let num_blobs = read_u32_le(bytes, 24)? as usize;
        let num_relocations = read_u32_le(bytes, 28)? as usize;

        if arena_size == 0 || (arena_size as usize) > NVTM_MAX_ARENA_SIZE {
            return Err(NpuError::InvalidModel("arena_size out of bounds"));
        }
        if program_size == 0 {
            return Err(NpuError::InvalidModel("program_size must be non-zero"));
        }
        let prog_end = program_offset
            .checked_add(program_size)
            .ok_or(NpuError::InvalidModel("program range overflow"))?;
        if prog_end > arena_size {
            return Err(NpuError::InvalidModel("program exceeds arena_size"));
        }
        if num_tensors == 0 || num_tensors > NVTM_MAX_TENSORS {
            return Err(NpuError::InvalidModel("num_tensors out of bounds"));
        }
        if num_blobs > NVTM_MAX_BLOBS {
            return Err(NpuError::InvalidModel("num_blobs out of bounds"));
        }
        if num_relocations > NVTM_MAX_RELOCATIONS {
            return Err(NpuError::InvalidModel("num_relocations out of bounds"));
        }

        let mut cursor = NVTM_HEADER_SIZE;
        let tensors_bytes = num_tensors
            .checked_mul(NVTM_TENSOR_DESC_SIZE)
            .ok_or(NpuError::InvalidModel("tensor table size overflow"))?;
        if cursor
            .checked_add(tensors_bytes)
            .is_none_or(|end| end > bytes.len())
        {
            return Err(NpuError::InvalidModel("truncated tensor descriptor table"));
        }

        let mut tensors = Vec::with_capacity(num_tensors);
        let mut input_index: Option<usize> = None;
        let mut output_count = 0usize;

        for idx in 0..num_tensors {
            let base = cursor + idx * NVTM_TENSOR_DESC_SIZE;
            let raw_name = &bytes[base..base + 32];
            let nul_pos = raw_name.iter().position(|&b| b == 0).unwrap_or(32);
            let name = String::from_utf8(raw_name[..nul_pos].to_vec())
                .map_err(|_| NpuError::InvalidModel("non-UTF-8 tensor name"))?;
            let arena_offset = read_u32_le(bytes, base + 32)?;
            let c = read_u16_le(bytes, base + 36)?;
            let h = read_u16_le(bytes, base + 38)?;
            let w = read_u16_le(bytes, base + 40)?;
            let elem_bytes = bytes[base + 42];
            let flags = bytes[base + 43];
            let scale = f32::from_le_bytes([
                bytes[base + 44],
                bytes[base + 45],
                bytes[base + 46],
                bytes[base + 47],
            ]);

            if c == 0 || h == 0 || w == 0 {
                return Err(NpuError::InvalidModel("tensor dimension must be non-zero"));
            }
            if !matches!(elem_bytes, 1 | 2 | 4) {
                return Err(NpuError::InvalidModel(
                    "tensor elem_bytes must be 1, 2, or 4",
                ));
            }
            if !scale.is_finite() || scale <= 0.0 {
                return Err(NpuError::InvalidModel(
                    "tensor scale must be finite and > 0",
                ));
            }
            let byte_len = usize::from(c)
                .checked_mul(usize::from(h))
                .and_then(|v| v.checked_mul(usize::from(w)))
                .and_then(|v| v.checked_mul(usize::from(elem_bytes)))
                .ok_or(NpuError::InvalidModel("tensor byte length overflow"))?;
            let end = (arena_offset as usize)
                .checked_add(byte_len)
                .ok_or(NpuError::InvalidModel("tensor arena range overflow"))?;
            if end > arena_size as usize {
                return Err(NpuError::InvalidModel("tensor exceeds arena_size"));
            }

            let t = NvtmTensor {
                name,
                arena_offset,
                c,
                h,
                w,
                elem_bytes,
                flags,
                scale,
            };
            if t.is_input() {
                if input_index.is_none() {
                    input_index = Some(idx);
                }
            } else {
                output_count += 1;
            }
            tensors.push(t);
        }
        cursor += tensors_bytes;

        let input_index = input_index.ok_or(NpuError::InvalidModel("missing input tensor"))?;
        if output_count == 0 {
            return Err(NpuError::InvalidModel("missing output tensor"));
        }

        let mut blobs = Vec::with_capacity(num_blobs);
        for _ in 0..num_blobs {
            if cursor.checked_add(8).is_none_or(|end| end > bytes.len()) {
                return Err(NpuError::InvalidModel("truncated blob header"));
            }
            let arena_offset = read_u32_le(bytes, cursor)?;
            let size = read_u32_le(bytes, cursor + 4)?;
            cursor += 8;

            let size_usize = size as usize;
            let padded_size = (size_usize.checked_add(3))
                .ok_or(NpuError::InvalidModel("blob size overflow"))?
                & !3;
            if cursor
                .checked_add(padded_size)
                .is_none_or(|end| end > bytes.len())
            {
                return Err(NpuError::InvalidModel("truncated blob payload"));
            }
            let arena_end = (arena_offset as usize)
                .checked_add(size_usize)
                .ok_or(NpuError::InvalidModel("blob arena range overflow"))?;
            if arena_end > arena_size as usize {
                return Err(NpuError::InvalidModel("blob exceeds arena_size"));
            }
            blobs.push(NvtmBlob {
                arena_offset,
                data: bytes[cursor..cursor + size_usize].to_vec(),
            });
            cursor += padded_size;
        }

        let reloc_bytes = num_relocations
            .checked_mul(4)
            .ok_or(NpuError::InvalidModel("relocation table size overflow"))?;
        if cursor
            .checked_add(reloc_bytes)
            .is_none_or(|end| end > bytes.len())
        {
            return Err(NpuError::InvalidModel("truncated relocation table"));
        }

        let mut relocations = Vec::with_capacity(num_relocations);
        for idx in 0..num_relocations {
            let entry = read_u32_le(bytes, cursor + idx * 4)?;
            let is_jump = (entry & NVTM_RELOC_JUMP_BIT) != 0;
            let offset = entry & !NVTM_RELOC_JUMP_BIT;
            let patch_width = if is_jump { 8usize } else { 4usize };
            let end = (offset as usize)
                .checked_add(patch_width)
                .ok_or(NpuError::InvalidModel("relocation offset overflow"))?;
            if end > arena_size as usize {
                return Err(NpuError::InvalidModel("relocation exceeds arena_size"));
            }
            relocations.push(NvtmReloc { offset, is_jump });
        }

        Ok(Self {
            arena_size,
            program_offset,
            program_size,
            tensors,
            blobs,
            relocations,
            input_index,
        })
    }

    #[inline]
    pub fn arena_size(&self) -> u32 {
        self.arena_size
    }

    #[inline]
    pub fn program_offset(&self) -> u32 {
        self.program_offset
    }

    #[inline]
    pub fn program_size(&self) -> u32 {
        self.program_size
    }

    #[inline]
    pub fn input_tensor(&self) -> &NvtmTensor {
        &self.tensors[self.input_index]
    }

    #[inline]
    pub fn tensors(&self) -> &[NvtmTensor] {
        &self.tensors
    }

    pub fn output_tensors(&self) -> Vec<&NvtmTensor> {
        self.tensors.iter().filter(|t| !t.is_input()).collect()
    }

    #[inline]
    pub fn blobs(&self) -> &[NvtmBlob] {
        &self.blobs
    }

    #[inline]
    pub fn relocations(&self) -> &[NvtmReloc] {
        &self.relocations
    }

    /// Drops weight/program blobs and relocation tables once copied into the CMA arena,
    /// freeing several MiB of duplicate userspace heap RAM while retaining tensor metadata.
    pub fn release_load_buffers(&mut self) {
        self.blobs = Vec::new();
        self.relocations = Vec::new();
    }
}

#[inline]
fn trim_glibc_heap() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        unsafe extern "C" {
            fn malloc_trim(pad: libc::size_t) -> libc::c_int;
        }
        // SAFETY: `malloc_trim(0)` is a thread-safe glibc hint to return freed heap pages to OS.
        unsafe {
            let _ = malloc_trim(0);
        }
    }
}

/// Applies `.nvtm` v1 physical-address relocations in place onto an arena buffer (`13` §5).
pub fn apply_nvtm_relocations(
    arena: &mut [u8],
    arena_pa: u32,
    relocs: &[NvtmReloc],
) -> NpuResult<()> {
    for reloc in relocs {
        let off = reloc.offset as usize;
        if reloc.is_jump {
            if off + 8 > arena.len() {
                return Err(NpuError::InvalidModel("jump relocation out of bounds"));
            }
            let cur = u64::from_le_bytes(arena[off..off + 8].try_into().unwrap());
            let patched = cur.wrapping_add(u64::from(arena_pa) << 8);
            arena[off..off + 8].copy_from_slice(&patched.to_le_bytes());
        } else {
            if off + 4 > arena.len() {
                return Err(NpuError::InvalidModel("address relocation out of bounds"));
            }
            let cur = u32::from_le_bytes(arena[off..off + 4].try_into().unwrap());
            let patched = cur.wrapping_add(arena_pa);
            arena[off..off + 4].copy_from_slice(&patched.to_le_bytes());
        }
    }
    Ok(())
}

#[inline]
fn read_u16_le(buf: &[u8], off: usize) -> NpuResult<u16> {
    let slice = buf
        .get(off..off + 2)
        .ok_or(NpuError::InvalidModel("unexpected EOF reading u16"))?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

#[inline]
fn read_u32_le(buf: &[u8], off: usize) -> NpuResult<u32> {
    let slice = buf
        .get(off..off + 4)
        .ok_or(NpuError::InvalidModel("unexpected EOF reading u32"))?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

// ---------------------------------------------------------------------------
// NV12 -> Planar RGB u8 / YUV i8 letterbox preprocessor (pure Rust, zero alloc)
// ---------------------------------------------------------------------------

/// Aspect-preserving letterbox mapping between source camera NV12 dimensions and model input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LetterboxTransform {
    pub src_w: u32,
    pub src_h: u32,
    pub dst_w: u32,
    pub dst_h: u32,
    pub scale: f32,
    pub pad_x: u32,
    pub pad_y: u32,
    pub scaled_w: u32,
    pub scaled_h: u32,
}

impl LetterboxTransform {
    pub fn compute(src_w: u32, src_h: u32, dst_w: u32, dst_h: u32) -> NpuResult<Self> {
        if src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0 {
            return Err(NpuError::InvalidInput("zero image dimension"));
        }
        let scale = (dst_w as f32 / src_w as f32).min(dst_h as f32 / src_h as f32);
        let scaled_w = ((src_w as f32 * scale).round() as u32).clamp(1, dst_w);
        let scaled_h = ((src_h as f32 * scale).round() as u32).clamp(1, dst_h);
        let pad_x = (dst_w - scaled_w) / 2;
        let pad_y = (dst_h - scaled_h) / 2;
        Ok(Self {
            src_w,
            src_h,
            dst_w,
            dst_h,
            scale,
            pad_x,
            pad_y,
            scaled_w,
            scaled_h,
        })
    }

    /// Maps a model-space pixel box `[x1, y1, x2, y2]` back to normalized `[0.0..=1.0]` source
    /// image coordinates.
    #[inline]
    pub fn unmap_box_normalized(&self, x1: f32, y1: f32, x2: f32, y2: f32) -> [f32; 4] {
        let px = self.pad_x as f32;
        let py = self.pad_y as f32;
        let inv_w = 1.0 / (self.src_w as f32 * self.scale);
        let inv_h = 1.0 / (self.src_h as f32 * self.scale);
        let nx1 = ((x1 - px) * inv_w).clamp(0.0, 1.0);
        let ny1 = ((y1 - py) * inv_h).clamp(0.0, 1.0);
        let nx2 = ((x2 - px) * inv_w).clamp(0.0, 1.0);
        let ny2 = ((y2 - py) * inv_h).clamp(0.0, 1.0);
        [nx1, ny1, nx2, ny2]
    }
}

/// Converts a semi-planar NV12 frame into letterboxed planar `R, G, B` `u8` (`3 × dst_h × dst_w`)
/// using BT.601 fixed-point math (`13` §4).
#[allow(clippy::too_many_arguments)]
pub fn nv12_to_planar_rgb_u8(
    y_plane: &[u8],
    uv_plane: &[u8],
    src_w: u32,
    src_h: u32,
    y_stride: u32,
    uv_stride: u32,
    dst_w: u32,
    dst_h: u32,
    dst_rgb: &mut [u8],
) -> NpuResult<LetterboxTransform> {
    let tf = validate_nv12_and_dst(
        y_plane, uv_plane, src_w, src_h, y_stride, uv_stride, dst_w, dst_h, dst_rgb,
    )?;
    let plane_len = (dst_w as usize) * (dst_h as usize);
    // Neutral grey letterbox border (114 = YOLOv8 convention).
    dst_rgb[..3 * plane_len].fill(114);

    let (r_plane, gb) = dst_rgb[..3 * plane_len].split_at_mut(plane_len);
    let (g_plane, b_plane) = gb.split_at_mut(plane_len);

    let y_s = y_stride as usize;
    let uv_s = uv_stride as usize;
    let dw = dst_w as usize;
    let pad_x = tf.pad_x as usize;
    let pad_y = tf.pad_y as usize;

    if tf.scaled_w == src_w && tf.scaled_h == src_h {
        // 1:1 zero-division fast path (e.g. 640x360 -> 640x384 letterbox).
        let sw = src_w as usize;
        let sh = src_h as usize;
        for y in 0..sh {
            let out_row = (pad_y + y) * dw + pad_x;
            let y_row = &y_plane[y * y_s..y * y_s + sw];
            let uv_row = &uv_plane[(y >> 1) * uv_s..(y >> 1) * uv_s + sw];
            let r_row = &mut r_plane[out_row..out_row + sw];
            let g_row = &mut g_plane[out_row..out_row + sw];
            let b_row = &mut b_plane[out_row..out_row + sw];
            let mut x = 0usize;
            while x + 1 < sw {
                let u_val = i32::from(uv_row[x]) - 128;
                let v_val = i32::from(uv_row[x + 1]) - 128;
                let r_add = (359 * v_val) >> 8;
                let g_sub = (88 * u_val + 183 * v_val) >> 8;
                let b_add = (454 * u_val) >> 8;

                let y0 = i32::from(y_row[x]);
                r_row[x] = (y0 + r_add).clamp(0, 255) as u8;
                g_row[x] = (y0 - g_sub).clamp(0, 255) as u8;
                b_row[x] = (y0 + b_add).clamp(0, 255) as u8;

                let y1 = i32::from(y_row[x + 1]);
                r_row[x + 1] = (y1 + r_add).clamp(0, 255) as u8;
                g_row[x + 1] = (y1 - g_sub).clamp(0, 255) as u8;
                b_row[x + 1] = (y1 + b_add).clamp(0, 255) as u8;
                x += 2;
            }
        }
        return Ok(tf);
    }

    // General scaled path using 16.16 fixed-point stepping (zero u64 software division).
    let step_x = ((src_w as u64) << 16) / u64::from(tf.scaled_w);
    let step_y = ((src_h as u64) << 16) / u64::from(tf.scaled_h);
    let max_sx = (src_w - 1) as usize;
    let max_sy = (src_h - 1) as usize;
    let mut acc_y = 0u64;
    for dy in 0..tf.scaled_h {
        let sy = ((acc_y >> 16) as usize).min(max_sy);
        acc_y += step_y;
        let out_row = (pad_y + dy as usize) * dw + pad_x;
        let y_row = sy * y_s;
        let uv_row = (sy >> 1) * uv_s;
        let mut acc_x = 0u64;
        for dx in 0..tf.scaled_w {
            let sx = ((acc_x >> 16) as usize).min(max_sx);
            acc_x += step_x;
            let y_val = i32::from(y_plane[y_row + sx]);
            let uv_idx = uv_row + (sx & !1);
            let u_val = i32::from(uv_plane[uv_idx]) - 128;
            let v_val = i32::from(uv_plane[uv_idx + 1]) - 128;

            // BT.601 full-range fixed-point conversion.
            let r = (y_val + ((359 * v_val) >> 8)).clamp(0, 255) as u8;
            let g = (y_val - ((88 * u_val + 183 * v_val) >> 8)).clamp(0, 255) as u8;
            let b = (y_val + ((454 * u_val) >> 8)).clamp(0, 255) as u8;

            let idx = out_row + dx as usize;
            r_plane[idx] = r;
            g_plane[idx] = g;
            b_plane[idx] = b;
        }
    }
    Ok(tf)
}

/// Converts a semi-planar NV12 frame into letterboxed planar `Y - 128, U - 128, V - 128` `i8`
/// (`3 × dst_h × dst_w`, `13` §4–§5).
#[allow(clippy::too_many_arguments)]
pub fn nv12_to_planar_yuv_i8(
    y_plane: &[u8],
    uv_plane: &[u8],
    src_w: u32,
    src_h: u32,
    y_stride: u32,
    uv_stride: u32,
    dst_w: u32,
    dst_h: u32,
    dst_yuv: &mut [u8],
) -> NpuResult<LetterboxTransform> {
    let tf = validate_nv12_and_dst(
        y_plane, uv_plane, src_w, src_h, y_stride, uv_stride, dst_w, dst_h, dst_yuv,
    )?;
    let plane_len = (dst_w as usize) * (dst_h as usize);
    // Neutral grey in centered i8 YUV space (`Y=114 -> -14`, `U=128 -> 0`, `V=128 -> 0`).
    dst_yuv[..plane_len].fill((-14i8) as u8);
    dst_yuv[plane_len..3 * plane_len].fill(0);

    let (y_out, uv_out) = dst_yuv[..3 * plane_len].split_at_mut(plane_len);
    let (u_out, v_out) = uv_out.split_at_mut(plane_len);

    let y_s = y_stride as usize;
    let uv_s = uv_stride as usize;
    let dw = dst_w as usize;
    let pad_x = tf.pad_x as usize;
    let pad_y = tf.pad_y as usize;
    let step_x = ((src_w as u64) << 16) / u64::from(tf.scaled_w);
    let step_y = ((src_h as u64) << 16) / u64::from(tf.scaled_h);
    let max_sx = (src_w - 1) as usize;
    let max_sy = (src_h - 1) as usize;
    let mut acc_y = 0u64;

    for dy in 0..tf.scaled_h {
        let sy = ((acc_y >> 16) as usize).min(max_sy);
        acc_y += step_y;
        let out_row = (pad_y + dy as usize) * dw + pad_x;
        let y_row = sy * y_s;
        let uv_row = (sy >> 1) * uv_s;
        let mut acc_x = 0u64;
        for dx in 0..tf.scaled_w {
            let sx = ((acc_x >> 16) as usize).min(max_sx);
            acc_x += step_x;
            let y_val = (i32::from(y_plane[y_row + sx]) - 128) as i8 as u8;
            let uv_idx = uv_row + (sx & !1);
            let u_val = (i32::from(uv_plane[uv_idx]) - 128) as i8 as u8;
            let v_val = (i32::from(uv_plane[uv_idx + 1]) - 128) as i8 as u8;

            let idx = out_row + dx as usize;
            y_out[idx] = y_val;
            u_out[idx] = u_val;
            v_out[idx] = v_val;
        }
    }
    Ok(tf)
}

#[allow(clippy::too_many_arguments)]
fn validate_nv12_and_dst(
    y_plane: &[u8],
    uv_plane: &[u8],
    src_w: u32,
    src_h: u32,
    y_stride: u32,
    uv_stride: u32,
    dst_w: u32,
    dst_h: u32,
    dst: &[u8],
) -> NpuResult<LetterboxTransform> {
    if (src_w & 1) != 0 || (src_h & 1) != 0 || src_w < 2 || src_h < 2 {
        return Err(NpuError::InvalidInput(
            "NV12 source dimensions must be even and >= 2",
        ));
    }
    if y_stride < src_w || uv_stride < src_w {
        return Err(NpuError::InvalidInput("NV12 stride smaller than width"));
    }
    let min_y = (y_stride as usize) * (src_h as usize);
    let min_uv = (uv_stride as usize) * ((src_h / 2) as usize);
    if y_plane.len() < min_y || uv_plane.len() < min_uv {
        return Err(NpuError::InvalidInput("NV12 input buffer truncated"));
    }
    let needed = 3usize
        .checked_mul(dst_w as usize)
        .and_then(|v| v.checked_mul(dst_h as usize))
        .ok_or(NpuError::InvalidInput("destination size overflow"))?;
    if dst.len() < needed {
        return Err(NpuError::InvalidInput(
            "destination planar buffer smaller than 3 * dst_w * dst_h",
        ));
    }
    LetterboxTransform::compute(src_w, src_h, dst_w, dst_h)
}

// ---------------------------------------------------------------------------
// Kernel Transport Abstraction (`NpuTransport`, `LinuxNpuTransport`, `MockNpuTransport`)
// ---------------------------------------------------------------------------

/// Contiguous DMA arena backing an active `.nvtm` model (`13` §3–§4).
#[derive(Debug)]
pub struct NpuArena {
    pub pa: u32,
    pub kva: u32,
    pub uva: *mut u8,
    pub len: usize,
    /// Opaque transport-specific allocation handle (e.g. `nvtmpp` pool/block handle).
    pub handle: u64,
}

// SAFETY: `NpuArena` is exclusively owned by `NpuEngine` (synchronized via `&mut self`).
unsafe impl Send for NpuArena {}

impl NpuArena {
    #[inline]
    pub fn as_slice(&self) -> &[u8] {
        // SAFETY: `uva..uva+len` is exclusively owned while `NpuArena` is live.
        unsafe { slice::from_raw_parts(self.uva, self.len) }
    }

    #[inline]
    pub fn as_mut_slice(&mut self) -> &mut [u8] {
        // SAFETY: `uva..uva+len` is exclusively owned while `NpuArena` is live.
        unsafe { slice::from_raw_parts_mut(self.uva, self.len) }
    }
}

/// Low-level `/dev/nvt_ai_module0` + DMA arena transport abstraction.
pub trait NpuTransport: Send + 'static {
    /// Returns `true` for live kernel hardware transports (enables load-time determinism self-test).
    fn is_hardware(&self) -> bool {
        false
    }

    fn alloc_arena(&self, size: usize) -> NpuResult<NpuArena>;
    fn free_arena(&self, arena: NpuArena) -> NpuResult<()>;
    fn sync_cache(
        &self,
        arena: &NpuArena,
        offset: usize,
        len: usize,
        to_device: bool,
    ) -> NpuResult<()>;

    fn open_device(&self) -> NpuResult<()>;
    fn close_device(&self) -> NpuResult<()>;

    fn ioctl_eng_init(&self) -> NpuResult<()>;
    fn ioctl_eng_uninit(&self) -> NpuResult<()>;
    fn ioctl_open_engine(&self, engine: u32) -> NpuResult<()>;
    fn ioctl_close_engine(&self, engine: u32) -> NpuResult<()>;
    fn ioctl_set_map_addr(&self, map: &AiMapMem) -> NpuResult<()>;
    fn ioctl_set_mode(&self, mode: &AiModeInfo) -> NpuResult<()>;
    fn ioctl_set_ll(&self, info: &AiLlInfo) -> NpuResult<()>;
    fn ioctl_trigger(&self, trig: &AiTrigInfo) -> NpuResult<()>;
}

/// Computes `(map_pa, page_off, map_len)` for 4 KiB page-aligned `/dev/nvtmpp` `mmap()`
/// covering `[pa, pa + alloc_len)`, handling sub-page-aligned `nvtmpp` physical addresses.
#[inline]
pub const fn align_arena_mmap_range(pa: u32, alloc_len: usize) -> (u32, usize, usize) {
    let map_pa = pa & !0xfff;
    let page_off = (pa - map_pa) as usize;
    let map_len = (page_off + alloc_len + 0xfff) & !0xfff;
    (map_pa, page_off, map_len)
}

/// Live Linux `/dev/nvt_ai_module0` + `/dev/nvtmpp` NPU transport (`NA51089` / `IPC_56064M8MP`).
///
/// Allocates an exact-sized contiguous CMA arena dynamically at model load via verified `[V]`
/// `/dev/nvtmpp` ioctls (`0xc028_5004` `VB_CREATE_POOL` -> `0xc010_5006` `VB_GET_BLOCK` ->
/// `0xc008_5008` `VB_BLK2PA` -> `0xc008_500b` `PA2VA` -> `mmap`), syncs CPU D-cache via
/// `0xc010_5009` (`DMA_TO_DEVICE` / `DMA_FROM_DEVICE`), and releases back to the `nvtmpp` heap
/// on unload via `munmap` + `0xc008_5005` `VB_DESTROY_POOL` (zero idle CMA overhead at boot).
pub struct LinuxNpuTransport {
    ai_fd: std::sync::atomic::AtomicI32,
    mem_fd: std::sync::atomic::AtomicI32,
}

impl LinuxNpuTransport {
    pub const fn new() -> Self {
        Self {
            ai_fd: std::sync::atomic::AtomicI32::new(-1),
            mem_fd: std::sync::atomic::AtomicI32::new(-1),
        }
    }

    fn issue_cache_sync_ioctl(fd: i32, va: usize, aligned_len: usize, dir: u32) -> NpuResult<()> {
        #[cfg(target_pointer_width = "32")]
        let rc = {
            let mut rec = nvt_hdal_sys::NvtmppCacheSyncIoctl32 {
                virt_addr: va as u32,
                size: aligned_len as u32,
                dir,
                reserved: 0,
            };
            unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC as libc::Ioctl,
                    &raw mut rec,
                )
            }
        };
        #[cfg(target_pointer_width = "64")]
        let rc = {
            let mut rec = nvt_hdal_sys::NvtmppCacheSyncIoctl64 {
                virt_addr: va as u64,
                len: aligned_len as u64,
                dma_dir: dir,
                pad: 0,
            };
            unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_CACHE_SYNC_64 as libc::Ioctl,
                    &raw mut rec,
                )
            }
        };
        #[cfg(not(any(target_pointer_width = "32", target_pointer_width = "64")))]
        let rc = {
            let _ = (fd, va, aligned_len, dir);
            -1
        };

        if rc == 0 {
            Ok(())
        } else {
            let err = std::io::Error::last_os_error()
                .raw_os_error()
                .unwrap_or(libc::EIO);
            Err(NpuError::Driver {
                op: "nvtmpp_cache_sync",
                code: -err,
            })
        }
    }

    #[cfg(target_pointer_width = "32")]
    fn ensure_nvtmpp_open(&self) -> NpuResult<i32> {
        let fd = self.mem_fd.load(std::sync::atomic::Ordering::Acquire);
        if fd >= 0 {
            return Ok(fd);
        }
        let new_fd = unsafe {
            libc::open(
                nvt_hdal_sys::NVTMPP_DEV_PATH.as_ptr(),
                libc::O_RDWR | libc::O_CLOEXEC,
            )
        };
        if new_fd < 0 {
            let err = std::io::Error::last_os_error()
                .raw_os_error()
                .unwrap_or(libc::EIO);
            return Err(NpuError::Driver {
                op: "open(/dev/nvtmpp)",
                code: -err,
            });
        }
        self.mem_fd
            .store(new_fd, std::sync::atomic::Ordering::Release);
        Ok(new_fd)
    }

    #[cfg(target_pointer_width = "32")]
    fn destroy_pool(&self, fd: i32, pool: i32) {
        let mut rec = nvt_hdal_sys::NvtmppDestroyPoolIoctl32 {
            pool,
            out_status: 0,
        };
        unsafe {
            let _ = libc::ioctl(
                fd,
                nvt_hdal_sys::NVTMPP_IOC_VB_FREE_BLK as libc::Ioctl,
                &raw mut rec,
            );
        }
    }

    fn ai_ioctl<T>(&self, op: &'static str, cmd: u32, arg: *mut T) -> NpuResult<()> {
        let fd = self.ai_fd.load(std::sync::atomic::Ordering::Acquire);
        if fd < 0 {
            return Err(NpuError::Driver {
                op,
                code: -libc::EBADF,
            });
        }
        let rc = unsafe { libc::ioctl(fd, cmd as libc::Ioctl, arg) };
        if rc == 0 {
            Ok(())
        } else {
            let err = std::io::Error::last_os_error()
                .raw_os_error()
                .unwrap_or(libc::EIO);
            Err(NpuError::Driver { op, code: -err })
        }
    }
}

impl Default for LinuxNpuTransport {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for LinuxNpuTransport {
    fn drop(&mut self) {
        let _ = self.close_device();
        let mem_fd = self.mem_fd.swap(-1, std::sync::atomic::Ordering::AcqRel);
        if mem_fd >= 0 {
            unsafe {
                libc::close(mem_fd);
            }
        }
    }
}

impl NpuTransport for LinuxNpuTransport {
    fn is_hardware(&self) -> bool {
        true
    }

    fn alloc_arena(&self, size: usize) -> NpuResult<NpuArena> {
        #[cfg(not(target_pointer_width = "32"))]
        {
            let _ = size;
            Err(NpuError::UnsupportedTarget)
        }
        #[cfg(target_pointer_width = "32")]
        {
            if size == 0 || size > NVTM_MAX_ARENA_SIZE + 4096 {
                return Err(NpuError::InvalidInput("NPU arena size out of bounds"));
            }
            // Page-align (4 KiB) so `mmap` and `munmap` span exact whole pages.
            let alloc_len = (size + 0xfff) & !0xfff;
            let alloc_u32 = alloc_len as u32;

            let fd = self.ensure_nvtmpp_open()?;

            // 1. `0xc028_5004` (`VB_CREATE_POOL`, 40 B; `04` §4 `[V]`).
            let mut pool_name = [0u8; 24];
            let label = b"npu_arena";
            pool_name[..label.len()].copy_from_slice(label);
            let mut create = nvt_hdal_sys::NvtmppCreatePoolIoctl32 {
                pool_name,
                blk_size: alloc_u32,
                blk_cnt: 1,
                ddr_id: nvt_hdal_sys::HD_COMMON_MEM_DDR_ID_0,
                out_pool: -1,
            };
            let rc = unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_ALLOC as libc::Ioctl,
                    &raw mut create,
                )
            };
            // On 32-bit ARMv7, `NVTMPP_IOC_VB_CREATE_POOL` returns a kernel VA handle (e.g.
            // `0x88b2_e720`, bit 31 set -> negative as `i32`). Only `0` and `-4095..=-1`
            // (`NVTMPP_VB_INVALID_POOL = -1`) are invalid.
            if rc != 0 || nvt_hdal_sys::is_invalid_vb_pool(create.out_pool) {
                let err = std::io::Error::last_os_error()
                    .raw_os_error()
                    .unwrap_or(libc::ENOMEM);
                return Err(NpuError::Driver {
                    op: "NVTMPP_IOC_VB_ALLOC",
                    code: if rc != 0 { -err } else { create.out_pool },
                });
            }
            let pool = create.out_pool;

            // 2. `0xc010_5006` (`VB_GET_BLOCK`, 16 B).
            let mut get_blk = nvt_hdal_sys::NvtmppGetBlockIoctl {
                pool,
                blk_size: alloc_u32,
                ddr_id: nvt_hdal_sys::HD_COMMON_MEM_DDR_ID_0,
                out_blk: 0,
            };
            let rc = unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_GET_BLOCK as libc::Ioctl,
                    &raw mut get_blk,
                )
            };
            if rc != 0 || nvt_hdal_sys::is_invalid_vb_blk(get_blk.out_blk) {
                self.destroy_pool(fd, pool);
                return Err(NpuError::Driver {
                    op: "NVTMPP_IOC_VB_GET_BLOCK",
                    code: -libc::ENOMEM,
                });
            }

            // 3. `0xc008_5008` (`VB_BLK2PA`, 8 B).
            let mut blk2pa = nvt_hdal_sys::NvtmppBlk2PaIoctl {
                blk: get_blk.out_blk,
                out_pa: 0,
            };
            let rc = unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_BLK2PA as libc::Ioctl,
                    &raw mut blk2pa,
                )
            };
            if rc != 0 || blk2pa.out_pa == 0 {
                self.destroy_pool(fd, pool);
                return Err(NpuError::Driver {
                    op: "NVTMPP_IOC_VB_BLK2PA",
                    code: -libc::EFAULT,
                });
            }
            let pa = blk2pa.out_pa;

            // 4. `0xc008_500b` (`PA2VA`, 8 B -> `kernel_va` for `AiMapMem` & `AiLlHead`).
            let mut pa2va = nvt_hdal_sys::md::NvtmppPa2Va { pa, va: 0 };
            let rc = unsafe {
                libc::ioctl(
                    fd,
                    nvt_hdal_sys::NVTMPP_IOC_VB_PA2VA as libc::Ioctl,
                    &raw mut pa2va,
                )
            };
            if rc != 0 || pa2va.va == 0 {
                self.destroy_pool(fd, pool);
                return Err(NpuError::Driver {
                    op: "NVTMPP_IOC_VB_PA2VA",
                    code: -libc::EFAULT,
                });
            }
            let kva = pa2va.va;

            // 5. Cacheable `mmap` of `/dev/nvtmpp` aligned down to a 4 KiB page boundary so even
            // sub-page-aligned `nvtmpp` physical addresses map cleanly without `EINVAL`.
            let (map_pa, page_off, map_len) = align_arena_mmap_range(pa, alloc_len);
            let mapped = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    map_len,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    map_pa as libc::off_t,
                )
            };
            if mapped == libc::MAP_FAILED || mapped.is_null() {
                self.destroy_pool(fd, pool);
                let err = std::io::Error::last_os_error()
                    .raw_os_error()
                    .unwrap_or(libc::ENOMEM);
                return Err(NpuError::Driver {
                    op: "mmap(/dev/nvtmpp)",
                    code: -err,
                });
            }

            Ok(NpuArena {
                pa,
                kva,
                uva: unsafe { mapped.cast::<u8>().add(page_off) },
                len: alloc_len,
                handle: u64::from(pool as u32),
            })
        }
    }

    fn free_arena(&self, arena: NpuArena) -> NpuResult<()> {
        if !arena.uva.is_null() && arena.len > 0 {
            let page_off = (arena.uva as usize) & 0xfff;
            let map_base = unsafe { arena.uva.sub(page_off) };
            let map_len = (page_off + arena.len + 0xfff) & !0xfff;
            unsafe {
                libc::munmap(map_base.cast(), map_len);
            }
        }
        #[cfg(target_pointer_width = "32")]
        {
            let fd = self.mem_fd.load(std::sync::atomic::Ordering::Acquire);
            if fd >= 0 {
                self.destroy_pool(fd, arena.handle as u32 as i32);
            }
        }
        Ok(())
    }

    fn sync_cache(
        &self,
        arena: &NpuArena,
        offset: usize,
        len: usize,
        to_device: bool,
    ) -> NpuResult<()> {
        if len == 0 {
            return Ok(());
        }
        if offset.checked_add(len).is_none_or(|end| end > arena.len) {
            return Err(NpuError::InvalidInput("cache sync range exceeds arena"));
        }
        let fd = self.mem_fd.load(std::sync::atomic::Ordering::Acquire);
        if fd < 0 {
            return Err(NpuError::Driver {
                op: "nvtmpp_cache_sync",
                code: -libc::EBADF,
            });
        }
        let page_off = (arena.uva as usize) & 0xfff;
        let map_base = (arena.uva as usize) - page_off;
        let map_end = map_base + ((page_off + arena.len + 0xfff) & !0xfff);
        let raw_va = (arena.uva as usize).wrapping_add(offset);
        let va = raw_va & !63;
        let end_va = (raw_va.saturating_add(len).saturating_add(63) & !63).min(map_end);
        let aligned_len = end_va.saturating_sub(va);
        if aligned_len == 0 {
            return Ok(());
        }
        // ARMv7 PL310 ordering caveat in kernel `fmem_dcache_sync_op` (`04` §4, `13` §4 `[V]`):
        // - `TO_DEVICE`: issue `NVTMPP_CACHE_SYNC_BIDIR` (`0`, clean+inv L1 then PL310 L2).
        // - `FROM_DEVICE`: `dir = 2` invalidates L1 before PL310 L2, letting Cortex-A9
        //   speculative prefetch pull stale L2 lines back into L1 between the two ops; call
        //   `NVTMPP_CACHE_SYNC_FROM_DEVICE` (`2`) TWICE so the 1st call invalidates PL310 L2
        //   and the 2nd clears any L1 speculative prefetch.
        if to_device {
            Self::issue_cache_sync_ioctl(fd, va, aligned_len, nvt_hdal_sys::NVTMPP_CACHE_SYNC_BIDIR)
        } else {
            Self::issue_cache_sync_ioctl(
                fd,
                va,
                aligned_len,
                nvt_hdal_sys::NVTMPP_CACHE_SYNC_FROM_DEVICE,
            )?;
            Self::issue_cache_sync_ioctl(
                fd,
                va,
                aligned_len,
                nvt_hdal_sys::NVTMPP_CACHE_SYNC_FROM_DEVICE,
            )
        }
    }

    fn open_device(&self) -> NpuResult<()> {
        if self.ai_fd.load(std::sync::atomic::Ordering::Acquire) >= 0 {
            return Ok(());
        }
        let fd = unsafe {
            libc::open(
                nvt_hdal_sys::NVT_AI_MODULE0_DEV_PATH.as_ptr(),
                libc::O_RDWR | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            let err = std::io::Error::last_os_error()
                .raw_os_error()
                .unwrap_or(libc::EIO);
            return Err(NpuError::Driver {
                op: "open(/dev/nvt_ai_module0)",
                code: -err,
            });
        }
        self.ai_fd.store(fd, std::sync::atomic::Ordering::Release);
        Ok(())
    }

    fn close_device(&self) -> NpuResult<()> {
        let fd = self.ai_fd.swap(-1, std::sync::atomic::Ordering::AcqRel);
        if fd >= 0 {
            unsafe {
                libc::close(fd);
            }
        }
        Ok(())
    }

    fn ioctl_eng_init(&self) -> NpuResult<()> {
        self.ai_ioctl("AI_IOC_ENG_INIT", AI_IOC_ENG_INIT, ptr::null_mut::<u8>())
    }

    fn ioctl_eng_uninit(&self) -> NpuResult<()> {
        self.ai_ioctl(
            "AI_IOC_ENG_UNINIT",
            AI_IOC_ENG_UNINIT,
            ptr::null_mut::<u8>(),
        )
    }

    fn ioctl_open_engine(&self, engine: u32) -> NpuResult<()> {
        let mut eng = engine;
        self.ai_ioctl("AI_IOC_OPEN", AI_IOC_OPEN, &raw mut eng)
    }

    fn ioctl_close_engine(&self, engine: u32) -> NpuResult<()> {
        let mut eng = engine;
        self.ai_ioctl("AI_IOC_CLOSE", AI_IOC_CLOSE, &raw mut eng)
    }

    fn ioctl_set_map_addr(&self, map: &AiMapMem) -> NpuResult<()> {
        let mut copy = *map;
        self.ai_ioctl("AI_IOC_SET_MAP_ADDR", AI_IOC_SET_MAP_ADDR, &raw mut copy)
    }

    fn ioctl_set_mode(&self, mode: &AiModeInfo) -> NpuResult<()> {
        let mut copy = *mode;
        self.ai_ioctl("AI_IOC_SET_MODE", AI_IOC_SET_MODE, &raw mut copy)
    }

    fn ioctl_set_ll(&self, info: &AiLlInfo) -> NpuResult<()> {
        let mut copy = *info;
        self.ai_ioctl("AI_IOC_SET_LL", AI_IOC_SET_LL, &raw mut copy)
    }

    fn ioctl_trigger(&self, trig: &AiTrigInfo) -> NpuResult<()> {
        let mut copy = *trig;
        self.ai_ioctl("AI_IOC_TRIGGER", AI_IOC_TRIGGER, &raw mut copy)
    }
}

/// Recorded operation emitted by [`MockNpuTransport`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MockNpuOp {
    AllocArena(usize),
    FreeArena(usize),
    SyncCache {
        offset: usize,
        len: usize,
        to_device: bool,
    },
    OpenDevice,
    CloseDevice,
    EngInit,
    EngUninit,
    OpenEngine(u32),
    CloseEngine(u32),
    SetMapAddr(AiMapMem),
    SetMode(AiModeInfo),
    SetLl(AiLlInfo),
    Trigger(AiTrigInfo),
}

type TriggerHook = Box<dyn FnMut(&mut [u8]) -> NpuResult<()> + Send>;

struct MockNpuState {
    ops: Vec<MockNpuOp>,
    active_arenas: usize,
    device_open: bool,
    engine_open: bool,
    last_ll_head: Option<AiLlHead>,
    arena_pa: u32,
    arena_kva: u32,
    /// Backing heap allocation kept alive until `free_arena`.
    arena_buf: Option<Box<[u8]>>,
    on_trigger: Option<TriggerHook>,
}

/// Thread-safe in-memory [`NpuTransport`] for deterministic host tests & `--dry-run-mock`.
#[derive(Clone)]
pub struct MockNpuTransport {
    state: Arc<Mutex<MockNpuState>>,
}

impl MockNpuTransport {
    pub fn new() -> Self {
        Self {
            state: Arc::new(Mutex::new(MockNpuState {
                ops: Vec::new(),
                active_arenas: 0,
                device_open: false,
                engine_open: false,
                last_ll_head: None,
                arena_pa: 0x0b00_0000,
                arena_kva: 0xc800_0000,
                arena_buf: None,
                on_trigger: None,
            })),
        }
    }

    /// Registers a callback invoked on every `AI_IOC_TRIGGER` with mutable access to the arena
    /// bytes (to inject synthetic quantized output tensors).
    pub fn set_trigger_hook<F>(&self, hook: F)
    where
        F: FnMut(&mut [u8]) -> NpuResult<()> + Send + 'static,
    {
        self.state.lock().unwrap().on_trigger = Some(Box::new(hook));
    }

    pub fn ops(&self) -> Vec<MockNpuOp> {
        self.state.lock().unwrap().ops.clone()
    }

    pub fn active_arenas(&self) -> usize {
        self.state.lock().unwrap().active_arenas
    }

    pub fn is_device_open(&self) -> bool {
        self.state.lock().unwrap().device_open
    }

    pub fn last_ll_head(&self) -> Option<AiLlHead> {
        self.state.lock().unwrap().last_ll_head
    }
}

impl Default for MockNpuTransport {
    fn default() -> Self {
        Self::new()
    }
}

impl NpuTransport for MockNpuTransport {
    fn alloc_arena(&self, size: usize) -> NpuResult<NpuArena> {
        let mut st = self.state.lock().unwrap();
        let mut buf = vec![0u8; size].into_boxed_slice();
        let uva = buf.as_mut_ptr();
        let pa = st.arena_pa;
        let kva = st.arena_kva;
        st.arena_buf = Some(buf);
        st.active_arenas += 1;
        st.ops.push(MockNpuOp::AllocArena(size));
        Ok(NpuArena {
            pa,
            kva,
            uva,
            len: size,
            handle: 1,
        })
    }

    fn free_arena(&self, arena: NpuArena) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.arena_buf = None;
        st.active_arenas = st.active_arenas.saturating_sub(1);
        st.ops.push(MockNpuOp::FreeArena(arena.len));
        Ok(())
    }

    fn sync_cache(
        &self,
        arena: &NpuArena,
        offset: usize,
        len: usize,
        to_device: bool,
    ) -> NpuResult<()> {
        if offset.checked_add(len).is_none_or(|end| end > arena.len) {
            return Err(NpuError::InvalidInput("cache sync out of bounds"));
        }
        self.state.lock().unwrap().ops.push(MockNpuOp::SyncCache {
            offset,
            len,
            to_device,
        });
        Ok(())
    }

    fn open_device(&self) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.device_open = true;
        st.ops.push(MockNpuOp::OpenDevice);
        Ok(())
    }

    fn close_device(&self) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.device_open = false;
        st.ops.push(MockNpuOp::CloseDevice);
        Ok(())
    }

    fn ioctl_eng_init(&self) -> NpuResult<()> {
        self.state.lock().unwrap().ops.push(MockNpuOp::EngInit);
        Ok(())
    }

    fn ioctl_eng_uninit(&self) -> NpuResult<()> {
        self.state.lock().unwrap().ops.push(MockNpuOp::EngUninit);
        Ok(())
    }

    fn ioctl_open_engine(&self, engine: u32) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.engine_open = true;
        st.ops.push(MockNpuOp::OpenEngine(engine));
        Ok(())
    }

    fn ioctl_close_engine(&self, engine: u32) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.engine_open = false;
        st.ops.push(MockNpuOp::CloseEngine(engine));
        Ok(())
    }

    fn ioctl_set_map_addr(&self, map: &AiMapMem) -> NpuResult<()> {
        if map.user_pa == 0 || map.user_va == 0 || map.kernel_pa == 0 || map.kernel_va == 0 {
            return Err(NpuError::Driver {
                op: "AI_IOC_SET_MAP_ADDR",
                code: -libc::EINVAL,
            });
        }
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockNpuOp::SetMapAddr(*map));
        Ok(())
    }

    fn ioctl_set_mode(&self, mode: &AiModeInfo) -> NpuResult<()> {
        self.state
            .lock()
            .unwrap()
            .ops
            .push(MockNpuOp::SetMode(*mode));
        Ok(())
    }

    fn ioctl_set_ll(&self, info: &AiLlInfo) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        // Extract in-arena `AiLlHead` just as `kdrv_ai` does on hardware (`13` §3.3).
        if let Some(buf) = st.arena_buf.as_ref() {
            let base = buf.as_ptr() as usize as u32;
            let off = info.ll_head_user_va.wrapping_sub(base) as usize;
            if off + 16 <= buf.len() {
                let head = AiLlHead {
                    mode: u32::from_le_bytes(buf[off..off + 4].try_into().unwrap()),
                    parm_addr_kva: u32::from_le_bytes(buf[off + 4..off + 8].try_into().unwrap()),
                    parm_size: u32::from_le_bytes(buf[off + 8..off + 12].try_into().unwrap()),
                    engine: u32::from_le_bytes(buf[off + 12..off + 16].try_into().unwrap()),
                };
                st.last_ll_head = Some(head);
            }
        }
        st.ops.push(MockNpuOp::SetLl(*info));
        Ok(())
    }

    fn ioctl_trigger(&self, trig: &AiTrigInfo) -> NpuResult<()> {
        let mut st = self.state.lock().unwrap();
        st.ops.push(MockNpuOp::Trigger(*trig));
        let mut hook = st.on_trigger.take();
        let res = if let (Some(h), Some(buf)) = (hook.as_mut(), st.arena_buf.as_mut()) {
            h(buf)
        } else {
            Ok(())
        };
        st.on_trigger = hook;
        res
    }
}

// ---------------------------------------------------------------------------
// Safe RAII `NpuEngine<T>` (`13` §4)
// ---------------------------------------------------------------------------

/// Dequantized `f32` output tensor read back from the NPU DMA arena.
#[derive(Debug, Clone, PartialEq)]
pub struct OutputTensorData {
    pub name: String,
    pub c: usize,
    pub h: usize,
    pub w: usize,
    pub data: Vec<f32>,
}

/// Safe RAII NPU inference engine owning one loaded `.nvtm` v1 model, its contiguous CMA arena,
/// and `/dev/nvt_ai_module0` session (`13` §4).
///
/// Teardown on `Drop` strictly follows `13` §4: `CLOSE(CNN0)` -> `ENG_UNINIT` -> `close_device`
/// -> `free_arena`, restoring 0 B NPU CMA usage when unloaded.
pub struct NpuEngine<T: NpuTransport = LinuxNpuTransport> {
    transport: T,
    model: NvtmModel,
    arena: Option<NpuArena>,
    device_open: bool,
    eng_inited: bool,
    eng_opened: bool,
    net_id: u32,
    diag_count: u32,
}

impl<T: NpuTransport> NpuEngine<T> {
    /// Parses `.nvtm` v1 bytes and loads the model onto the NPU transport.
    pub fn from_bytes(transport: T, bytes: &[u8]) -> NpuResult<Self> {
        let model = NvtmModel::parse(bytes)?;
        Self::load(transport, model)
    }

    /// Allocates the CMA arena, copies & relocates blobs, writes in-arena `AiLlHead`, and
    /// initializes `/dev/nvt_ai_module0` per `13` §4.
    pub fn load(transport: T, model: NvtmModel) -> NpuResult<Self> {
        let arena_size = model.arena_size() as usize;
        // Reserve 64 B at the tail for 16-byte-aligned `AiLlHead` (`13` §4 step 1).
        let head_off = (arena_size + 15) & !15;
        let alloc_size = arena_size
            .checked_add(64)
            .ok_or(NpuError::InvalidModel("arena allocation size overflow"))?;

        let arena = transport.alloc_arena(alloc_size)?;
        let mut engine = Self {
            transport,
            model,
            arena: Some(arena),
            device_open: false,
            eng_inited: false,
            eng_opened: false,
            net_id: 0,
            diag_count: 0,
        };

        // Populate arena: zero, copy blobs, apply PA relocations, write in-arena `AiLlHead`.
        {
            let a = engine.arena.as_mut().expect("arena present");
            let arena_pa = a.pa;
            let arena_kva = a.kva;
            let buf = a.as_mut_slice();
            buf.fill(0);
            for blob in engine.model.blobs() {
                let off = blob.arena_offset as usize;
                buf[off..off + blob.data.len()].copy_from_slice(&blob.data);
            }
            apply_nvtm_relocations(&mut buf[..arena_size], arena_pa, engine.model.relocations())?;

            let ll_head = AiLlHead {
                mode: KDRV_AI_MODE_LL,
                parm_addr_kva: arena_kva.wrapping_add(engine.model.program_offset()),
                parm_size: engine.model.program_size(),
                engine: AI_ENGINE_CNN0,
            };
            buf[head_off..head_off + 4].copy_from_slice(&ll_head.mode.to_le_bytes());
            buf[head_off + 4..head_off + 8].copy_from_slice(&ll_head.parm_addr_kva.to_le_bytes());
            buf[head_off + 8..head_off + 12].copy_from_slice(&ll_head.parm_size.to_le_bytes());
            buf[head_off + 12..head_off + 16].copy_from_slice(&ll_head.engine.to_le_bytes());
        }

        // Release duplicate heap copy of model blobs/relocations (~4–5 MiB) now that CMA holds them.
        engine.model.release_load_buffers();
        trim_glibc_heap();

        // Flush full arena to RAM before `SET_LL` (`13` §3.3, §4 step 1).
        {
            let a = engine.arena.as_ref().expect("arena present");
            engine.transport.sync_cache(a, 0, a.len, true)?;
        }

        // Exact `13` §4 step 2 init sequence.
        engine.transport.open_device()?;
        engine.device_open = true;

        let (map, ll_user_va) = {
            let a = engine.arena.as_ref().expect("arena present");
            let user_va = (a.uva as usize) as u32;
            (
                AiMapMem {
                    user_pa: a.pa,
                    user_va,
                    kernel_pa: a.pa,
                    kernel_va: a.kva,
                    net_id: engine.net_id,
                },
                user_va.wrapping_add(head_off as u32),
            )
        };
        engine.transport.ioctl_set_map_addr(&map)?;

        engine.transport.ioctl_eng_init()?;
        engine.eng_inited = true;

        engine.transport.ioctl_open_engine(AI_ENGINE_CNN0)?;
        engine.eng_opened = true;

        engine.transport.ioctl_set_mode(&AiModeInfo {
            mode: KDRV_AI_MODE_LL,
            engine: AI_ENGINE_CNN0,
            net_id: engine.net_id,
        })?;
        engine.transport.ioctl_set_ll(&AiLlInfo {
            ll_head_user_va: ll_user_va,
            num_heads: 1,
            engine: AI_ENGINE_CNN0,
            net_id: engine.net_id,
        })?;

        if engine.transport.is_hardware() {
            let _ = engine.run_zero_input_self_test();
        }

        Ok(engine)
    }

    /// Runs 2 back-to-back synchronous CNN0 triggers on an all-zero input tensor (`T[0]`) and
    /// compares FNV-1a 64-bit output hashes to verify hardware determinism and cache coherency.
    pub fn run_zero_input_self_test(&mut self) -> NpuResult<bool> {
        let in_t = self.model.input_tensor();
        let in_off = in_t.arena_offset as usize;
        let in_len = in_t.byte_len();
        {
            let arena = self.arena.as_mut().expect("arena live");
            arena.as_mut_slice()[in_off..in_off + in_len].fill(0);
        }

        let mut pass1_all_hash = 0u64;
        let mut deterministic = false;

        for pass in 1..=2u32 {
            let arena = self.arena.as_ref().expect("arena live");
            self.transport.sync_cache(arena, in_off, in_len, true)?;

            let t_trig = Instant::now();
            self.transport.ioctl_trigger(&AiTrigInfo {
                nonblock: 0,
                timeout_ms: DEFAULT_NPU_TIMEOUT_MS,
                isr_trig: 0,
                engine: AI_ENGINE_CNN0,
                net_id: self.net_id,
            })?;
            let trig_ms = t_trig.elapsed().as_micros() as f64 / 1000.0;

            let mut all_hash = FNV1A_OFFSET_BASIS;
            let mut last_hash = FNV1A_OFFSET_BASIS;
            let mut summary = String::new();

            for t in self.model.tensors() {
                if t.is_input() {
                    continue;
                }
                let off = t.arena_offset as usize;
                let len = t.byte_len();
                self.transport.sync_cache(arena, off, len, false)?;
                let raw = &arena.as_slice()[off..off + len];
                all_hash = fnv1a64_update(all_hash, raw);
                if t.elem_bytes == 2 && t.is_signed() {
                    last_hash = fnv1a64_update(FNV1A_OFFSET_BASIS, raw);
                    if t.c != 64 {
                        let (lo, hi, _) = summarize_i16_slice(raw);
                        if !summary.is_empty() {
                            summary.push(' ');
                        }
                        use std::fmt::Write as _;
                        let _ = write!(summary, "{}=[{lo}..{hi}]", t.name);
                    }
                }
            }

            if pass == 1 {
                pass1_all_hash = all_hash;
                eprintln!(
                    "nvt-hdal: [npu] self-test #1 trig={trig_ms:.2}ms {summary} p2c_fnv64={last_hash:#018x}"
                );
            } else {
                deterministic = all_hash == pass1_all_hash;
                eprintln!(
                    "nvt-hdal: [npu] self-test #2 trig={trig_ms:.2}ms {summary} p2c_fnv64={last_hash:#018x} deterministic={deterministic}"
                );
            }
        }

        Ok(deterministic)
    }

    #[inline]
    pub fn model(&self) -> &NvtmModel {
        &self.model
    }

    #[inline]
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Copies pre-formatted input tensor bytes into the DMA arena, executes synchronous CNN0
    /// inference, invalidates output cache lines, and dequantizes all output tensors (`13` §4).
    pub fn infer_raw(
        &mut self,
        input_bytes: &[u8],
        timeout_ms: u32,
    ) -> NpuResult<Vec<OutputTensorData>> {
        let in_t = self.model.input_tensor();
        let in_off = in_t.arena_offset as usize;
        let in_len = in_t.byte_len();
        if input_bytes.len() != in_len {
            return Err(NpuError::InvalidInput(
                "input byte slice length does not match model input tensor",
            ));
        }
        {
            let arena = self.arena.as_mut().expect("arena live");
            arena.as_mut_slice()[in_off..in_off + in_len].copy_from_slice(input_bytes);
        }
        self.trigger_and_read_outputs(in_off, in_len, timeout_ms)
    }

    /// Preprocesses a semi-planar NV12 frame directly into the model's DMA input tensor (zero
    /// intermediate frame allocation), runs CNN0 inference, and returns dequantized outputs plus
    /// the [`LetterboxTransform`] for unmapping boxes back to camera coordinates.
    #[allow(clippy::too_many_arguments)]
    pub fn infer_nv12(
        &mut self,
        y_plane: &[u8],
        uv_plane: &[u8],
        src_w: u32,
        src_h: u32,
        y_stride: u32,
        uv_stride: u32,
        timeout_ms: u32,
    ) -> NpuResult<(Vec<OutputTensorData>, LetterboxTransform)> {
        let in_t = self.model.input_tensor();
        if in_t.c != 3 || in_t.elem_bytes != 1 {
            return Err(NpuError::InvalidInput(
                "infer_nv12 requires a 3-channel 8-bit planar input tensor",
            ));
        }
        let in_off = in_t.arena_offset as usize;
        let in_len = in_t.byte_len();
        let dst_w = u32::from(in_t.w);
        let dst_h = u32::from(in_t.h);
        let fmt = in_t.input_format();

        let t_prep = Instant::now();
        let tf = {
            let arena = self.arena.as_mut().expect("arena live");
            let dst = &mut arena.as_mut_slice()[in_off..in_off + in_len];
            match fmt {
                NvtmInputFormat::PlanarYuvI8 => nv12_to_planar_yuv_i8(
                    y_plane, uv_plane, src_w, src_h, y_stride, uv_stride, dst_w, dst_h, dst,
                )?,
                NvtmInputFormat::PlanarRgbU8 | NvtmInputFormat::Raw => nv12_to_planar_rgb_u8(
                    y_plane, uv_plane, src_w, src_h, y_stride, uv_stride, dst_w, dst_h, dst,
                )?,
            }
        };
        let prep_us = t_prep.elapsed().as_micros();
        let y_sample = [
            y_plane.first().copied().unwrap_or(0),
            y_plane.get(y_plane.len() / 2).copied().unwrap_or(0),
            uv_plane.first().copied().unwrap_or(0),
            uv_plane.get(1).copied().unwrap_or(0),
        ];
        let outputs = self.trigger_and_read_outputs_with_diag(
            in_off,
            in_len,
            timeout_ms,
            prep_us,
            y_sample,
            (src_w, src_h, y_stride, uv_stride),
        )?;
        Ok((outputs, tf))
    }

    fn trigger_and_read_outputs(
        &mut self,
        in_off: usize,
        in_len: usize,
        timeout_ms: u32,
    ) -> NpuResult<Vec<OutputTensorData>> {
        self.trigger_and_read_outputs_with_diag(in_off, in_len, timeout_ms, 0, [0; 4], (0, 0, 0, 0))
    }

    fn trigger_and_read_outputs_with_diag(
        &mut self,
        in_off: usize,
        in_len: usize,
        timeout_ms: u32,
        prep_us: u128,
        y_sample: [u8; 4],
        src_geom: (u32, u32, u32, u32),
    ) -> NpuResult<Vec<OutputTensorData>> {
        let arena = self.arena.as_ref().expect("arena live");
        self.transport.sync_cache(arena, in_off, in_len, true)?;

        let t_trig = Instant::now();
        self.transport.ioctl_trigger(&AiTrigInfo {
            nonblock: 0,
            timeout_ms: if timeout_ms == 0 {
                DEFAULT_NPU_TIMEOUT_MS
            } else {
                timeout_ms
            },
            isr_trig: 0,
            engine: AI_ENGINE_CNN0,
            net_id: self.net_id,
        })?;
        let trig_us = t_trig.elapsed().as_micros();

        let t_deq = Instant::now();
        let mut results = Vec::new();
        let mut head_summary = String::new();
        let mut last_first4: Option<(&str, [i16; 4])> = None;
        for t in self.model.tensors() {
            if t.is_input() {
                continue;
            }
            let off = t.arena_offset as usize;
            let len = t.byte_len();
            self.transport.sync_cache(arena, off, len, false)?;
            let raw = &arena.as_slice()[off..off + len];
            if self.diag_count < 3 && t.elem_bytes == 2 && t.is_signed() {
                let (lo, hi, first4) = summarize_i16_slice(raw);
                if t.c != 64 {
                    if !head_summary.is_empty() {
                        head_summary.push(' ');
                    }
                    use std::fmt::Write as _;
                    let _ = write!(head_summary, "{}=[{lo}..{hi}]", t.name);
                }
                last_first4 = Some((t.name.as_str(), first4));
            }
            let data = dequantize_tensor(raw, t);
            results.push(OutputTensorData {
                name: t.name.clone(),
                c: usize::from(t.c),
                h: usize::from(t.h),
                w: usize::from(t.w),
                data,
            });
        }
        let deq_us = t_deq.elapsed().as_micros();

        if self.diag_count < 3 {
            self.diag_count += 1;
            if let Some((tname, first4)) = last_first4 {
                let (sw, sh, ys, uvs) = src_geom;
                eprintln!(
                    "nvt-hdal: [npu] diag #{} pa={:#010x} kva={:#010x} src={}x{}({}/{}) prep={:.2}ms trig={:.2}ms deq={:.2}ms yuv={:?} {} {}_first4={:?}",
                    self.diag_count,
                    arena.pa,
                    arena.kva,
                    sw,
                    sh,
                    ys,
                    uvs,
                    prep_us as f64 / 1000.0,
                    trig_us as f64 / 1000.0,
                    deq_us as f64 / 1000.0,
                    y_sample,
                    head_summary,
                    tname,
                    first4,
                );
            }
        }
        Ok(results)
    }
}

impl<T: NpuTransport> Drop for NpuEngine<T> {
    fn drop(&mut self) {
        if self.eng_opened {
            let _ = self.transport.ioctl_close_engine(AI_ENGINE_CNN0);
            self.eng_opened = false;
        }
        if self.eng_inited {
            let _ = self.transport.ioctl_eng_uninit();
            self.eng_inited = false;
        }
        if self.device_open {
            let _ = self.transport.close_device();
            self.device_open = false;
        }
        if let Some(arena) = self.arena.take() {
            let _ = self.transport.free_arena(arena);
        }
        trim_glibc_heap();
    }
}

const FNV1A_OFFSET_BASIS: u64 = 0xcbf2_9ce4_8422_2325;
const FNV1A_PRIME: u64 = 0x0100_0000_01b3;

#[inline]
fn fnv1a64_update(mut hash: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        hash ^= u64::from(b);
        hash = hash.wrapping_mul(FNV1A_PRIME);
    }
    hash
}

fn summarize_i16_slice(raw: &[u8]) -> (i16, i16, [i16; 4]) {
    let mut lo = i16::MAX;
    let mut hi = i16::MIN;
    let mut first4 = [0i16; 4];
    for (idx, &chunk) in raw.as_chunks::<2>().0.iter().enumerate() {
        let v = i16::from_le_bytes(chunk);
        if v < lo {
            lo = v;
        }
        if v > hi {
            hi = v;
        }
        if idx < 4 {
            first4[idx] = v;
        }
    }
    (lo, hi, first4)
}

fn dequantize_tensor(raw: &[u8], t: &NvtmTensor) -> Vec<f32> {
    let count = t.element_count();
    let mut out = Vec::with_capacity(count);
    let scale = t.scale;
    let signed = t.is_signed();
    match (t.elem_bytes, signed) {
        (1, true) => {
            for &b in raw.iter().take(count) {
                out.push(f32::from(b as i8) * scale);
            }
        }
        (1, false) => {
            for &b in raw.iter().take(count) {
                out.push(f32::from(b) * scale);
            }
        }
        (2, true) => {
            for &chunk in raw.as_chunks::<2>().0.iter().take(count) {
                let v = i16::from_le_bytes(chunk);
                out.push(f32::from(v) * scale);
            }
        }
        (2, false) => {
            for &chunk in raw.as_chunks::<2>().0.iter().take(count) {
                let v = u16::from_le_bytes(chunk);
                out.push(f32::from(v) * scale);
            }
        }
        (4, _) => {
            for &chunk in raw.as_chunks::<4>().0.iter().take(count) {
                let v = f32::from_le_bytes(chunk);
                out.push(v * scale);
            }
        }
        _ => {}
    }
    out
}

// ---------------------------------------------------------------------------
// Pure-Rust YOLOv8 DFL + Sigmoid + Class-Aware NMS Decoder (zero external deps)
// ---------------------------------------------------------------------------

/// Single object detection in normalized `[0.0..=1.0]` camera coordinates.
#[derive(Debug, Clone, PartialEq)]
pub struct Detection {
    pub class_id: u16,
    pub score: f32,
    pub x1: f32,
    pub y1: f32,
    pub x2: f32,
    pub y2: f32,
}

/// Configuration for [`decode_yolov8_outputs`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YoloV8DecodeConfig {
    /// Minimum post-sigmoid class confidence (`0.0..=1.0`, default `0.35`).
    pub conf_threshold: f32,
    /// IoU threshold for class-aware greedy NMS (`0.0..=1.0`, default `0.45`).
    pub iou_threshold: f32,
    /// DFL bin count per box side (standard YOLOv8 = `16`, so `4 * reg_max = 64` box channels).
    pub reg_max: usize,
    /// Maximum number of detections returned after sorting by confidence descending.
    pub max_detections: usize,
}

impl Default for YoloV8DecodeConfig {
    fn default() -> Self {
        Self {
            conf_threshold: 0.35,
            iou_threshold: 0.45,
            reg_max: 16,
            max_detections: 32,
        }
    }
}

/// Decodes quantized-then-dequantized YOLOv8 multi-scale heads (`DFL + sigmoid + class-aware NMS`).
///
/// Supports:
/// - **Split heads** (`2 * S` tensors): for each spatial `(h, w)` scale, one box tensor with
///   `c == 4 * reg_max` (`64` for `reg_max = 16`) paired with one class logits tensor (`c != 4 * reg_max`).
/// - **Combined heads** (`S` tensors): per-scale tensors with `c == 4 * reg_max + num_classes`
///   (first `4 * reg_max` channels are DFL bins, remaining channels are class logits).
pub fn decode_yolov8_outputs(
    outputs: &[OutputTensorData],
    input_w: u32,
    input_h: u32,
    letterbox: &LetterboxTransform,
    cfg: YoloV8DecodeConfig,
) -> Vec<Detection> {
    if outputs.is_empty() || cfg.reg_max == 0 || cfg.max_detections == 0 {
        return Vec::new();
    }
    let dfl_channels = 4 * cfg.reg_max;
    let conf_thresh = cfg.conf_threshold.clamp(1e-6, 1.0 - 1e-6);
    // Monotonic logit threshold so low-confidence cells skip `exp()` + DFL entirely.
    let logit_thresh = (conf_thresh / (1.0 - conf_thresh)).ln();

    let mut candidates: Vec<Detection> = Vec::new();

    // First, detect split head pairs sharing identical `(h, w)` where one has `c == 4 * reg_max`.
    let mut used = vec![false; outputs.len()];
    for i in 0..outputs.len() {
        if used[i] || outputs[i].c != dfl_channels {
            continue;
        }
        let box_t = &outputs[i];
        if let Some(j) = (0..outputs.len())
            .find(|&j| j != i && !used[j] && outputs[j].h == box_t.h && outputs[j].w == box_t.w)
        {
            used[i] = true;
            used[j] = true;
            decode_scale_split(
                box_t,
                &outputs[j],
                input_w,
                input_h,
                letterbox,
                cfg.reg_max,
                logit_thresh,
                &mut candidates,
            );
        }
    }

    // Second, decode any remaining combined-head tensors (`c > 4 * reg_max`).
    for (i, t) in outputs.iter().enumerate() {
        if used[i] || t.c <= dfl_channels {
            continue;
        }
        decode_scale_combined(
            t,
            input_w,
            input_h,
            letterbox,
            cfg.reg_max,
            logit_thresh,
            &mut candidates,
        );
    }

    class_aware_nms(candidates, cfg.iou_threshold, cfg.max_detections)
}

#[allow(clippy::too_many_arguments)]
fn decode_scale_split(
    box_t: &OutputTensorData,
    cls_t: &OutputTensorData,
    input_w: u32,
    input_h: u32,
    letterbox: &LetterboxTransform,
    reg_max: usize,
    logit_thresh: f32,
    out: &mut Vec<Detection>,
) {
    let h = box_t.h;
    let w = box_t.w;
    if h == 0 || w == 0 || cls_t.c == 0 {
        return;
    }
    let hw = h * w;
    let stride_x = input_w as f32 / w as f32;
    let stride_y = input_h as f32 / h as f32;

    for gy in 0..h {
        for gx in 0..w {
            let cell = gy * w + gx;
            let mut best_cls = 0usize;
            let mut best_logit = f32::NEG_INFINITY;
            for c in 0..cls_t.c {
                let v = cls_t.data[c * hw + cell];
                if v > best_logit {
                    best_logit = v;
                    best_cls = c;
                }
            }
            if best_logit < logit_thresh {
                continue;
            }
            let score = sigmoid(best_logit);
            let l = dfl_expectation(&box_t.data, 0, reg_max, hw, cell);
            let t = dfl_expectation(&box_t.data, reg_max, reg_max, hw, cell);
            let r = dfl_expectation(&box_t.data, 2 * reg_max, reg_max, hw, cell);
            let b = dfl_expectation(&box_t.data, 3 * reg_max, reg_max, hw, cell);

            let x1 = (gx as f32 + 0.5 - l) * stride_x;
            let y1 = (gy as f32 + 0.5 - t) * stride_y;
            let x2 = (gx as f32 + 0.5 + r) * stride_x;
            let y2 = (gy as f32 + 0.5 + b) * stride_y;
            let [nx1, ny1, nx2, ny2] = letterbox.unmap_box_normalized(x1, y1, x2, y2);
            if nx2 > nx1 && ny2 > ny1 {
                out.push(Detection {
                    class_id: best_cls as u16,
                    score,
                    x1: nx1,
                    y1: ny1,
                    x2: nx2,
                    y2: ny2,
                });
            }
        }
    }
}

fn decode_scale_combined(
    t: &OutputTensorData,
    input_w: u32,
    input_h: u32,
    letterbox: &LetterboxTransform,
    reg_max: usize,
    logit_thresh: f32,
    out: &mut Vec<Detection>,
) {
    let h = t.h;
    let w = t.w;
    let dfl_channels = 4 * reg_max;
    let num_classes = t.c.saturating_sub(dfl_channels);
    if h == 0 || w == 0 || num_classes == 0 {
        return;
    }
    let hw = h * w;
    let stride_x = input_w as f32 / w as f32;
    let stride_y = input_h as f32 / h as f32;

    for gy in 0..h {
        for gx in 0..w {
            let cell = gy * w + gx;
            let mut best_cls = 0usize;
            let mut best_logit = f32::NEG_INFINITY;
            for c in 0..num_classes {
                let v = t.data[(dfl_channels + c) * hw + cell];
                if v > best_logit {
                    best_logit = v;
                    best_cls = c;
                }
            }
            if best_logit < logit_thresh {
                continue;
            }
            let score = sigmoid(best_logit);
            let l = dfl_expectation(&t.data, 0, reg_max, hw, cell);
            let top = dfl_expectation(&t.data, reg_max, reg_max, hw, cell);
            let r = dfl_expectation(&t.data, 2 * reg_max, reg_max, hw, cell);
            let b = dfl_expectation(&t.data, 3 * reg_max, reg_max, hw, cell);

            let x1 = (gx as f32 + 0.5 - l) * stride_x;
            let y1 = (gy as f32 + 0.5 - top) * stride_y;
            let x2 = (gx as f32 + 0.5 + r) * stride_x;
            let y2 = (gy as f32 + 0.5 + b) * stride_y;
            let [nx1, ny1, nx2, ny2] = letterbox.unmap_box_normalized(x1, y1, x2, y2);
            if nx2 > nx1 && ny2 > ny1 {
                out.push(Detection {
                    class_id: best_cls as u16,
                    score,
                    x1: nx1,
                    y1: ny1,
                    x2: nx2,
                    y2: ny2,
                });
            }
        }
    }
}

#[inline]
fn sigmoid(x: f32) -> f32 {
    1.0 / (1.0 + (-x).exp())
}

#[inline]
fn dfl_expectation(data: &[f32], ch_base: usize, reg_max: usize, hw: usize, cell: usize) -> f32 {
    let mut max_v = f32::NEG_INFINITY;
    for k in 0..reg_max {
        let v = data[(ch_base + k) * hw + cell];
        if v > max_v {
            max_v = v;
        }
    }
    let mut sum_exp = 0.0f32;
    let mut weighted = 0.0f32;
    for k in 0..reg_max {
        let e = (data[(ch_base + k) * hw + cell] - max_v).exp();
        sum_exp += e;
        weighted += (k as f32) * e;
    }
    if sum_exp > 0.0 {
        weighted / sum_exp
    } else {
        0.0
    }
}

fn box_iou(a: &Detection, b: &Detection) -> f32 {
    let ix1 = a.x1.max(b.x1);
    let iy1 = a.y1.max(b.y1);
    let ix2 = a.x2.min(b.x2);
    let iy2 = a.y2.min(b.y2);
    let iw = (ix2 - ix1).max(0.0);
    let ih = (iy2 - iy1).max(0.0);
    let inter = iw * ih;
    if inter <= 0.0 {
        return 0.0;
    }
    let area_a = (a.x2 - a.x1).max(0.0) * (a.y2 - a.y1).max(0.0);
    let area_b = (b.x2 - b.x1).max(0.0) * (b.y2 - b.y1).max(0.0);
    let union = area_a + area_b - inter;
    if union > 0.0 { inter / union } else { 0.0 }
}

fn class_aware_nms(
    mut candidates: Vec<Detection>,
    iou_threshold: f32,
    max_detections: usize,
) -> Vec<Detection> {
    candidates.sort_by(|a, b| b.score.total_cmp(&a.score));
    let mut kept: Vec<Detection> = Vec::with_capacity(candidates.len().min(max_detections));
    for det in candidates {
        let suppressed = kept
            .iter()
            .any(|k| k.class_id == det.class_id && box_iou(k, &det) > iou_threshold);
        if !suppressed {
            kept.push(det);
            if kept.len() >= max_detections {
                break;
            }
        }
    }
    kept
}

#[cfg(test)]
mod tests {
    use super::*;

    type TestTensorSpec<'a> = (&'a str, u32, u16, u16, u16, u8, u8, f32);

    /// Helper to assemble a valid synthetic `.nvtm` v1 binary image for tests.
    fn build_test_nvtm(
        arena_size: u32,
        prog_off: u32,
        prog_bytes: &[u8],
        tensors: &[TestTensorSpec<'_>],
        relocs: &[u32],
    ) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&NVTM_MAGIC);
        out.extend_from_slice(&NVTM_VERSION_1.to_le_bytes());
        out.extend_from_slice(&arena_size.to_le_bytes());
        out.extend_from_slice(&prog_off.to_le_bytes());
        out.extend_from_slice(&(prog_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(&(tensors.len() as u32).to_le_bytes());
        out.extend_from_slice(&1u32.to_le_bytes()); // 1 blob (program)
        out.extend_from_slice(&(relocs.len() as u32).to_le_bytes());

        for &(name, off, c, h, w, elem_bytes, flags, scale) in tensors {
            let mut name_buf = [0u8; 32];
            let nb = name.as_bytes();
            name_buf[..nb.len()].copy_from_slice(nb);
            out.extend_from_slice(&name_buf);
            out.extend_from_slice(&off.to_le_bytes());
            out.extend_from_slice(&c.to_le_bytes());
            out.extend_from_slice(&h.to_le_bytes());
            out.extend_from_slice(&w.to_le_bytes());
            out.push(elem_bytes);
            out.push(flags);
            out.extend_from_slice(&scale.to_le_bytes());
        }

        // Program blob (4-byte aligned)
        out.extend_from_slice(&prog_off.to_le_bytes());
        out.extend_from_slice(&(prog_bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(prog_bytes);
        while (out.len() & 3) != 0 {
            out.push(0);
        }

        for &r in relocs {
            out.extend_from_slice(&r.to_le_bytes());
        }
        out
    }

    #[test]
    fn nvtm_v1_parser_validates_bounds_and_applies_relocations() {
        let mut prog = vec![0u8; 16];
        // u32 reloc at +0: initial value 0x100
        prog[0..4].copy_from_slice(&0x0000_0100u32.to_le_bytes());
        // u64 jump reloc at +8: initial value 0x200
        prog[8..16].copy_from_slice(&0x0000_0000_0000_0200u64.to_le_bytes());

        let bytes = build_test_nvtm(
            4096,
            0x40,
            &prog,
            &[
                (
                    "input",
                    0x100,
                    3,
                    4,
                    4,
                    1,
                    NVTM_TENSOR_FLAG_INPUT | NVTM_TENSOR_FLAG_PLANAR_RGB_U8,
                    1.0 / 255.0,
                ),
                ("output", 0x200, 4, 2, 2, 2, NVTM_TENSOR_FLAG_SIGNED, 0.01),
            ],
            &[0x40, NVTM_RELOC_JUMP_BIT | 0x48],
        );

        let model = NvtmModel::parse(&bytes).unwrap();
        assert_eq!(model.arena_size(), 4096);
        assert_eq!(model.input_tensor().name, "input");
        assert_eq!(
            model.input_tensor().input_format(),
            NvtmInputFormat::PlanarRgbU8
        );
        assert_eq!(model.output_tensors().len(), 1);

        let mut arena = vec![0u8; 4096];
        for b in model.blobs() {
            let off = b.arena_offset as usize;
            arena[off..off + b.data.len()].copy_from_slice(&b.data);
        }
        let pa = 0x0b00_0000u32;
        apply_nvtm_relocations(&mut arena, pa, model.relocations()).unwrap();
        assert_eq!(
            u32::from_le_bytes(arena[0x40..0x44].try_into().unwrap()),
            0x0b00_0100
        );
        assert_eq!(
            u64::from_le_bytes(arena[0x48..0x50].try_into().unwrap()),
            (u64::from(pa) << 8) + 0x200
        );

        // Reject bad magic, bad version, truncated buffer, and out-of-bounds relocation.
        assert!(NvtmModel::parse(b"NOPE").is_err());
        let mut bad_ver = bytes.clone();
        bad_ver[4] = 2;
        assert!(NvtmModel::parse(&bad_ver).is_err());
        assert!(NvtmModel::parse(&bytes[..bytes.len() - 4]).is_err());
        let bad_reloc = build_test_nvtm(
            256,
            0x10,
            &[0u8; 16],
            &[
                ("in", 0x20, 3, 2, 2, 1, NVTM_TENSOR_FLAG_INPUT, 1.0),
                ("out", 0x40, 1, 2, 2, 2, NVTM_TENSOR_FLAG_SIGNED, 0.1),
            ],
            &[NVTM_RELOC_JUMP_BIT | 252], // 252 + 8 > 256
        );
        assert!(NvtmModel::parse(&bad_reloc).is_err());
    }

    #[test]
    fn npu_engine_lifecycle_relocation_inference_and_drop_cleanup() {
        let nvtm = build_test_nvtm(
            8192,
            0x40,
            &[0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0],
            &[
                (
                    "images",
                    0x200,
                    3,
                    8,
                    8,
                    1,
                    NVTM_TENSOR_FLAG_INPUT | NVTM_TENSOR_FLAG_PLANAR_RGB_U8,
                    1.0 / 255.0,
                ),
                ("out0", 0x1000, 2, 2, 2, 2, NVTM_TENSOR_FLAG_SIGNED, 0.25),
            ],
            &[0x40],
        );

        let transport = MockNpuTransport::new();
        // Inject quantized i16 values `[4, -8, 12, ...]` at output tensor offset `0x1000`.
        transport.set_trigger_hook(|arena| {
            let vals: [i16; 8] = [4, -8, 12, 0, 20, -4, 8, 16];
            for (i, v) in vals.iter().enumerate() {
                let off = 0x1000 + i * 2;
                arena[off..off + 2].copy_from_slice(&v.to_le_bytes());
            }
            Ok(())
        });

        {
            let mut engine = NpuEngine::from_bytes(transport.clone(), &nvtm).unwrap();
            assert_eq!(transport.active_arenas(), 1);
            assert!(transport.is_device_open());
            let head = transport.last_ll_head().expect("AiLlHead captured");
            assert_eq!(head.mode, KDRV_AI_MODE_LL);
            assert_eq!(head.parm_addr_kva, 0xc800_0040);
            assert_eq!(head.parm_size, 8);
            assert_eq!(head.engine, AI_ENGINE_CNN0);

            // Feed synthetic 16x16 NV12 frame (`Y=200`, `U=128`, `V=128` -> light grey).
            let y_plane = vec![200u8; 16 * 16];
            let uv_plane = vec![128u8; 16 * 8];
            let (outputs, tf) = engine
                .infer_nv12(&y_plane, &uv_plane, 16, 16, 16, 16, 500)
                .unwrap();
            assert_eq!(tf.dst_w, 8);
            assert_eq!(tf.dst_h, 8);
            assert_eq!(outputs.len(), 1);
            assert_eq!(outputs[0].name, "out0");
            assert_eq!(
                outputs[0].data,
                vec![1.0, -2.0, 3.0, 0.0, 5.0, -1.0, 2.0, 4.0]
            );
        }

        // Verify strict `13` §4 teardown order and 0 leaked arenas.
        assert_eq!(transport.active_arenas(), 0);
        assert!(!transport.is_device_open());
        let ops = transport.ops();
        let n = ops.len();
        assert_eq!(ops[n - 4], MockNpuOp::CloseEngine(AI_ENGINE_CNN0));
        assert_eq!(ops[n - 3], MockNpuOp::EngUninit);
        assert_eq!(ops[n - 2], MockNpuOp::CloseDevice);
        assert!(matches!(ops[n - 1], MockNpuOp::FreeArena(_)));
    }

    #[test]
    fn yolov8_dfl_sigmoid_and_class_aware_nms_decodes_synthetic_tensors() {
        // 320x320 input, stride-32 feature map (10x10), split box (64 ch, reg_max=16) + cls (3 ch).
        let h = 10usize;
        let w = 10usize;
        let hw = h * w;
        let reg_max = 16usize;
        let mut box_data = vec![0.0f32; 4 * reg_max * hw];
        let mut cls_data = vec![-10.0f32; 3 * hw];

        // Helper to put a sharp DFL distribution centered at bin `k` for `(gx, gy)`.
        let set_box =
            |buf: &mut [f32], gx: usize, gy: usize, l: usize, t: usize, r: usize, b: usize| {
                let cell = gy * w + gx;
                for (side, bin) in [l, t, r, b].iter().enumerate() {
                    for k in 0..reg_max {
                        buf[(side * reg_max + k) * hw + cell] =
                            if k == *bin { 20.0 } else { -20.0 };
                    }
                }
            };

        // Detection A (class 0 "person", score ~0.95): cell (4, 5) with l=2,t=2,r=2,b=2
        // -> box [(4.5-2)*32, (5.5-2)*32, (4.5+2)*32, (5.5+2)*32] = [80, 112, 208, 240]
        set_box(&mut box_data, 4, 5, 2, 2, 2, 2);
        cls_data[5 * w + 4] = 3.0; // sigmoid(3.0) ~= 0.9526

        // Duplicate Detection A' (class 0, lower score ~0.82) overlapping heavily -> suppressed by NMS
        set_box(&mut box_data, 5, 5, 3, 2, 1, 2); // exact same [80, 112, 208, 240] box!
        cls_data[5 * w + 5] = 1.5;

        // Detection B (class 2 "car", score ~0.88) overlapping same box -> KEPT (class-aware NMS!)
        cls_data[2 * hw + (5 * w + 5)] = 2.0; // sigmoid(2.0) ~= 0.8808

        let outputs = vec![
            OutputTensorData {
                name: "dfl_s32".into(),
                c: 64,
                h,
                w,
                data: box_data,
            },
            OutputTensorData {
                name: "cls_s32".into(),
                c: 3,
                h,
                w,
                data: cls_data,
            },
        ];

        let tf = LetterboxTransform::compute(320, 320, 320, 320).unwrap();
        let dets = decode_yolov8_outputs(&outputs, 320, 320, &tf, YoloV8DecodeConfig::default());
        assert_eq!(dets.len(), 2);

        // First: class 0 person (`score > 0.95`), exact normalized box `[0.25, 0.35, 0.65, 0.75]`.
        assert_eq!(dets[0].class_id, 0);
        assert!(dets[0].score > 0.95);
        assert!((dets[0].x1 - 0.25).abs() < 1e-3);
        assert!((dets[0].y1 - 0.35).abs() < 1e-3);
        assert!((dets[0].x2 - 0.65).abs() < 1e-3);
        assert!((dets[0].y2 - 0.75).abs() < 1e-3);

        // Second: class 2 car (`score > 0.88`), kept despite identical box because class differs.
        assert_eq!(dets[1].class_id, 2);
        assert!(dets[1].score > 0.88);
    }

    #[test]
    fn high_bit_vb_pool_handle_accepted_and_subpage_pa_aligned_for_mmap() {
        // Real ARMv7 kernel VA pool handle (`0x88b2_e720`, bit 31 set -> negative as i32) must be valid.
        let kva_pool = 0x88b2_e720_u32 as i32;
        assert!(kva_pool < 0);
        assert!(!nvt_hdal_sys::is_invalid_vb_pool(kva_pool));
        assert!(!nvt_hdal_sys::is_invalid_vb_pool(0xc000_0040_u32 as i32));
        // Invalid sentinel / error handles must still be rejected.
        assert!(nvt_hdal_sys::is_invalid_vb_pool(0));
        assert!(nvt_hdal_sys::is_invalid_vb_pool(-1));
        assert!(nvt_hdal_sys::is_invalid_vb_pool(-libc::ENOMEM));

        // Sub-page physical address (e.g. 64 B or 2 KiB offset) rounds map base down to 4 KiB
        // and expands map_len to cover `[page_off, page_off + alloc_len)` in whole pages.
        assert_eq!(
            align_arena_mmap_range(0x0b00_0000, 4096),
            (0x0b00_0000, 0, 4096)
        );
        assert_eq!(
            align_arena_mmap_range(0x0b00_0040, 4096),
            (0x0b00_0000, 0x40, 8192)
        );
        assert_eq!(
            align_arena_mmap_range(0x0b00_0800, 4_644_864),
            (0x0b00_0000, 0x800, 4_648_960)
        );
    }

    #[test]
    fn nv12_to_planar_rgb_1to1_fast_path_preserves_letterbox_and_pixels() {
        let (sw, sh, dw, dh) = (8u32, 6u32, 8u32, 10u32);
        let y = vec![200u8; (sw * sh) as usize];
        let uv = vec![128u8; (sw * (sh / 2)) as usize];
        let mut rgb = vec![0u8; (3 * dw * dh) as usize];
        let tf = nv12_to_planar_rgb_u8(&y, &uv, sw, sh, sw, sw, dw, dh, &mut rgb).unwrap();
        assert_eq!((tf.scaled_w, tf.scaled_h, tf.pad_x, tf.pad_y), (8, 6, 0, 2));
        let plane = (dw * dh) as usize;
        // Top letterbox rows 0..2 and bottom rows 8..10 must be grey 114.
        assert_eq!(rgb[0], 114);
        assert_eq!(rgb[9 * dw as usize], 114);
        // Active rows 2..8 must convert Y=200, U=V=128 -> R=G=B=200.
        assert_eq!(rgb[2 * dw as usize], 200);
        assert_eq!(rgb[plane + 2 * dw as usize], 200);
        assert_eq!(rgb[2 * plane + 2 * dw as usize], 200);
    }

    #[test]
    fn zero_input_self_test_detects_deterministic_and_nondeterministic_outputs() {
        let nvtm = build_test_nvtm(
            8192,
            0x40,
            &[0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0],
            &[
                (
                    "images",
                    0x200,
                    3,
                    4,
                    4,
                    1,
                    NVTM_TENSOR_FLAG_INPUT | NVTM_TENSOR_FLAG_PLANAR_RGB_U8,
                    1.0 / 255.0,
                ),
                ("p2c", 0x1000, 8, 2, 2, 2, NVTM_TENSOR_FLAG_SIGNED, 0.001),
            ],
            &[0x40],
        );

        let transport = MockNpuTransport::new();
        transport.set_trigger_hook(|arena| {
            for i in 0..32 {
                let off = 0x1000 + i * 2;
                arena[off..off + 2].copy_from_slice(&(-5000i16 + i as i16).to_le_bytes());
            }
            Ok(())
        });
        let mut engine = NpuEngine::from_bytes(transport.clone(), &nvtm).unwrap();
        assert!(engine.run_zero_input_self_test().unwrap());

        let counter = std::sync::Arc::new(std::sync::atomic::AtomicI16::new(0));
        let c2 = std::sync::Arc::clone(&counter);
        transport.set_trigger_hook(move |arena| {
            let n = c2.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            arena[0x1000..0x1002].copy_from_slice(&n.to_le_bytes());
            Ok(())
        });
        assert!(!engine.run_zero_input_self_test().unwrap());
    }
}
