//! Bounds-checked, wrap-aware mmap view over an HDAL encoder bitstream ring buffer.

use core::slice;
use std::io::Write;
use std::sync::Arc;

use nvt_hdal_sys::{HD_COMMON_MEM_MEM_TYPE_CACHE, HdVideoencBufInfo, is_mmap_failed};

use crate::backend::HdalBackend;
use crate::error::{HdalError, Result, check};

/// Zero-allocation byte view into a mapped encoder bitstream ring buffer.
///
/// Most packs are contiguous; if a pack wraps past the end of the ring buffer,
/// `Wrapped(tail, head)` exposes both segments without copying.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PackData<'a> {
    Contiguous(&'a [u8]),
    Wrapped(&'a [u8], &'a [u8]),
}

impl<'a> PackData<'a> {
    /// Total byte length across both chunks.
    #[inline]
    pub fn len(&self) -> usize {
        match *self {
            Self::Contiguous(a) => a.len(),
            Self::Wrapped(a, b) => a.len() + b.len(),
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    #[inline]
    pub fn is_wrapped(&self) -> bool {
        matches!(self, Self::Wrapped(_, _))
    }

    /// Returns `(first, second)` slices with `second` empty when contiguous.
    #[inline]
    pub fn as_slices(&self) -> (&'a [u8], &'a [u8]) {
        match *self {
            Self::Contiguous(a) => (a, &[]),
            Self::Wrapped(a, b) => (a, b),
        }
    }

    /// Copies up to `N` leading bytes into a stack array across any wrap boundary.
    #[inline]
    pub fn prefix<const N: usize>(&self) -> ([u8; N], usize) {
        let mut out = [0u8; N];
        let (a, b) = self.as_slices();
        let n1 = a.len().min(N);
        out[..n1].copy_from_slice(&a[..n1]);
        let rem = N - n1;
        let n2 = b.len().min(rem);
        out[n1..n1 + n2].copy_from_slice(&b[..n2]);
        (out, n1 + n2)
    }

    /// Copies bytes into `dst`, returning the number of bytes copied.
    #[inline]
    pub fn copy_to_slice(&self, dst: &mut [u8]) -> usize {
        let (a, b) = self.as_slices();
        let n1 = a.len().min(dst.len());
        dst[..n1].copy_from_slice(&a[..n1]);
        let rem = dst.len() - n1;
        let n2 = b.len().min(rem);
        dst[n1..n1 + n2].copy_from_slice(&b[..n2]);
        n1 + n2
    }

    /// Writes the full pack payload to `w` without intermediate heap allocation.
    pub fn write_to<W: Write>(&self, w: &mut W) -> std::io::Result<()> {
        let (a, b) = self.as_slices();
        w.write_all(a)?;
        if !b.is_empty() {
            w.write_all(b)?;
        }
        Ok(())
    }
}

/// RAII wrapper around `hd_common_mem_mmap` / `hd_common_mem_munmap` for an encoder ring buffer.
///
/// Crate-private (`pub(crate)`) so safe external callers can only read DMA slices through
/// RAII-pinned guards (`BitstreamGuard::pack_data`, `AudioBitstreamGuard::data`) whose lifetimes
/// guarantee the underlying kernel buffer stays pinned until `Drop`.
pub(crate) struct MmapRingBuf<B: HdalBackend> {
    backend: Arc<B>,
    phy_base: u32,
    vir_base: *mut u8,
    size: u32,
}

// SAFETY: The mapped DMA buffer is only read through shared `&self` slices while pinned
// by a live `BitstreamGuard` / `AudioBitstreamGuard` (or under `ctrl_lock` after `TRIG_SNAPSHOT`
// + `flush_cache_range`); `vir_base` is unmapped exclusively on `Drop`.
unsafe impl<B: HdalBackend> Send for MmapRingBuf<B> {}
unsafe impl<B: HdalBackend> Sync for MmapRingBuf<B> {}

impl<B: HdalBackend> MmapRingBuf<B> {
    /// Maps an encoder bitstream ring buffer described by `HdVideoencBufInfo`.
    pub(crate) fn map(backend: Arc<B>, info: HdVideoencBufInfo) -> Result<Self> {
        if info.buf_size == 0 || (info.buf_size as usize) > (isize::MAX as usize) {
            return Err(HdalError::InvalidConfig(
                "BUFINFO buf_size must be in 1..=isize::MAX",
            ));
        }
        let ptr = backend.common_mem_mmap(
            HD_COMMON_MEM_MEM_TYPE_CACHE,
            info.phy_addr,
            info.buf_size as usize,
        );
        if is_mmap_failed(ptr) {
            return Err(HdalError::MmapFailed {
                phy_addr: info.phy_addr,
                size: info.buf_size,
            });
        }
        Ok(Self {
            backend,
            phy_base: info.phy_addr,
            vir_base: ptr.cast::<u8>(),
            size: info.buf_size,
        })
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn phy_base(&self) -> u32 {
        self.phy_base
    }

    #[cfg(test)]
    #[inline]
    pub(crate) fn size(&self) -> u32 {
        self.size
    }

    /// Resolves `(phy_addr, len)` inside the ring buffer into a zero-allocation `PackData` view.
    ///
    /// Crate-private: callers MUST hold a live pinned buffer guard (`BitstreamGuard`,
    /// `AudioBitstreamGuard`, or serialized `ReusableSnapshotSlot`) for the entire lifetime of
    /// the returned `PackData` so hardware DMA cannot overwrite the slice while borrowed.
    ///
    /// Rejects addresses before `phy_base`, offsets at or past `size`, and lengths larger than
    /// the ring buffer itself. Note: `05` §4 `[V]` confirms `kflow_videoenc` packs do not wrap
    /// past `phy_addr + buf_size`, while wrap handling here remains as a defensive guard.
    pub(crate) fn slice(&self, phy_addr: u32, len: u32) -> Result<PackData<'_>> {
        if len == 0 {
            return Ok(PackData::Contiguous(&[]));
        }
        let offset = phy_addr
            .checked_sub(self.phy_base)
            .ok_or(HdalError::InvalidBitstream("pack phy_addr below ring base"))?;
        if offset >= self.size {
            return Err(HdalError::InvalidBitstream(
                "pack phy_addr outside ring buffer",
            ));
        }
        if len > self.size {
            return Err(HdalError::InvalidBitstream(
                "pack size exceeds ring buffer size",
            ));
        }

        let offset_usize = offset as usize;
        let len_usize = len as usize;
        let size_usize = self.size as usize;
        let tail_avail = size_usize - offset_usize;

        if len_usize <= tail_avail {
            // SAFETY: `offset_usize + len_usize <= size_usize`, within the live mmap region.
            let bytes =
                unsafe { slice::from_raw_parts(self.vir_base.add(offset_usize), len_usize) };
            Ok(PackData::Contiguous(bytes))
        } else {
            let head_len = len_usize - tail_avail;
            // SAFETY: `tail_avail` bytes from `offset_usize..size_usize`, then `head_len` bytes
            // from `0..head_len` (where `head_len < offset_usize` because `len_usize <= size_usize`).
            let tail =
                unsafe { slice::from_raw_parts(self.vir_base.add(offset_usize), tail_avail) };
            let head = unsafe { slice::from_raw_parts(self.vir_base, head_len) };
            Ok(PackData::Wrapped(tail, head))
        }
    }
    /// Flushes/invalidates CPU cache for `(phy_addr, len)` inside this cacheable (`mem_type = 0`)
    /// ring buffer, splitting cleanly across any wrap boundary.
    pub(crate) fn flush_cache_range(&self, phy_addr: u32, len: u32) -> Result<()> {
        if len == 0 {
            return Ok(());
        }
        let (first, second) = self.slice(phy_addr, len)?.as_slices();
        // SAFETY: `first` is a valid sub-slice of this mapped DMA buffer; length fits in `u32`
        // because `self.size` is `u32`.
        let rc = unsafe {
            self.backend
                .common_mem_flush_cache(first.as_ptr().cast_mut().cast(), first.len() as u32)
        };
        check("hd_common_mem_flush_cache", rc)?;
        if !second.is_empty() {
            let rc2 = unsafe {
                self.backend
                    .common_mem_flush_cache(second.as_ptr().cast_mut().cast(), second.len() as u32)
            };
            check("hd_common_mem_flush_cache(wrap)", rc2)?;
        }
        Ok(())
    }
}

impl<B: HdalBackend> Drop for MmapRingBuf<B> {
    fn drop(&mut self) {
        if !self.vir_base.is_null() {
            // SAFETY: `vir_base` was returned by `common_mem_mmap` with length `self.size`.
            let _ = unsafe {
                self.backend
                    .common_mem_munmap(self.vir_base.cast(), self.size as usize)
            };
            self.vir_base = core::ptr::null_mut();
        }
    }
}
