//! Constant-RAM streaming `.pak` OTA flasher targeting `/dev/mtd9` (`download`)
//! for U-Boot `upgrade all 0x1800000 0x2480000`.
//!
//! Implements the exact verified `[V]` staging protocol from `abi-spec/01-system.md`:
//! 1. Read & validate the 1,552 B (`0x610`) `.pak` header BEFORE touching `/dev/mtd9`.
//! 2. Erase `/dev/mtd9` (`flash_eraseall`) so PEB 0 is `0xFF` (safe on power loss).
//! 3. Stream each active partition payload in 64 KiB chunks to `/dev/mtd9` starting at
//!    offset `0x0010_0000` (128 KiB PEB-aligned, bad-block-aware via `MEMGETBADBLOCK`),
//!    computing both the whole-`.pak` CRC32 and per-slot 4 B-aligned `0xFF`-padded CRC32s.
//! 4. On CRC32 mismatch, truncation, or write error: immediately re-erase `/dev/mtd9`
//!    so U-Boot never touches flash on next reboot, and return an error.
//! 5. ONLY after whole-`.pak` CRC32 succeeds: write the `"SPUB"` `upgrade_info_t`
//!    descriptor block to `/dev/mtd9` PEB 0 (`0x0000_0000`) LAST.

use std::fs::File;
#[cfg(test)]
use std::fs::OpenOptions;
use std::io::{self, Read, Write};
#[cfg(test)]
use std::io::{Seek, SeekFrom};
use std::os::fd::AsRawFd;
use std::os::unix::fs::FileTypeExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use nvt_pak::{
    ActiveSlotLayout, MTD9_FLASH_BASE, MTD9_PARTITION_SIZE, MTD9_PAYLOAD_OFFSET, NAND_PEB_SIZE,
    PAK_HEADER_SIZE, StreamingPakVerifier,
};

/// Fixed 64 KiB streaming chunk size (constant RAM for 25+ MiB `.pak` on 75 MiB host).
const STREAM_CHUNK_BYTES: usize = 64 * 1024;

/// Linux MTD `MEMGETBADBLOCK` ioctl (`_IOW('M', 11, __kernel_loff_t)`).
const MEMGETBADBLOCK: libc::c_ulong = 0x4008_4d0b;

/// Successful OTA staging summary returned by `POST /api/v1/ota/pak`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OtaOutcome {
    pub crc32: u32,
    pub bytes: u64,
    pub partitions: usize,
}

/// Categorized OTA failure mapped directly to HTTP status codes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OtaError {
    BadRequest(String),
    PayloadTooLarge(String),
    Internal(String),
}

/// Validate `Content-Length` before starting an OTA stream.
pub fn validate_ota_content_length(content_length: u64) -> Result<(), OtaError> {
    if content_length <= PAK_HEADER_SIZE as u64 {
        return Err(OtaError::BadRequest(format!(
            "Content-Length ({content_length}) must exceed PAK header size ({PAK_HEADER_SIZE})"
        )));
    }
    if content_length > u64::from(MTD9_PARTITION_SIZE) {
        return Err(OtaError::PayloadTooLarge(format!(
            "Content-Length ({content_length}) exceeds mtd9 limit ({MTD9_PARTITION_SIZE} bytes)"
        )));
    }
    Ok(())
}

/// Stream, verify, and atomically stage a v1 `.pak` from `reader` into a live Linux
/// MTD character device (`mtd9_path`, e.g. `/dev/mtd9`).
///
/// Strictly requires `mtd9_path` to be a real Linux character device; regular or
/// nonexistent paths are rejected without modifying the filesystem.
pub fn stage_ota_pak<R: Read + ?Sized>(
    mtd9_path: &Path,
    content_length: u64,
    reader: &mut R,
) -> Result<OtaOutcome, OtaError> {
    let mut sink = open_live_mtd_sink(mtd9_path)?;
    stage_ota_pak_with_sink(&mut *sink, mtd9_path, content_length, reader)
}

/// Test-only helper that stages a `.pak` into a regular file using `FileTestSink`.
#[cfg(test)]
pub fn stage_ota_pak_to_file_for_test<R: Read + ?Sized>(
    file_path: &Path,
    content_length: u64,
    reader: &mut R,
) -> Result<OtaOutcome, OtaError> {
    let mut sink = FileTestSink {
        path: file_path.to_path_buf(),
        bad_peb0: false,
    };
    stage_ota_pak_with_sink(&mut sink, file_path, content_length, reader)
}

fn stage_ota_pak_with_sink<R: Read + ?Sized>(
    sink: &mut dyn OtaSink,
    target_label: &Path,
    content_length: u64,
    reader: &mut R,
) -> Result<OtaOutcome, OtaError> {
    validate_ota_content_length(content_length)?;

    // 1. Read and validate the 1,552 B `.pak` header BEFORE erasing/touching mtd9!
    let mut header_buf = [0u8; PAK_HEADER_SIZE];
    read_exact_or_bad_req(reader, &mut header_buf, "truncated PAK header")?;

    let verifier = StreamingPakVerifier::new(&header_buf, content_length)
        .map_err(|e| OtaError::BadRequest(format!("invalid PAK header: {e}")))?;

    let layouts: Vec<ActiveSlotLayout> = verifier.active_layouts().into_iter().cloned().collect();
    if layouts.is_empty() {
        return Err(OtaError::BadRequest(
            "PAK contains no active partitions".to_owned(),
        ));
    }

    // Verify PEB 0 is readable and NOT bad before erasing mtd9 (also fails fast if
    // the char device does not support MTD `MEMGETBADBLOCK`).
    sink.ensure_peb0_good()
        .map_err(|e| OtaError::Internal(format!("mtd9 PEB 0 check failed: {e}")))?;

    // 2. Erase mtd9 FIRST so PEB 0 is 0xFF (safe against power loss mid-upload).
    sink.erase_all()
        .map_err(|e| OtaError::Internal(format!("erase {}: {e}", target_label.display())))?;

    // 3. Stream active partition payloads sequentially starting at mtd9 + 0x100000.
    //    Any chunk writer created inside `stream_payloads_and_commit` is dropped (and
    //    reaped via `Drop`) strictly BEFORE this function returns an `Err` and runs
    //    `sink.erase_all()`.
    let result = stream_payloads_and_commit(sink, &layouts, verifier, reader);
    if let Err(err) = result {
        // CRITICAL SAFETY: re-erase mtd9 on ANY error so U-Boot will NOT touch flash on reboot.
        if let Err(erase_err) = sink.erase_all() {
            eprintln!(
                "argus-rl: CRITICAL: failed to re-erase {} after OTA error: {erase_err}",
                target_label.display()
            );
        }
        return Err(err);
    }
    result
}

fn stream_payloads_and_commit<R: Read + ?Sized>(
    sink: &mut dyn OtaSink,
    layouts: &[ActiveSlotLayout],
    mut verifier: StreamingPakVerifier,
    reader: &mut R,
) -> Result<OtaOutcome, OtaError> {
    let mut chunk_buf = vec![0u8; STREAM_CHUNK_BYTES];
    let mut mtd9_cursor = MTD9_PAYLOAD_OFFSET;
    let mut actual_flash_starts = Vec::with_capacity(layouts.len());

    for layout in layouts {
        // Advance past any bad PEBs before starting this partition.
        let start_rel = sink
            .next_good_peb(mtd9_cursor)
            .map_err(|e| OtaError::Internal(format!("bad-block scan failed: {e}")))?;
        let needed_pebs = layout.peb_span / NAND_PEB_SIZE;
        let next_cursor = sink
            .plan_good_peb_end(start_rel, needed_pebs)
            .map_err(|e| OtaError::BadRequest(format!("mtd9 space exhausted: {e}")))?;

        let mut writer = sink
            .begin_write_at(start_rel)
            .map_err(|e| OtaError::Internal(format!("start mtd9 write at 0x{start_rel:x}: {e}")))?;

        let mut remaining = layout.size as usize;
        while remaining > 0 {
            let want = remaining.min(chunk_buf.len());
            let n = reader
                .read(&mut chunk_buf[..want])
                .map_err(|e| OtaError::BadRequest(format!("OTA stream read failed: {e}")))?;
            if n == 0 {
                let _ = writer.abort();
                return Err(OtaError::BadRequest(format!(
                    "truncated PAK payload in slot '{}' ({remaining} bytes missing)",
                    layout.name
                )));
            }
            verifier
                .feed(&chunk_buf[..n])
                .map_err(|e| OtaError::BadRequest(format!("PAK validation failed: {e}")))?;
            writer
                .write_chunk(&chunk_buf[..n])
                .map_err(|e| OtaError::Internal(format!("mtd9 write failed: {e}")))?;
            remaining -= n;
        }

        // Pad 1..3 trailing bytes with 0xFF if unaligned to 4 bytes (matching U-Boot CRC32).
        let pad_bytes = (layout.aligned_size - layout.size) as usize;
        if pad_bytes > 0 {
            let ff = [0xffu8; 4];
            writer
                .write_chunk(&ff[..pad_bytes])
                .map_err(|e| OtaError::Internal(format!("mtd9 align pad failed: {e}")))?;
        }

        writer
            .finish()
            .map_err(|e| OtaError::Internal(format!("mtd9 flush failed: {e}")))?;

        actual_flash_starts.push(MTD9_FLASH_BASE + start_rel);
        mtd9_cursor = next_cursor;
    }

    // 4. Verify whole-file un-inverted IEEE 802.3 CRC32 and exact byte count!
    let verified = verifier
        .finish()
        .map_err(|e| OtaError::BadRequest(format!("PAK CRC32/length verification failed: {e}")))?;

    // 5. Build exact U-Boot `"SPUB"` upgrade_info_t and write it to mtd9 PEB 0 LAST!
    //    Re-verify PEB 0 is not bad right before committing `"SPUB"`.
    sink.ensure_peb0_good()
        .map_err(|e| OtaError::Internal(format!("mtd9 PEB 0 bad-block check failed: {e}")))?;

    let upgrade_info = verified
        .build_upgrade_info_with_starts(&actual_flash_starts)
        .map_err(|e| OtaError::Internal(format!("build upgrade_info_t: {e}")))?;
    let spub_bytes = upgrade_info
        .to_bytes()
        .map_err(|e| OtaError::Internal(format!("serialize upgrade_info_t: {e}")))?;

    let mut peb0_writer = sink
        .begin_write_at(0)
        .map_err(|e| OtaError::Internal(format!("start mtd9 PEB 0 write: {e}")))?;
    peb0_writer
        .write_chunk(&spub_bytes)
        .map_err(|e| OtaError::Internal(format!("write upgrade_info_t to PEB 0: {e}")))?;
    peb0_writer
        .finish()
        .map_err(|e| OtaError::Internal(format!("commit upgrade_info_t to PEB 0: {e}")))?;

    Ok(OtaOutcome {
        crc32: verified.computed_crc32,
        bytes: verified.total_size,
        partitions: verified.partitions.len(),
    })
}

fn read_exact_or_bad_req<R: Read + ?Sized>(
    reader: &mut R,
    buf: &mut [u8],
    msg: &str,
) -> Result<(), OtaError> {
    let mut filled = 0usize;
    while filled < buf.len() {
        match reader.read(&mut buf[filled..]) {
            Ok(0) => return Err(OtaError::BadRequest(msg.to_owned())),
            Ok(n) => filled += n,
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(e) => return Err(OtaError::BadRequest(format!("{msg}: {e}"))),
        }
    }
    Ok(())
}

trait OtaChunkWriter {
    fn write_chunk(&mut self, data: &[u8]) -> io::Result<()>;
    fn finish(self: Box<Self>) -> io::Result<()>;
    fn abort(self: Box<Self>) -> io::Result<()>;
}

trait OtaSink {
    fn erase_all(&mut self) -> io::Result<()>;
    fn ensure_peb0_good(&self) -> io::Result<()>;
    fn next_good_peb(&self, rel_offset: u32) -> io::Result<u32>;
    fn plan_good_peb_end(&self, start_rel: u32, good_pebs_needed: u32) -> io::Result<u32>;
    fn begin_write_at(&mut self, rel_offset: u32) -> io::Result<Box<dyn OtaChunkWriter + '_>>;
}

fn open_live_mtd_sink(path: &Path) -> Result<Box<dyn OtaSink>, OtaError> {
    let meta = std::fs::metadata(path).map_err(|e| {
        OtaError::Internal(format!("OTA target {} unavailable: {e}", path.display()))
    })?;
    if !meta.file_type().is_char_device() {
        return Err(OtaError::Internal(format!(
            "OTA target {} is not an MTD character device",
            path.display()
        )));
    }
    Ok(Box::new(MtdNandSink {
        path: path.to_path_buf(),
    }))
}

// ---------------------------------------------------------------------------
// Live `/dev/mtd9` SPI-NAND sink (`flash_eraseall` + `MEMGETBADBLOCK` + `nandwrite`)
// ---------------------------------------------------------------------------

struct MtdNandSink {
    path: PathBuf,
}

impl MtdNandSink {
    fn is_bad_block(&self, rel_offset: u32) -> io::Result<bool> {
        let file = File::open(&self.path)?;
        let mut off: i64 = i64::from(rel_offset);
        // SAFETY: `MEMGETBADBLOCK` takes `*const i64` (`loff_t`) and returns 0 (good),
        // > 0 (bad), or -1 on error. Never swallow `ENOTTY`/`EOPNOTSUPP` on a live
        // MTD char device — an unsupported ioctl means the target is not a NAND MTD.
        let rc = unsafe { libc::ioctl(file.as_raw_fd(), MEMGETBADBLOCK as _, &mut off) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(rc > 0)
    }
}

struct NandwriteChunkWriter {
    child: std::process::Child,
    stdin: Option<std::process::ChildStdin>,
    reaped: bool,
}

impl NandwriteChunkWriter {
    fn terminate_and_reap(&mut self) {
        self.stdin.take();
        if !self.reaped {
            let _ = self.child.kill();
            let _ = self.child.wait();
            self.reaped = true;
        }
    }
}

impl Drop for NandwriteChunkWriter {
    fn drop(&mut self) {
        self.terminate_and_reap();
    }
}

impl OtaChunkWriter for NandwriteChunkWriter {
    fn write_chunk(&mut self, data: &[u8]) -> io::Result<()> {
        let stdin = self
            .stdin
            .as_mut()
            .ok_or_else(|| io::Error::other("nandwrite stdin closed"))?;
        stdin.write_all(data)
    }

    fn finish(mut self: Box<Self>) -> io::Result<()> {
        if let Some(mut stdin) = self.stdin.take() {
            stdin.flush()?;
        }
        let mut stderr_buf = Vec::new();
        if let Some(stderr) = self.child.stderr.take() {
            let _ = stderr.take(4096).read_to_end(&mut stderr_buf);
        }
        let status = self.child.wait()?;
        self.reaped = true;
        if !status.success() {
            let stderr_msg = String::from_utf8_lossy(&stderr_buf);
            let detail = stderr_msg.trim();
            if detail.is_empty() {
                return Err(io::Error::other(format!("nandwrite exited with {status}")));
            }
            return Err(io::Error::other(format!(
                "nandwrite exited with {status}: {detail}"
            )));
        }
        Ok(())
    }

    fn abort(mut self: Box<Self>) -> io::Result<()> {
        self.terminate_and_reap();
        Ok(())
    }
}

impl OtaSink for MtdNandSink {
    fn erase_all(&mut self) -> io::Result<()> {
        let bin = resolve_busybox_tool("/usr/sbin/flash_eraseall", "flash_eraseall");
        let output = Command::new(bin)
            .arg(&self.path)
            .stdin(Stdio::null())
            .output()?;
        if !output.status.success() {
            let stderr = String::from_utf8_lossy(&output.stderr);
            return Err(io::Error::other(format!(
                "flash_eraseall failed ({}): {}",
                output.status,
                stderr.trim()
            )));
        }
        Ok(())
    }

    fn ensure_peb0_good(&self) -> io::Result<()> {
        if self.is_bad_block(0)? {
            return Err(io::Error::other(
                "mtd9 PEB 0 is marked bad; refusing to write SPUB header",
            ));
        }
        Ok(())
    }

    fn next_good_peb(&self, mut rel_offset: u32) -> io::Result<u32> {
        while rel_offset < MTD9_PARTITION_SIZE {
            if !self.is_bad_block(rel_offset)? {
                return Ok(rel_offset);
            }
            rel_offset = rel_offset
                .checked_add(NAND_PEB_SIZE)
                .ok_or_else(|| io::Error::other("mtd9 offset overflow"))?;
        }
        Err(io::Error::other("no good PEBs remaining in mtd9"))
    }

    fn plan_good_peb_end(&self, start_rel: u32, good_pebs_needed: u32) -> io::Result<u32> {
        let mut cursor = start_rel;
        let mut found = 0u32;
        while found < good_pebs_needed {
            if cursor >= MTD9_PARTITION_SIZE {
                return Err(io::Error::other("payload exceeds usable good PEBs in mtd9"));
            }
            if !self.is_bad_block(cursor)? {
                found += 1;
            }
            cursor = cursor
                .checked_add(NAND_PEB_SIZE)
                .ok_or_else(|| io::Error::other("mtd9 offset overflow"))?;
        }
        Ok(cursor)
    }

    fn begin_write_at(&mut self, rel_offset: u32) -> io::Result<Box<dyn OtaChunkWriter + '_>> {
        let bin = resolve_busybox_tool("/usr/sbin/nandwrite", "nandwrite");
        let start_arg = format!("0x{rel_offset:x}");
        let mut child = Command::new(bin)
            .args(["-p", "-s", &start_arg])
            .arg(&self.path)
            .arg("-")
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()?;
        let stdin = child.stdin.take();
        Ok(Box::new(NandwriteChunkWriter {
            child,
            stdin,
            reaped: false,
        }))
    }
}

fn resolve_busybox_tool(preferred: &'static str, fallback: &'static str) -> &'static str {
    if Path::new(preferred).is_file() {
        preferred
    } else {
        fallback
    }
}

// ---------------------------------------------------------------------------
// Regular-file test sink for host (`x86_64`) unit & HTTP E2E tests (test-only!)
// ---------------------------------------------------------------------------

#[cfg(test)]
struct FileTestSink {
    path: PathBuf,
    bad_peb0: bool,
}

#[cfg(test)]
struct FileChunkWriter {
    file: File,
}

#[cfg(test)]
impl OtaChunkWriter for FileChunkWriter {
    fn write_chunk(&mut self, data: &[u8]) -> io::Result<()> {
        self.file.write_all(data)
    }

    fn finish(mut self: Box<Self>) -> io::Result<()> {
        self.file.flush()?;
        self.file.sync_data()
    }

    fn abort(self: Box<Self>) -> io::Result<()> {
        Ok(())
    }
}

#[cfg(test)]
impl OtaSink for FileTestSink {
    fn erase_all(&mut self) -> io::Result<()> {
        let file = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(true)
            .open(&self.path)?;
        file.sync_data()
    }

    fn ensure_peb0_good(&self) -> io::Result<()> {
        if self.bad_peb0 {
            return Err(io::Error::other(
                "mtd9 PEB 0 is marked bad; refusing to write SPUB header",
            ));
        }
        Ok(())
    }

    fn next_good_peb(&self, rel_offset: u32) -> io::Result<u32> {
        if rel_offset >= MTD9_PARTITION_SIZE {
            return Err(io::Error::other("offset exceeds mtd9 size"));
        }
        Ok(rel_offset)
    }

    fn plan_good_peb_end(&self, start_rel: u32, good_pebs_needed: u32) -> io::Result<u32> {
        let span = good_pebs_needed
            .checked_mul(NAND_PEB_SIZE)
            .ok_or_else(|| io::Error::other("peb span overflow"))?;
        let end = start_rel
            .checked_add(span)
            .ok_or_else(|| io::Error::other("mtd9 offset overflow"))?;
        if end > MTD9_PARTITION_SIZE {
            return Err(io::Error::other("payload exceeds mtd9 capacity"));
        }
        Ok(end)
    }

    fn begin_write_at(&mut self, rel_offset: u32) -> io::Result<Box<dyn OtaChunkWriter + '_>> {
        let mut file = OpenOptions::new()
            .create(true)
            .write(true)
            .truncate(false)
            .open(&self.path)?;
        file.seek(SeekFrom::Start(u64::from(rel_offset)))?;
        Ok(Box::new(FileChunkWriter { file }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;
    use std::sync::{Arc, Mutex};

    use nvt_pak::{
        MTD9_PAYLOAD_FLASH_BASE, PakBuilder, PartitionSlot, UPGRADE_INFO_MAGIC, UpgradeInfo,
    };

    fn make_valid_app_pak() -> (Vec<u8>, Vec<u8>) {
        let mut app_ubi = vec![0xA5u8; 256 * 1024];
        app_ubi[..4].copy_from_slice(b"UBI#");
        let mut builder = PakBuilder::new();
        builder
            .set_partition(PartitionSlot::App, app_ubi.clone())
            .unwrap();
        let (pak, _) = builder.build_vec().unwrap();
        (pak, app_ubi)
    }

    #[test]
    fn stages_valid_app_pak_and_writes_spub_at_peb0() {
        let sink_path =
            std::env::temp_dir().join(format!("argus-rl-ota-ok-{}.bin", std::process::id()));
        let (pak, app_ubi) = make_valid_app_pak();
        let mut cursor = Cursor::new(&pak);

        let outcome =
            stage_ota_pak_to_file_for_test(&sink_path, pak.len() as u64, &mut cursor).unwrap();
        assert_eq!(outcome.bytes, pak.len() as u64);
        assert_eq!(outcome.partitions, 1);

        let staged = std::fs::read(&sink_path).unwrap();
        let info = UpgradeInfo::from_bytes(&staged).unwrap();
        assert_eq!(info.entries.len(), 1);
        assert_eq!(info.entries[0].name, "app");
        assert_eq!(info.entries[0].start, MTD9_PAYLOAD_FLASH_BASE);
        assert_eq!(info.entries[0].addr, 0x0148_0000);
        assert_eq!(info.entries[0].partition_size, 0x00b0_0000);
        assert_eq!(info.entries[0].size, app_ubi.len() as u32);
        assert_eq!(
            u32::from_le_bytes(staged[0..4].try_into().unwrap()),
            UPGRADE_INFO_MAGIC
        );

        let off = MTD9_PAYLOAD_OFFSET as usize;
        assert_eq!(&staged[off..off + app_ubi.len()], app_ubi.as_slice());

        let _ = std::fs::remove_file(&sink_path);
    }

    #[test]
    fn corrupt_crc_erases_sink_and_returns_bad_request() {
        let sink_path =
            std::env::temp_dir().join(format!("argus-rl-ota-badcrc-{}.bin", std::process::id()));
        let (mut pak, _) = make_valid_app_pak();
        // Flip one payload byte after header -> CRC32 mismatch at EOF.
        pak[PAK_HEADER_SIZE + 128] ^= 0x01;
        let mut cursor = Cursor::new(&pak);

        let err =
            stage_ota_pak_to_file_for_test(&sink_path, pak.len() as u64, &mut cursor).unwrap_err();
        assert!(matches!(err, OtaError::BadRequest(_)));
        // Sink MUST be erased to 0 bytes so no stale/partial data remains!
        assert_eq!(std::fs::metadata(&sink_path).unwrap().len(), 0);

        let _ = std::fs::remove_file(&sink_path);
    }

    #[test]
    fn truncated_stream_erases_sink_and_returns_bad_request() {
        let sink_path =
            std::env::temp_dir().join(format!("argus-rl-ota-trunc-{}.bin", std::process::id()));
        let (pak, _) = make_valid_app_pak();
        let full_len = pak.len() as u64;
        let truncated = &pak[..pak.len() - 1024];
        let mut cursor = Cursor::new(truncated);

        let err = stage_ota_pak_to_file_for_test(&sink_path, full_len, &mut cursor).unwrap_err();
        assert!(matches!(err, OtaError::BadRequest(_)));
        assert_eq!(std::fs::metadata(&sink_path).unwrap().len(), 0);

        let _ = std::fs::remove_file(&sink_path);
    }

    #[test]
    fn rejects_oversize_content_length() {
        let err = validate_ota_content_length(u64::from(MTD9_PARTITION_SIZE) + 1).unwrap_err();
        assert!(matches!(err, OtaError::PayloadTooLarge(_)));
    }

    #[test]
    fn live_stage_rejects_regular_file_and_non_mtd_char_device() {
        let (pak, _) = make_valid_app_pak();

        // Nonexistent path must NOT be created as a regular file.
        let missing =
            std::env::temp_dir().join(format!("argus-rl-ota-missing-{}.bin", std::process::id()));
        let _ = std::fs::remove_file(&missing);
        let mut cursor = Cursor::new(&pak);
        let err = stage_ota_pak(&missing, pak.len() as u64, &mut cursor).unwrap_err();
        assert!(matches!(err, OtaError::Internal(_)));
        assert!(
            !missing.exists(),
            "live OTA must never create a regular file"
        );

        // Regular file must be rejected as non-character-device.
        std::fs::write(&missing, b"existing").unwrap();
        let mut cursor = Cursor::new(&pak);
        let err = stage_ota_pak(&missing, pak.len() as u64, &mut cursor).unwrap_err();
        assert!(matches!(err, OtaError::Internal(_)));
        assert_eq!(std::fs::read(&missing).unwrap(), b"existing");
        let _ = std::fs::remove_file(&missing);

        // `/dev/null` is a char device, but `MEMGETBADBLOCK` returns ENOTTY and must
        // NOT be silently swallowed.
        let mut cursor = Cursor::new(&pak);
        let err = stage_ota_pak(Path::new("/dev/null"), pak.len() as u64, &mut cursor).unwrap_err();
        assert!(
            matches!(err, OtaError::Internal(ref msg) if msg.contains("PEB 0")),
            "expected PEB 0 MEMGETBADBLOCK failure on /dev/null, got {err:?}"
        );
    }

    #[test]
    fn rejects_bad_peb0_before_committing_spub() {
        let sink_path =
            std::env::temp_dir().join(format!("argus-rl-ota-badpeb0-{}.bin", std::process::id()));
        let _ = std::fs::remove_file(&sink_path);
        let (pak, _) = make_valid_app_pak();
        let mut cursor = Cursor::new(&pak);

        let mut sink = FileTestSink {
            path: sink_path.clone(),
            bad_peb0: true,
        };
        let err = stage_ota_pak_with_sink(&mut sink, &sink_path, pak.len() as u64, &mut cursor)
            .unwrap_err();
        assert!(
            matches!(err, OtaError::Internal(ref msg) if msg.contains("PEB 0")),
            "got {err:?}"
        );
        // Never touched/created sink because PEB 0 failed pre-erase check.
        assert!(!sink_path.exists());
    }

    #[test]
    fn nandwrite_chunk_writer_drop_kills_and_reaps_child_without_finish_or_abort() {
        let mut child = Command::new("/bin/sh")
            .args(["-c", "sleep 30"])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        let pid = child.id() as libc::pid_t;
        let stdin = child.stdin.take();

        {
            let _writer = NandwriteChunkWriter {
                child,
                stdin,
                reaped: false,
            };
            // Drop without calling `finish()` or `abort()` (simulating early `?` error).
        }

        // Process MUST be killed AND reaped (not even a zombie -> ESRCH).
        // SAFETY: `kill(pid, 0)` only checks process existence without sending a signal.
        let rc = unsafe { libc::kill(pid, 0) };
        let err = io::Error::last_os_error();
        assert_eq!(rc, -1, "child pid {pid} still alive after Drop");
        assert_eq!(
            err.raw_os_error(),
            Some(libc::ESRCH),
            "expected ESRCH (reaped), got {err}"
        );
    }

    #[test]
    fn chunk_writer_drops_strictly_before_error_re_erase() {
        struct RecordingWriter {
            events: Arc<Mutex<Vec<&'static str>>>,
            fail_on_write: bool,
        }
        impl Drop for RecordingWriter {
            fn drop(&mut self) {
                self.events.lock().unwrap().push("writer_drop");
            }
        }
        impl OtaChunkWriter for RecordingWriter {
            fn write_chunk(&mut self, _data: &[u8]) -> io::Result<()> {
                if self.fail_on_write {
                    Err(io::Error::other("simulated write failure"))
                } else {
                    Ok(())
                }
            }
            fn finish(self: Box<Self>) -> io::Result<()> {
                Ok(())
            }
            fn abort(self: Box<Self>) -> io::Result<()> {
                Ok(())
            }
        }

        struct RecordingSink {
            events: Arc<Mutex<Vec<&'static str>>>,
        }
        impl OtaSink for RecordingSink {
            fn erase_all(&mut self) -> io::Result<()> {
                self.events.lock().unwrap().push("erase_all");
                Ok(())
            }
            fn ensure_peb0_good(&self) -> io::Result<()> {
                Ok(())
            }
            fn next_good_peb(&self, rel_offset: u32) -> io::Result<u32> {
                Ok(rel_offset)
            }
            fn plan_good_peb_end(&self, start_rel: u32, good_pebs: u32) -> io::Result<u32> {
                Ok(start_rel + good_pebs * NAND_PEB_SIZE)
            }
            fn begin_write_at(
                &mut self,
                _rel_offset: u32,
            ) -> io::Result<Box<dyn OtaChunkWriter + '_>> {
                self.events.lock().unwrap().push("writer_start");
                Ok(Box::new(RecordingWriter {
                    events: Arc::clone(&self.events),
                    fail_on_write: true,
                }))
            }
        }

        let events = Arc::new(Mutex::new(Vec::new()));
        let mut sink = RecordingSink {
            events: Arc::clone(&events),
        };
        let (pak, _) = make_valid_app_pak();
        let mut cursor = Cursor::new(&pak);

        let err = stage_ota_pak_with_sink(
            &mut sink,
            Path::new("/dev/mtd9"),
            pak.len() as u64,
            &mut cursor,
        )
        .unwrap_err();
        assert!(matches!(err, OtaError::Internal(_)));
        assert_eq!(
            *events.lock().unwrap(),
            vec!["erase_all", "writer_start", "writer_drop", "erase_all"]
        );
    }
}
