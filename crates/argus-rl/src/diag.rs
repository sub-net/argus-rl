//! Lightweight bounded diagnostics bundle for `GET /api/v1/diag`.
//!
//! Collects read-only procfs/sysfs/devicetree/SD/log/dmesg state in bounded RAM
//! so remote operators can debug the camera without UART or a network shell.

use std::fmt::Write as _;
use std::fs::{self, File};
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

/// Maximum bytes read from `/mnt/tmp/argus-rl.log` tail.
const LOG_TAIL_MAX_BYTES: u64 = 16 * 1024;

/// Maximum bytes read from kernel ring buffer (`SYSLOG_ACTION_READ_ALL`).
const DMESG_MAX_BYTES: usize = 16 * 1024;

/// Maximum bytes read from single procfs files (`/proc/cpuinfo`, `/proc/meminfo`, `/proc/mounts`).
const PROC_FILE_MAX_BYTES: usize = 16 * 1024;

/// `SYSLOG_ACTION_READ_ALL` (`klogctl(3, buf, len)`).
const SYSLOG_ACTION_READ_ALL: libc::c_int = 3;

/// Injectable paths for diagnostics collection (defaults match live camera rootfs).
#[derive(Debug, Clone)]
pub struct DiagPaths {
    pub proc_root: PathBuf,
    pub sys_root: PathBuf,
    pub isp_cfg_dir: PathBuf,
    pub sd_mount: PathBuf,
    pub para_env: PathBuf,
    pub log_file: PathBuf,
}

impl Default for DiagPaths {
    fn default() -> Self {
        Self {
            proc_root: PathBuf::from("/proc"),
            sys_root: PathBuf::from("/sys"),
            isp_cfg_dir: PathBuf::from("/usr"),
            sd_mount: PathBuf::from("/mnt/tmp/sd"),
            para_env: PathBuf::from("/mnt/para/argus-rl.env"),
            log_file: PathBuf::from("/mnt/tmp/argus-rl.log"),
        }
    }
}

/// Collect a bounded `text/plain` diagnostics snapshot of the device.
pub fn collect_diagnostics(paths: &DiagPaths) -> String {
    let mut out = String::with_capacity(8 * 1024);

    let _ = writeln!(out, "=== argus-rl diagnostics ===");

    append_text_section(
        &mut out,
        "/proc/sen_det/sen_name",
        &paths.proc_root.join("sen_det/sen_name"),
    );
    append_hex_section(
        &mut out,
        "/proc/device-tree/hdal-memory/media/reg",
        &paths.proc_root.join("device-tree/hdal-memory/media/reg"),
    );
    append_text_section(
        &mut out,
        "/sys/class/net/eth0/address",
        &paths.sys_root.join("class/net/eth0/address"),
    );
    append_text_section(
        &mut out,
        "/proc/net/fib_trie",
        &paths.proc_root.join("net/fib_trie"),
    );
    append_file_presence_section(&mut out, "/mnt/para/argus-rl.env", &paths.para_env);
    append_text_section(&mut out, "/proc/cpuinfo", &paths.proc_root.join("cpuinfo"));
    append_text_section(&mut out, "/proc/meminfo", &paths.proc_root.join("meminfo"));
    append_text_section(&mut out, "/proc/mounts", &paths.proc_root.join("mounts"));

    append_cfg_listing(&mut out, &paths.isp_cfg_dir);
    let sd_title = paths.sd_mount.display().to_string();
    let sd_argus_path = paths.sd_mount.join("argus-rl");
    let sd_argus_title = sd_argus_path.display().to_string();
    append_dir_listing(&mut out, &sd_title, &paths.sd_mount);
    append_dir_listing(&mut out, &sd_argus_title, &sd_argus_path);
    if paths.sd_mount == Path::new("/mnt/tmp/sd") && Path::new("/mnt/sd").is_dir() {
        append_dir_listing(&mut out, "/mnt/sd", Path::new("/mnt/sd"));
        append_dir_listing(&mut out, "/mnt/sd/argus-rl", Path::new("/mnt/sd/argus-rl"));
    }
    append_log_tail(&mut out, &paths.log_file);
    append_dmesg_tail(&mut out);

    out
}

/// Report ONLY presence and byte length via `stat(2)` metadata — NEVER reads file contents.
fn append_file_presence_section(out: &mut String, title: &str, path: &Path) {
    let _ = writeln!(out, "\n--- {title} ---");
    match fs::metadata(path) {
        Ok(meta) if meta.is_file() => {
            let _ = writeln!(out, "present ({} bytes)", meta.len());
        }
        Ok(_) => {
            let _ = writeln!(out, "absent (not a regular file)");
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let _ = writeln!(out, "absent");
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

fn append_text_section(out: &mut String, title: &str, path: &Path) {
    let _ = writeln!(out, "\n--- {title} ---");
    match read_capped(path, PROC_FILE_MAX_BYTES) {
        Ok(bytes) => {
            let text = String::from_utf8_lossy(&bytes);
            out.push_str(text.trim_end());
            out.push('\n');
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

fn append_hex_section(out: &mut String, title: &str, path: &Path) {
    let _ = writeln!(out, "\n--- {title} ---");
    match read_capped(path, 256) {
        Ok(bytes) => {
            for (i, b) in bytes.iter().enumerate() {
                if i > 0 {
                    out.push(if i % 16 == 0 { '\n' } else { ' ' });
                }
                let _ = write!(out, "{b:02x}");
            }
            out.push('\n');
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

fn append_cfg_listing(out: &mut String, dir: &Path) {
    let _ = writeln!(out, "\n--- {}/*.cfg ---", dir.display());
    match fs::read_dir(dir) {
        Ok(entries) => {
            let mut items: Vec<(String, u64)> = Vec::new();
            for entry in entries.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                if name.ends_with(".cfg") {
                    let size = entry.metadata().map(|m| m.len()).unwrap_or(0);
                    items.push((name, size));
                }
            }
            items.sort_by(|a, b| a.0.cmp(&b.0));
            if items.is_empty() {
                let _ = writeln!(out, "(none)");
            } else {
                for (name, size) in items {
                    let _ = writeln!(out, "{name}\t{size} B");
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

fn append_dir_listing(out: &mut String, title: &str, dir: &Path) {
    let _ = writeln!(out, "\n--- {title} ---");
    match fs::read_dir(dir) {
        Ok(entries) => {
            let mut items: Vec<(String, u64, bool)> = Vec::new();
            for entry in entries.flatten() {
                let name = entry.file_name().to_string_lossy().into_owned();
                let meta = entry.metadata().ok();
                let size = meta.as_ref().map(|m| m.len()).unwrap_or(0);
                let is_dir = meta.as_ref().is_some_and(|m| m.is_dir());
                items.push((name, size, is_dir));
            }
            items.sort_by(|a, b| a.0.cmp(&b.0));
            if items.is_empty() {
                let _ = writeln!(out, "(empty)");
            } else {
                for (name, size, is_dir) in items {
                    if is_dir {
                        let _ = writeln!(out, "{name}/");
                    } else {
                        let _ = writeln!(out, "{name}\t{size} B");
                    }
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

fn append_log_tail(out: &mut String, path: &Path) {
    let _ = writeln!(
        out,
        "\n--- {} (tail {} KiB) ---",
        path.display(),
        LOG_TAIL_MAX_BYTES / 1024
    );
    match read_tail(path, LOG_TAIL_MAX_BYTES) {
        Ok(bytes) => {
            let text = String::from_utf8_lossy(&bytes);
            for line in text.trim_end().lines() {
                if should_redact_log_line(line) {
                    out.push_str("[REDACTED]\n");
                } else {
                    out.push_str(line);
                    out.push('\n');
                }
            }
        }
        Err(e) => {
            let _ = writeln!(out, "(unavailable: {e})");
        }
    }
}

/// Returns `true` if a log line may contain credentials and must be redacted from `/api/v1/diag`.
fn should_redact_log_line(line: &str) -> bool {
    let lower = line.to_ascii_lowercase();
    lower.contains("argus_rl_pass")
        || lower.contains("cam_auth_pass")
        || lower.contains("authorization:")
}

fn append_dmesg_tail(out: &mut String) {
    let _ = writeln!(out, "\n--- dmesg (tail) ---");
    let mut buf = vec![0u8; DMESG_MAX_BYTES];
    // SAFETY: `SYS_syslog` with `SYSLOG_ACTION_READ_ALL` writes at most `buf.len()` bytes
    // into `buf` and returns bytes written or `-1` with `errno` set.
    let rc = unsafe {
        libc::syscall(
            libc::SYS_syslog,
            SYSLOG_ACTION_READ_ALL,
            buf.as_mut_ptr().cast::<libc::c_char>(),
            buf.len() as libc::c_int,
        )
    };
    if rc < 0 {
        let err = std::io::Error::last_os_error();
        let _ = writeln!(out, "(dmesg unavailable: {err})");
    } else {
        let n = (rc as usize).min(buf.len());
        let text = String::from_utf8_lossy(&buf[..n]);
        out.push_str(text.trim_end());
        out.push('\n');
    }
}

fn read_capped(path: &Path, limit: usize) -> std::io::Result<Vec<u8>> {
    let file = File::open(path)?;
    let mut buf = Vec::new();
    file.take(limit as u64).read_to_end(&mut buf)?;
    Ok(buf)
}

fn read_tail(path: &Path, max_bytes: u64) -> std::io::Result<Vec<u8>> {
    let mut file = File::open(path)?;
    let len = file.metadata()?.len();
    if len > max_bytes {
        file.seek(SeekFrom::End(-(max_bytes as i64)))?;
    }
    let mut buf = Vec::with_capacity(len.min(max_bytes) as usize);
    file.take(max_bytes).read_to_end(&mut buf)?;
    Ok(buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn collects_diagnostics_from_injected_paths() {
        let root = std::env::temp_dir().join(format!("argus-rl-diag-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(root.join("proc/sen_det")).unwrap();
        fs::create_dir_all(root.join("proc/device-tree/hdal-memory/media")).unwrap();
        fs::create_dir_all(root.join("proc/net")).unwrap();
        fs::create_dir_all(root.join("sys/class/net/eth0")).unwrap();
        fs::create_dir_all(root.join("usr")).unwrap();
        fs::create_dir_all(root.join("sd/argus-rl")).unwrap();
        fs::create_dir_all(root.join("para")).unwrap();

        fs::write(root.join("proc/sen_det/sen_name"), "nvt_sen_imx415\n").unwrap();
        fs::write(
            root.join("proc/device-tree/hdal-memory/media/reg"),
            [0x04, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00],
        )
        .unwrap();
        fs::write(
            root.join("sys/class/net/eth0/address"),
            "02:00:00:00:00:01\n",
        )
        .unwrap();
        fs::write(root.join("proc/net/fib_trie"), "Main:\n  |-- 192.0.2.10\n").unwrap();
        fs::write(root.join("usr/imx415_day.cfg"), b"cfg").unwrap();
        fs::write(root.join("sd/argus-rl/boot.sh"), b"#!/bin/sh\n").unwrap();
        fs::write(
            root.join("argus.log"),
            concat!(
                "line1\n",
                "ARGUS_RL_PASS=leaked-pass-1\n",
                "cam_auth_pass=leaked-pass-2\n",
                "Header Authorization: Basic YWRtaW46c2VjcmV0\n",
                "line2\n",
            ),
        )
        .unwrap();

        let secret_payload = b"ARGUS_RL_PASS='super-secret-must-not-leak'\n";
        let para_env = root.join("para/argus-rl.env");
        fs::write(&para_env, secret_payload).unwrap();

        let paths = DiagPaths {
            proc_root: root.join("proc"),
            sys_root: root.join("sys"),
            isp_cfg_dir: root.join("usr"),
            sd_mount: root.join("sd"),
            para_env: para_env.clone(),
            log_file: root.join("argus.log"),
        };
        let report = collect_diagnostics(&paths);
        assert!(report.contains("nvt_sen_imx415"));
        assert!(report.contains("04 00 00 00 08 00 00 00"));
        assert!(report.contains("02:00:00:00:00:01"));
        assert!(report.contains("192.0.2.10"));
        assert!(report.contains(&format!("present ({} bytes)", secret_payload.len())));
        assert!(!report.contains("super-secret-must-not-leak"));
        assert!(!report.contains("ARGUS_RL_PASS"));
        assert!(report.contains("imx415_day.cfg"));
        assert!(report.contains("boot.sh"));
        assert!(report.contains("line1\n[REDACTED]\n[REDACTED]\n[REDACTED]\nline2\n"));
        assert!(!report.contains("leaked-pass-1"));
        assert!(!report.contains("leaked-pass-2"));
        assert!(!report.contains("YWRtaW46c2VjcmV0"));

        fs::remove_file(&para_env).unwrap();
        let report_absent = collect_diagnostics(&paths);
        assert!(report_absent.contains("--- /mnt/para/argus-rl.env ---\nabsent\n"));

        let _ = fs::remove_dir_all(&root);
    }
}
