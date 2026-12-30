//! Bounded `hdal-smoke` runner for `POST /api/v1/smoke` (degraded recovery mode only).

use std::fs;
use std::io::{self, Read};
use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

/// Maximum captured combined stdout+stderr bytes returned by `POST /api/v1/smoke`.
const MAX_SMOKE_OUTPUT_BYTES: usize = 64 * 1024;

/// Default RAM-tmpfs staging path used when executing an `hdal-smoke` binary from read-only FAT32 `/mnt/sd`.
const DEFAULT_SD_STAGE_PATH: &str = "/mnt/tmp/hdal-smoke";

/// Default candidate locations for `hdal-smoke` on the camera.
///
/// Prefers the freshly OTA-flashed `/mnt/app/hdal-smoke` over any older SD-card copy.
pub fn default_smoke_candidates() -> Vec<PathBuf> {
    vec![
        PathBuf::from("/mnt/app/hdal-smoke"),
        PathBuf::from("/mnt/tmp/sd/argus-rl/hdal-smoke"),
        PathBuf::from("/mnt/sd/argus-rl/hdal-smoke"),
    ]
}

/// Locate the first runnable `hdal-smoke` binary and execute it with `--frames 50`,
/// capping captured output at 64 KiB.
///
/// Any candidate under `/mnt/tmp/sd/` or `/mnt/sd/` (FAT32 `vfat` mounted `-o ro`) is staged to
/// `/mnt/tmp/hdal-smoke` with mode `0755` before execution; if staging or exec
/// fails with `PermissionDenied`, falls back to the next candidate.
pub fn run_smoke_binary(candidates: &[PathBuf]) -> Result<String, String> {
    run_smoke_binary_with_stage(candidates, Path::new(DEFAULT_SD_STAGE_PATH))
}

fn run_smoke_binary_with_stage(
    candidates: &[PathBuf],
    stage_path: &Path,
) -> Result<String, String> {
    let mut last_err: Option<String> = None;

    for candidate in candidates {
        if !candidate.is_file() {
            continue;
        }
        let exec_path = if candidate.starts_with("/mnt/tmp/sd") || candidate.starts_with("/mnt/sd")
        {
            match stage_executable(candidate, stage_path) {
                Ok(p) => p,
                Err(e) => {
                    last_err = Some(format!(
                        "failed to stage {} to {}: {e}",
                        candidate.display(),
                        stage_path.display()
                    ));
                    continue;
                }
            }
        } else {
            candidate.clone()
        };

        match run_smoke_at(&exec_path, &["--frames", "50"]) {
            Ok(report) => return Ok(report),
            Err(SmokeSpawnError::PermissionDenied(e)) => {
                // Retry once via staged executable if not already staged, otherwise fall back.
                if exec_path != stage_path
                    && let Ok(staged) = stage_executable(candidate, stage_path)
                    && let Ok(report) = run_smoke_at(&staged, &["--frames", "50"])
                {
                    return Ok(report);
                }
                last_err = Some(format!(
                    "permission denied executing {}: {e}",
                    candidate.display()
                ));
            }
            Err(SmokeSpawnError::Other(msg)) => return Err(msg),
        }
    }

    Err(last_err.unwrap_or_else(|| "hdal-smoke binary not found in configured paths".to_owned()))
}

fn stage_executable(src: &Path, dst: &Path) -> io::Result<PathBuf> {
    if let Some(parent) = dst.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::copy(src, dst)?;
    let mut perms = fs::metadata(dst)?.permissions();
    perms.set_mode(0o755);
    fs::set_permissions(dst, perms)?;
    Ok(dst.to_path_buf())
}

enum SmokeSpawnError {
    PermissionDenied(io::Error),
    Other(String),
}

fn run_smoke_at(bin: &Path, args: &[&str]) -> Result<String, SmokeSpawnError> {
    let mut child = Command::new(bin)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            if e.kind() == io::ErrorKind::PermissionDenied {
                SmokeSpawnError::PermissionDenied(e)
            } else {
                SmokeSpawnError::Other(format!("failed to spawn {}: {e}", bin.display()))
            }
        })?;

    let stdout_pipe = child.stdout.take();
    let stderr_pipe = child.stderr.take();

    let mut out_bytes = Vec::new();
    let mut err_bytes = Vec::new();
    let mut out_truncated = false;
    let mut err_truncated = false;

    // Read stdout and stderr concurrently with strict 32 KiB per-stream capture caps
    // (64 KiB total) while ALWAYS draining remaining bytes to EOF so a verbose child
    // (> 32 KiB + OS pipe buffer) can never deadlock waiting on a full pipe.
    let half_cap = MAX_SMOKE_OUTPUT_BYTES / 2;
    std::thread::scope(|s| {
        let t_out = s.spawn(|| {
            if let Some(pipe) = stdout_pipe {
                out_truncated = read_capped_and_drain(pipe, half_cap, &mut out_bytes);
            }
        });
        let t_err = s.spawn(|| {
            if let Some(pipe) = stderr_pipe {
                err_truncated = read_capped_and_drain(pipe, half_cap, &mut err_bytes);
            }
        });
        let _ = t_out.join();
        let _ = t_err.join();
    });

    let status = child
        .wait()
        .map_err(|e| SmokeSpawnError::Other(format!("failed waiting on {}: {e}", bin.display())))?;
    let code = status.code().unwrap_or(-1);

    let mut report = String::with_capacity(192 + out_bytes.len() + err_bytes.len());
    report.push_str(&format!("binary: {}\nexit_code: {code}\n", bin.display()));
    if !out_bytes.is_empty() {
        report.push_str("\n--- stdout ---\n");
        report.push_str(&String::from_utf8_lossy(&out_bytes));
        if !report.ends_with('\n') {
            report.push('\n');
        }
        if out_truncated {
            report.push_str(&format!("[stdout truncated at {half_cap} bytes]\n"));
        }
    }
    if !err_bytes.is_empty() {
        report.push_str("\n--- stderr ---\n");
        report.push_str(&String::from_utf8_lossy(&err_bytes));
        if !report.ends_with('\n') {
            report.push('\n');
        }
        if err_truncated {
            report.push_str(&format!("[stderr truncated at {half_cap} bytes]\n"));
        }
    }
    Ok(report)
}

/// Capture up to `cap` bytes into `dst`, then drain all remaining bytes to EOF
/// into a stack buffer so child processes never block on a full OS pipe.
fn read_capped_and_drain<R: Read>(mut reader: R, cap: usize, dst: &mut Vec<u8>) -> bool {
    let mut buf = [0u8; 4096];
    let mut truncated = false;
    loop {
        match reader.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                if dst.len() < cap {
                    let take = n.min(cap - dst.len());
                    dst.extend_from_slice(&buf[..take]);
                    if take < n {
                        truncated = true;
                    }
                } else {
                    truncated = true;
                }
            }
            Err(e) if e.kind() == io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
    }
    truncated
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_binary_returns_clear_error() {
        let res = run_smoke_binary(&[PathBuf::from("/nonexistent/hdal-smoke")]);
        assert!(res.is_err());
    }

    #[test]
    fn runs_command_and_captures_output_and_exit_code() {
        let out = run_smoke_at(
            Path::new("/bin/sh"),
            &["-c", "echo ok-out; echo ok-err >&2"],
        )
        .ok()
        .unwrap();
        assert!(out.contains("exit_code: 0"));
        assert!(out.contains("ok-out"));
        assert!(out.contains("ok-err"));
    }

    #[test]
    fn stages_non_executable_candidate_like_ro_fat32_sd() {
        let root =
            std::env::temp_dir().join(format!("argus-rl-smoke-stage-{}", std::process::id()));
        let _ = fs::remove_dir_all(&root);
        fs::create_dir_all(&root).unwrap();

        let src = root.join("sd-hdal-smoke");
        let staged = root.join("tmp/hdal-smoke");
        fs::write(&src, "#!/bin/sh\necho \"staged-ok $*\"\n").unwrap();
        let mut perms = fs::metadata(&src).unwrap().permissions();
        perms.set_mode(0o644); // non-executable (like ro FAT32 mount)
        fs::set_permissions(&src, perms).unwrap();

        let out = run_smoke_binary_with_stage(&[src], &staged).unwrap();
        assert!(out.contains("exit_code: 0"), "{out}");
        assert!(out.contains("staged-ok --frames 50"), "{out}");

        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn verbose_child_over_128kib_drains_without_deadlock_and_caps_memory() {
        // Emit 160 KiB to stdout AND 160 KiB to stderr (far exceeding both the
        // 32 KiB capture cap and the 64 KiB Linux pipe buffer).
        let out = run_smoke_at(
            Path::new("/bin/sh"),
            &[
                "-c",
                "dd if=/dev/zero bs=1024 count=160 2>/dev/null | tr '\\0' 'A'; \
                 dd if=/dev/zero bs=1024 count=160 2>/dev/null | tr '\\0' 'B' >&2",
            ],
        )
        .ok()
        .unwrap();

        assert!(out.contains("exit_code: 0"), "{out}");
        assert!(out.contains("[stdout truncated at 32768 bytes]"));
        assert!(out.contains("[stderr truncated at 32768 bytes]"));
        assert!(
            out.len() < MAX_SMOKE_OUTPUT_BYTES + 1024,
            "captured report should stay bounded, got {} bytes",
            out.len()
        );
    }
}
