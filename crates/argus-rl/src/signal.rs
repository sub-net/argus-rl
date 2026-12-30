//! Async-signal-safe `SIGINT`/`SIGTERM` shutdown flag and `SIGPIPE` suppression.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};

static SHUTDOWN_REQUESTED: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_signal(_sig: libc::c_int) {
    SHUTDOWN_REQUESTED.store(true, Ordering::SeqCst);
}

/// Install `SIGINT` and `SIGTERM` handlers that set the atomic shutdown flag,
/// and ignore `SIGPIPE` so dropped client sockets never terminate the daemon.
///
/// Does NOT set `SA_RESTART` so blocking syscalls wake promptly on signal.
pub fn install_signal_handlers() -> io::Result<()> {
    SHUTDOWN_REQUESTED.store(false, Ordering::SeqCst);

    // SAFETY: `handle_signal` only stores to an `AtomicBool` (async-signal-safe),
    // and `SIG_IGN` on `SIGPIPE` is POSIX-standard.
    unsafe {
        if libc::signal(libc::SIGPIPE, libc::SIG_IGN) == libc::SIG_ERR {
            return Err(io::Error::last_os_error());
        }

        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = handle_signal as *const () as usize;
        libc::sigemptyset(&mut sa.sa_mask);
        sa.sa_flags = 0;

        for sig in [libc::SIGINT, libc::SIGTERM] {
            if libc::sigaction(sig, &sa, std::ptr::null_mut()) != 0 {
                return Err(io::Error::last_os_error());
            }
        }
    }
    Ok(())
}

/// Returns `true` once `SIGINT` or `SIGTERM` has been received.
#[inline]
pub fn shutdown_requested() -> bool {
    SHUTDOWN_REQUESTED.load(Ordering::Relaxed)
}
