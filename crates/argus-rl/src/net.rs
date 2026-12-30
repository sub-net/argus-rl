//! Networking helpers: IPv6-first TCP bind with automatic IPv4 fallback and `poll(2)`.

use std::io;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, TcpListener, TcpStream};
use std::os::fd::RawFd;
use std::time::Duration;

/// Bind a TCP listener at `addr`, automatically falling back from `[::]:port`
/// to `0.0.0.0:port` when IPv6 is unavailable on the host kernel/interface.
pub fn bind_tcp_with_ipv6_fallback(addr: SocketAddr) -> io::Result<(TcpListener, SocketAddr)> {
    match TcpListener::bind(addr) {
        Ok(listener) => {
            let local = listener.local_addr()?;
            Ok((listener, local))
        }
        Err(err) if should_fallback_ipv4(addr, &err) => {
            let fallback = SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::UNSPECIFIED, addr.port()));
            let listener = TcpListener::bind(fallback)?;
            let local = listener.local_addr()?;
            Ok((listener, local))
        }
        Err(err) => Err(err),
    }
}

fn should_fallback_ipv4(addr: SocketAddr, err: &io::Error) -> bool {
    let SocketAddr::V6(v6) = addr else {
        return false;
    };
    if !v6.ip().is_unspecified() {
        return false;
    }
    matches!(
        err.raw_os_error(),
        Some(libc::EAFNOSUPPORT | libc::EPROTONOSUPPORT | libc::EADDRNOTAVAIL)
    ) || err.kind() == io::ErrorKind::AddrNotAvailable
}

/// Wait up to `timeout_ms` for `fd` to become readable via `poll(2)`.
///
/// Returns `Ok(false)` on timeout or `EINTR` so callers can re-check shutdown flags cleanly.
pub fn poll_readable(fd: RawFd, timeout_ms: i32) -> io::Result<bool> {
    let mut pfd = libc::pollfd {
        fd,
        events: libc::POLLIN,
        revents: 0,
    };
    // SAFETY: `pfd` points to a valid single `pollfd` struct.
    let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
    if rc < 0 {
        let err = io::Error::last_os_error();
        if err.kind() == io::ErrorKind::Interrupted {
            return Ok(false);
        }
        return Err(err);
    }
    Ok(rc > 0 && (pfd.revents & (libc::POLLIN | libc::POLLERR | libc::POLLHUP)) != 0)
}

/// Configure `TCP_NODELAY` and finite read/write timeouts on a client stream.
pub fn configure_client_socket(stream: &TcpStream, timeout: Duration) {
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binds_loopback_ephemeral_port() {
        let addr: SocketAddr = "127.0.0.1:0".parse().unwrap();
        let (_listener, bound) = bind_tcp_with_ipv6_fallback(addr).unwrap();
        assert_eq!(bound.ip(), addr.ip());
        assert_ne!(bound.port(), 0);
    }

    #[test]
    fn binds_ipv6_or_falls_back_cleanly() {
        let addr: SocketAddr = "[::]:0".parse().unwrap();
        let (_listener, bound) = bind_tcp_with_ipv6_fallback(addr).unwrap();
        assert_ne!(bound.port(), 0);
    }
}
