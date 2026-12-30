#!/bin/sh
# ram-smoke.sh — RAM-only pre-flight inspection and Milestone 1 HDAL smoke test
# for Reolink RLC-820A (IPC_56064M8MP / Novatek NT98566 / BusyBox sh).
#
# Safety guarantees:
#   - POSIX /bin/sh compatible with BusyBox ash (no bashisms).
#   - Strictly RAM-only: refuses any output or binary path outside /tmp (5 MiB
#     tmpfs) or /mnt/tmp (20 MiB tmpfs).
#   - Never writes to flash/MTD/UBI/YAFFS2 (/mnt/app, /mnt/para, /usr, /etc, /dev/mtd*).
#   - Checks /dev/watchdog (na51055_wdt) and HDAL device holders BEFORE running hdal-smoke.

set -eu

SMOKE_BIN="/tmp/hdal-smoke"
FRAMES="50"
DUMP_DIR=""
ISP_CFG_DIR="/usr"
NO_ISP="0"
INSPECT_ONLY="0"

usage() {
    cat <<'EOF'
Usage: ram-smoke.sh [OPTIONS]

RAM-only inspection and live HDAL smoke test runner for IPC_56064M8MP.
Never writes outside /tmp (5 MiB tmpfs) or /mnt/tmp (20 MiB tmpfs).

Options:
  --inspect-only        Run read-only system/watchdog/HDAL checks and exit
  --bin PATH            Path to hdal-smoke binary under /tmp or /mnt/tmp (default: /tmp/hdal-smoke)
  --frames N            Frames to pull per stream (default: 50)
  --isp-cfg-dir DIR     ISP .cfg directory (default: /usr)
  --dump-dir DIR        Optional raw .h265/.h264 dump dir (MUST be under /tmp or /mnt/tmp)
  --no-isp              Pass --no-isp to hdal-smoke
  -h, --help            Show this help
EOF
}

die() {
    printf 'ERROR: %s\n' "$*" >&2
    exit 1
}

require_under_ram_tmpfs() {
    label="$1"
    p="$2"
    case "$p" in
        /tmp/*|/mnt/tmp/*) ;;
        *) die "$label must reside under /tmp/ (5 MiB tmpfs) or /mnt/tmp/ (20 MiB tmpfs) (got: $p)" ;;
    esac
    case "/$p/" in
        */../*) die "$label must not contain '..' path traversal (got: $p)" ;;
    esac
}

while [ $# -gt 0 ]; do
    case "$1" in
        --inspect-only)
            INSPECT_ONLY="1"
            shift
            ;;
        --bin)
            [ $# -ge 2 ] || die "--bin requires a value"
            SMOKE_BIN="$2"
            shift 2
            ;;
        --frames)
            [ $# -ge 2 ] || die "--frames requires a value"
            FRAMES="$2"
            shift 2
            ;;
        --isp-cfg-dir)
            [ $# -ge 2 ] || die "--isp-cfg-dir requires a value"
            ISP_CFG_DIR="$2"
            shift 2
            ;;
        --dump-dir)
            [ $# -ge 2 ] || die "--dump-dir requires a value"
            DUMP_DIR="$2"
            shift 2
            ;;
        --no-isp)
            NO_ISP="1"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            die "unknown option: $1 (try --help)"
            ;;
    esac
done

case "$FRAMES" in
    ''|*[!0-9]*) die "--frames must be a positive integer (got: $FRAMES)" ;;
esac
if [ "$FRAMES" -eq 0 ]; then
    die "--frames must be >= 1"
fi

if [ "$INSPECT_ONLY" -eq 0 ]; then
    require_under_ram_tmpfs "--bin" "$SMOKE_BIN"
fi
if [ -n "$DUMP_DIR" ]; then
    require_under_ram_tmpfs "--dump-dir" "$DUMP_DIR"
fi

# Scan /proc/[0-9]*/fd/* without relying on lsof/fuser (BusyBox-safe).
# Prints matching "<pid> <comm> <target>" lines to stdout; returns 0 if any found, 1 if none.
find_dev_holders() {
    pattern="$1"
    found="0"
    for pid_dir in /proc/[0-9]*; do
        [ -d "$pid_dir/fd" ] || continue
        pid="${pid_dir#/proc/}"
        [ "$pid" != "$$" ] || continue
        for fd in "$pid_dir"/fd/*; do
            [ -L "$fd" ] || continue
            target="$(readlink "$fd" 2>/dev/null || true)"
            # shellcheck disable=SC2254 # pattern is intentionally a glob passed by caller
            case "$target" in
                $pattern)
                    comm="$(cat "$pid_dir/comm" 2>/dev/null || printf 'unknown')"
                    printf '  pid=%s comm=%s fd=%s -> %s\n' "$pid" "$comm" "${fd##*/}" "$target"
                    found="1"
                    ;;
            esac
        done
    done
    [ "$found" -eq 1 ]
}

printf '=== IPC_56064M8MP RAM-only Pre-Flight Inspection ===\n'
printf 'uname: %s\n' "$(uname -a)"

printf '\n--- CPU (/proc/cpuinfo) ---\n'
if [ -r /proc/cpuinfo ]; then
    grep -E '^(Processor|model name|Features|Hardware|CPU part)' /proc/cpuinfo || true
else
    printf '  (unreadable)\n'
fi

printf '\n--- Sensor (/proc/sen_det/sen_name) ---\n'
if [ -r /proc/sen_det/sen_name ]; then
    cat /proc/sen_det/sen_name
    printf '\n'
else
    printf '  /proc/sen_det/sen_name not present\n'
fi

printf '\n--- HDAL Media Memory (/proc/device-tree/hdal-memory/media/reg) ---\n'
if [ -r /proc/device-tree/hdal-memory/media/reg ]; then
    if command -v hexdump >/dev/null 2>&1; then
        hexdump -C /proc/device-tree/hdal-memory/media/reg
    elif command -v od >/dev/null 2>&1; then
        od -tx1 /proc/device-tree/hdal-memory/media/reg
    else
        printf '  present (no hexdump/od available)\n'
    fi
else
    printf '  /proc/device-tree/hdal-memory/media/reg not present\n'
fi

printf '\n--- Libraries & ISP Configs ---\n'
ls -la /usr/lib/libhdal.so /usr/isp*.cfg /mnt/src/isp/isp.dtb 2>/dev/null || printf '  (some paths absent)\n'

printf '\n--- Memory & RAM tmpfs (/tmp 5 MiB, /mnt/tmp 20 MiB) ---\n'
if command -v free >/dev/null 2>&1; then
    free || true
elif [ -r /proc/meminfo ]; then
    grep -E '^(MemTotal|MemFree|MemAvailable):' /proc/meminfo || true
fi
df -h /tmp /mnt/tmp 2>/dev/null || df -h /tmp || true

printf '\n--- Device Nodes & SAR-ADC ---\n'
ls -la /dev/isf_flow0 /dev/nvtmpp /dev/nvt_isp /dev/watchdog* /sys/devices/iio:device0/in_voltage0_raw 2>/dev/null || true

printf '\n--- Watchdog Holder Check (/dev/watchdog*, na51055_wdt) ---\n'
WDT_HELD="0"
if find_dev_holders '/dev/watchdog*'; then
    WDT_HELD="1"
    cat <<'WDT_NOTE'
WARNING: /dev/watchdog (na51055_wdt, nowayout=0) is currently held open (typically
by /mnt/app/router with a 60 s timeout or /mnt/app/watchdog_monitor_start with a
30 s timeout). Killing the holder leaves the hardware reset countdown armed!
Immediately after stopping the holder, disarm cleanly via magic-close:
    printf 'V' > /dev/watchdog
or launch argus-rl --watchdog within the countdown window.
WDT_NOTE
else
    printf '  none (no process holds /dev/watchdog*)\n'
fi

printf '\n--- HDAL Device Holder Check (/dev/isf_flow*, /dev/nvtmpp) ---\n'
HDAL_HELD="0"
if find_dev_holders '/dev/isf_flow*'; then
    HDAL_HELD="1"
fi
if find_dev_holders '/dev/nvtmpp'; then
    HDAL_HELD="1"
fi
if [ "$HDAL_HELD" -eq 0 ]; then
    printf '  none (HDAL devices are free)\n'
fi

if [ "$INSPECT_ONLY" -eq 1 ]; then
    printf '\nInspect-only complete (no processes touched, nothing written).\n'
    exit 0
fi

if [ "$WDT_HELD" -eq 1 ]; then
    die "/dev/watchdog is held open; stop the holder and immediately disarm with \"printf 'V' > /dev/watchdog\" (or launch argus-rl --watchdog) before running hdal-smoke."
fi
if [ "$HDAL_HELD" -eq 1 ]; then
    die "HDAL devices are currently held by another process (listed above). Stop the stock camera daemon before running hdal-smoke."
fi

[ -x "$SMOKE_BIN" ] || die "smoke binary not executable at $SMOKE_BIN"

if [ -n "$DUMP_DIR" ]; then
    mkdir -p "$DUMP_DIR"
fi

printf '\n=== Running %s (--frames %s) ===\n' "$SMOKE_BIN" "$FRAMES"

set -- "$SMOKE_BIN" --frames "$FRAMES" --isp-cfg-dir "$ISP_CFG_DIR"
if [ "$NO_ISP" -eq 1 ]; then
    set -- "$@" --no-isp
fi
if [ -n "$DUMP_DIR" ]; then
    set -- "$@" --dump-dir "$DUMP_DIR"
fi

"$@" &
SMOKE_PID="$!"

LAST_RSS="unknown"
PEAK_HWM="unknown"
while kill -0 "$SMOKE_PID" 2>/dev/null; do
    if [ -r "/proc/$SMOKE_PID/status" ]; then
        rss_line="$(grep '^VmRSS:' "/proc/$SMOKE_PID/status" 2>/dev/null || true)"
        hwm_line="$(grep '^VmHWM:' "/proc/$SMOKE_PID/status" 2>/dev/null || true)"
        if [ -n "$rss_line" ]; then
            LAST_RSS="$(printf '%s' "$rss_line" | awk '{print $2 " " $3}')"
        fi
        if [ -n "$hwm_line" ]; then
            PEAK_HWM="$(printf '%s' "$hwm_line" | awk '{print $2 " " $3}')"
        fi
    fi
    if command -v usleep >/dev/null 2>&1; then
        usleep 100000 || true
    else
        sleep 1 || true
    fi
done

SMOKE_RC="0"
wait "$SMOKE_PID" || SMOKE_RC="$?"

printf '\n=== Smoke Test Summary ===\n'
printf 'exit_code: %s\n' "$SMOKE_RC"
printf 'last_VmRSS: %s\n' "$LAST_RSS"
printf 'peak_VmHWM: %s\n' "$PEAK_HWM"

exit "$SMOKE_RC"
