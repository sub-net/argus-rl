#!/bin/sh
# build-mtd5-pak.sh — Build and verify an mtd5-only (app) v1 .pak image for IPC_56064M8MP.
#
# Verified mtd5 geometry (abi-spec/01-system.md):
#   - SquashFS v4.0: XZ compression, 256 KiB block size, -no-xattrs, -all-root
#   - UBI v1 (ubinize): -p 131072 (128 KiB PEB), -m 2048, -O 2048, vol_id=0,
#     vol_type=dynamic, vol_name=app, vol_size=10285056 (81 LEBs), vol_alignment=1,
#     NO autoresize.
#   - Safe UBI max size: <= 0x00a60000 (83 PEBs = 10,878,976 B inside 88-PEB mtd5).
#   - Intentionally omits dvr.xml (prevents S20_UpSignal PWM1 race) and
#     watchdog_monitor_start (keeps /dev/watchdog disarmed at early boot).

set -eu

SCRIPT_DIR="$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)"
REPO_ROOT="$(CDPATH='' cd -- "$SCRIPT_DIR/.." && pwd)"

BIN_DIR="$REPO_ROOT/target/armv7-unknown-linux-gnueabihf/release"
NVT_PAK="$REPO_ROOT/target/release/nvt-pak"
VERSION="v0.6.0"
OUT_DIR="$REPO_ROOT/target/pak"
BOARD_VER="0x4002"
AUTH_ENV=""

MAX_SQSH_BYTES=10285056    # 81 * 126976 (vol_size in ubinize.cfg)
MAX_UBI_BYTES=10878976     # 0x00a60000 = 83 PEBs (leaves 5 bad-block PEBs inside 88-PEB mtd5)
PEB_BYTES=131072           # 128 KiB SPI-NAND erase block

usage() {
    cat <<'EOF'
Usage: build-mtd5-pak.sh [OPTIONS]

Build and verify an mtd5-only v1 .pak firmware image for IPC_56064M8MP.

Options:
  --bin-dir DIR     Directory with ARMv7 argus-rl and hdal-smoke
  --nvt-pak PATH    Path to host nvt-pak CLI binary
  --version VER     Version string (default: v0.6.0)
  --out-dir DIR     Output directory (default: target/pak)
  --auth-env PATH   Optional auth.env to bake into /mnt/app/auth.env (0600)
  -h, --help        Show this help
EOF
}

die() {
    printf 'ERROR: %s\n' "$*" >&2
    exit 1
}

while [ $# -gt 0 ]; do
    case "$1" in
        --bin-dir)
            [ $# -ge 2 ] || die "--bin-dir requires a value"
            BIN_DIR="$2"
            shift 2
            ;;
        --nvt-pak)
            [ $# -ge 2 ] || die "--nvt-pak requires a value"
            NVT_PAK="$2"
            shift 2
            ;;
        --version)
            [ $# -ge 2 ] || die "--version requires a value"
            VERSION="$2"
            shift 2
            ;;
        --out-dir)
            [ $# -ge 2 ] || die "--out-dir requires a value"
            OUT_DIR="$2"
            shift 2
            ;;
        --auth-env)
            [ $# -ge 2 ] || die "--auth-env requires a value"
            AUTH_ENV="$2"
            shift 2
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

PATH="/usr/sbin:/sbin:$PATH"
export PATH

command -v mksquashfs >/dev/null 2>&1 || die "mksquashfs not found (install squashfs-tools)"
command -v ubinize >/dev/null 2>&1 || die "ubinize not found (install mtd-utils)"
[ -x "$NVT_PAK" ] || die "nvt-pak binary not executable at $NVT_PAK"
[ -f "$BIN_DIR/argus-rl" ] || die "missing $BIN_DIR/argus-rl"
[ -f "$BIN_DIR/hdal-smoke" ] || die "missing $BIN_DIR/hdal-smoke"
[ -f "$REPO_ROOT/deploy/mtd5/vg_boot.sh" ] || die "missing deploy/mtd5/vg_boot.sh"
[ -f "$REPO_ROOT/deploy/mtd5/udhcpc-hook.sh" ] || die "missing deploy/mtd5/udhcpc-hook.sh"
[ -f "$REPO_ROOT/deploy/mtd5/ubinize.cfg" ] || die "missing deploy/mtd5/ubinize.cfg"
[ -f "$REPO_ROOT/scripts/ram-smoke.sh" ] || die "missing scripts/ram-smoke.sh"

ver_tag="${VERSION#v}"
case "$ver_tag" in
    ''|*[!A-Za-z0-9._-]*) die "invalid version tag: $VERSION" ;;
    5223_2508072063*) die "version tag must not start with stock 5223_2508072063" ;;
esac

work="$(mktemp -d)"
cleanup() {
    rm -rf -- "$work"
}
trap cleanup EXIT

stage="$work/stage"
mkdir -p "$stage"
install -m 0755 "$REPO_ROOT/deploy/mtd5/vg_boot.sh" "$stage/vg_boot.sh"
install -m 0755 "$REPO_ROOT/deploy/mtd5/udhcpc-hook.sh" "$stage/udhcpc-hook.sh"
install -m 0755 "$BIN_DIR/argus-rl" "$stage/argus-rl"
install -m 0755 "$BIN_DIR/hdal-smoke" "$stage/hdal-smoke"
install -m 0755 "$REPO_ROOT/scripts/ram-smoke.sh" "$stage/ram-smoke.sh"
if [ -n "$AUTH_ENV" ]; then
    [ -f "$AUTH_ENV" ] || die "missing --auth-env file: $AUTH_ENV"
    install -m 0600 "$AUTH_ENV" "$stage/auth.env"
fi

# Safety invariants: never ship stock dvr.xml or watchdog_monitor_start in mtd5.
[ ! -e "$stage/dvr.xml" ] || die "stage must not contain dvr.xml"
[ ! -e "$stage/watchdog_monitor_start" ] || die "stage must not contain watchdog_monitor_start"

mksquashfs "$stage" "$work/app.sqsh" \
    -comp xz -b 262144 -no-xattrs -all-root -noappend -quiet

sqsh_size="$(wc -c < "$work/app.sqsh" | tr -d ' ')"
printf 'app.sqsh: %s bytes (limit %s)\n' "$sqsh_size" "$MAX_SQSH_BYTES"
[ "$sqsh_size" -le "$MAX_SQSH_BYTES" ] || die "app.sqsh ($sqsh_size B) exceeds vol_size ($MAX_SQSH_BYTES B)"

cp "$REPO_ROOT/deploy/mtd5/ubinize.cfg" "$work/ubinize.cfg"
(
    cd "$work"
    ubinize -o 05_app.bin -p "$PEB_BYTES" -m 2048 -O 2048 ubinize.cfg
)

ubi_size="$(wc -c < "$work/05_app.bin" | tr -d ' ')"
printf '05_app.bin: %s bytes (%s PEBs, limit %s)\n' "$ubi_size" "$((ubi_size / PEB_BYTES))" "$MAX_UBI_BYTES"
[ "$ubi_size" -le "$MAX_UBI_BYTES" ] || die "05_app.bin ($ubi_size B) exceeds safe UBI limit ($MAX_UBI_BYTES B)"
[ "$((ubi_size % PEB_BYTES))" -eq 0 ] || die "05_app.bin ($ubi_size B) is not a multiple of 128 KiB PEB"

mkdir -p "$OUT_DIR"
out_pak="$OUT_DIR/IPC_56064M8MP.argus_rl_${ver_tag}.pak"
"$NVT_PAK" build \
    --app "$work/05_app.bin" \
    --version "$VERSION" \
    --board-ver "$BOARD_VER" \
    --out "$out_pak"

"$NVT_PAK" verify "$out_pak"
sha256sum "$out_pak"
