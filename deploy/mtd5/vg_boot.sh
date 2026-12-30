#!/bin/sh
# vg_boot.sh — Cleanroom /mnt/app boot entrypoint for Reolink RLC-820A (IPC_56064M8MP).
#
# Invoked synchronously by /etc/init.d/start_app (line 20: `cd /mnt/app; ./vg_boot.sh`)
# after mtd6 YAFFS2 is mounted rw at /mnt/para and HDAL/ISP/sensor modules are loaded.
#
# BusyBox v1.31.1 applet discipline (abi-spec/09-board-peripherals.md §6.3-6.4):
#   Uses ONLY verified compiled-in applets (sh, ifconfig, route, udhcpc, mount,
#   mkdir, sleep, chmod, cp, mv, rm, sync, cat, printf, ls, grep, awk, md5sum,
#   nanddump, dd). Never invokes broken mtd4 symlinks (telnetd, httpd, ftpd,
#   tftp, nc, chpasswd, sha256sum) or unsupported flags (nanddump -q).
#
# Always exits 0 promptly so start_app returns to rcS and BusyBox init enters
# its normal signal loop (reboot/poweroff/shutdown).

set -u

LOG_FILE="/mnt/tmp/argus-rl.log"
SD_MOUNT="/mnt/tmp/sd"
PARA_ENV="/mnt/para/argus-rl.env"

# Universal fleet defaults: restore factory MAC from mtd7, run DHCP first via udhcpc,
# and fall back to generic static CAM_IP (192.168.0.3) only if DHCP fails (never bricks).
CAM_IP="${CAM_IP:-192.168.0.3}"
CAM_NETMASK="${CAM_NETMASK:-255.255.255.0}"
CAM_GW="${CAM_GW:-}"
CAM_MAC="${CAM_MAC:-}"
CAM_DHCP="${CAM_DHCP:-1}"
CAM_AUTH_USER=""
ARGUS_RL_USER="admin"
ARGUS_RL_PASS=""
CAM_NO_AUDIO="0"
CAM_WATCHDOG="0"
CAM_IR_MODE="auto"
CAM_IR_LED_PERCENT="100"
CAM_USE_SD_BIN="0"

is_valid_mac() {
    case "$1" in
        [0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f]:[0-9A-Fa-f][0-9A-Fa-f])
            case "$1" in
                00:00:00:00:00:00|[Ff][Ff]:[Ff][Ff]:[Ff][Ff]:[Ff][Ff]:[Ff][Ff]:[Ff][Ff]) return 1 ;;
                *) return 0 ;;
            esac
            ;;
        *) return 1 ;;
    esac
}

# Read factory MAC from mtd7 (sp) StaticParameter XML (abi-spec/09-board-peripherals.md §6.4).
# Uses nanddump (skips NAND bad blocks) with dd fallback; handles binary "CSPS" prefix
# and both single-line and multi-line XML; completely non-fatal if absent.
parse_sp_mac() {
    awk '
        {
            if (match($0, /<MacAddr>[0-9A-Fa-f:]+<\/MacAddr>/)) {
                m = substr($0, RSTART + 9, RLENGTH - 19)
            }
            if (match($0, /<TmpMacAddr>[0-9A-Fa-f:]+<\/TmpMacAddr>/)) {
                t = substr($0, RSTART + 12, RLENGTH - 25)
            }
            if (index($0, "</StaticParameter>") > 0) {
                exit
            }
        }
        END {
            if (m != "") print m
            else if (t != "") print t
        }
    ' 2>/dev/null || true
}

read_factory_mac() {
    if [ ! -r /dev/mtd7 ]; then
        return 0
    fi
    raw_mac=""
    if command -v nanddump >/dev/null 2>&1; then
        raw_mac="$(nanddump -l 65536 /dev/mtd7 2>/dev/null | parse_sp_mac)"
    fi
    if [ -z "$raw_mac" ]; then
        raw_mac="$(dd if=/dev/mtd7 bs=65536 count=1 2>/dev/null | parse_sp_mac)"
    fi
    if is_valid_mac "$raw_mac"; then
        printf '%s' "$raw_mac"
    fi
}

apply_mac_if_valid() {
    mac="$1"
    if [ -n "$mac" ] && is_valid_mac "$mac"; then
        printf '[vg_boot] setting eth0 MAC %s\n' "$mac" >> "$LOG_FILE"
        ifconfig eth0 down >> "$LOG_FILE" 2>&1 || true
        ifconfig eth0 hw ether "$mac" >> "$LOG_FILE" 2>&1 || true
        ifconfig eth0 up >> "$LOG_FILE" 2>&1 || true
    fi
}

apply_static_ip() {
    ifconfig eth0 "$CAM_IP" netmask "$CAM_NETMASK" up >> "$LOG_FILE" 2>&1 || true
    if [ -n "$CAM_GW" ]; then
        route add default gw "$CAM_GW" dev eth0 >> "$LOG_FILE" 2>&1 || true
    fi
}

# Atomically persist microSD auth.env to writable YAFFS2 flash (/mnt/para/argus-rl.env)
# when missing or changed, using verified BusyBox applets only. Never logs file contents.
persist_sd_auth_env() {
    sd_auth="$1"
    if [ ! -r "$sd_auth" ] || [ ! -s "$sd_auth" ]; then
        return 0
    fi
    sd_md5="$(md5sum "$sd_auth" 2>/dev/null | awk '{print $1}')"
    para_md5=""
    if [ -r "$PARA_ENV" ]; then
        para_md5="$(md5sum "$PARA_ENV" 2>/dev/null | awk '{print $1}')"
    fi
    if [ -z "$sd_md5" ] || [ "$sd_md5" = "$para_md5" ]; then
        return 0
    fi
    tmp_env="${PARA_ENV}.tmp"
    if cp "$sd_auth" "$tmp_env" && chmod 600 "$tmp_env" && mv -f "$tmp_env" "$PARA_ENV"; then
        sync
        printf '[vg_boot] persisted auth.env to %s\n' "$PARA_ENV" >> "$LOG_FILE"
    else
        rm -f "$tmp_env" 2>/dev/null || true
        printf '[vg_boot] warning: failed to persist auth.env to %s\n' "$PARA_ENV" >> "$LOG_FILE"
    fi
}

# 1. Restore factory MAC from mtd7 (sp) and bring up loopback first.
ifconfig lo 127.0.0.1 up >/dev/null 2>&1 || true
FACTORY_MAC="$(read_factory_mac)"
if [ -n "$FACTORY_MAC" ]; then
    apply_mac_if_valid "$FACTORY_MAC"
fi

# 2. Wait up to 5 s for async mmc_na51055 card enumeration, then mount FAT32 microSD read-only.
SD_DEV=""
i=0
while [ "$i" -lt 5 ]; do
    if [ -b /dev/mmcblk0p1 ]; then
        SD_DEV="/dev/mmcblk0p1"
        break
    fi
    if [ -b /dev/mmcblk0 ] && [ "$i" -ge 2 ]; then
        SD_DEV="/dev/mmcblk0"
        break
    fi
    sleep 1
    i=$((i + 1))
done

if [ -n "$SD_DEV" ]; then
    mkdir -p "$SD_MOUNT"
    if mount -t vfat -o ro "$SD_DEV" "$SD_MOUNT" >> "$LOG_FILE" 2>&1; then
        printf '[vg_boot] mounted %s ro at %s\n' "$SD_DEV" "$SD_MOUNT" >> "$LOG_FILE"
        persist_sd_auth_env "$SD_MOUNT/argus-rl/auth.env"
    else
        printf '[vg_boot] mount %s at %s failed (non-fatal)\n' "$SD_DEV" "$SD_MOUNT" >> "$LOG_FILE"
    fi
else
    printf '[vg_boot] no /dev/mmcblk0* block device after 5s\n' >> "$LOG_FILE"
    ls -la /dev/mmc* >> "$LOG_FILE" 2>&1 || true
fi

# 3. Load baked-in /mnt/app/auth.env default first, then persisted flash env, then optional microSD overrides (never log contents).
for env_file in /mnt/app/auth.env "$PARA_ENV" "$SD_MOUNT/argus-rl/net.env" "$SD_MOUNT/argus-rl/auth.env"; do
    if [ -r "$env_file" ]; then
        printf '[vg_boot] sourcing %s\n' "$env_file" >> "$LOG_FILE"
        # shellcheck disable=SC1090 # runtime-provided optional override files on camera
        . "$env_file"
    fi
done

# 4. Apply optional explicit MAC override before DHCP/static network configuration.
if [ -n "$CAM_MAC" ] && [ "$CAM_MAC" != "$FACTORY_MAC" ]; then
    apply_mac_if_valid "$CAM_MAC"
fi

# 5. Configure eth0: DHCP-first (default CAM_DHCP=1) with unbrickable static fallback.
if [ "$CAM_DHCP" = "1" ]; then
    # Truncate /mnt/tmp/resolv.conf (default.script appends) and clear S25_Net's 192.168.0.3.
    : > /mnt/tmp/resolv.conf
    ifconfig eth0 0.0.0.0 up >> "$LOG_FILE" 2>&1 || true
    printf '[vg_boot] running foreground udhcpc on eth0\n' >> "$LOG_FILE"
    udhcpc -n -q -t 5 -T 2 -i eth0 -s /usr/share/udhcpc/default.script >> "$LOG_FILE" 2>&1 || true
    ETH0_IP="$(ifconfig eth0 2>/dev/null | grep -F "inet addr:" | awk '{ sub(/.*inet addr:/, ""); sub(/[[:space:]].*/, ""); print; exit }')"
    if [ -n "$ETH0_IP" ] && [ "$ETH0_IP" != "0.0.0.0" ]; then
        printf '[vg_boot] dhcp bound eth0 %s\n' "$ETH0_IP" >> "$LOG_FILE"
        udhcpc -b -i eth0 -r "$ETH0_IP" -s /usr/share/udhcpc/default.script >/dev/null 2>&1 &
    else
        printf '[vg_boot] dhcp failed; falling back to static %s/%s\n' "$CAM_IP" "$CAM_NETMASK" >> "$LOG_FILE"
        apply_static_ip
    fi
else
    printf '[vg_boot] configuring static eth0 %s/%s\n' "$CAM_IP" "$CAM_NETMASK" >> "$LOG_FILE"
    apply_static_ip
fi

# 6. Optional microSD boot override hook (runs in background so start_app completes cleanly).
if [ -r "$SD_MOUNT/argus-rl/boot.sh" ]; then
    printf '[vg_boot] launching %s/argus-rl/boot.sh\n' "$SD_MOUNT" >> "$LOG_FILE"
    sh "$SD_MOUNT/argus-rl/boot.sh" >> "$LOG_FILE" 2>&1 &
    exit 0
fi

# 7. Background supervisor loop: runs flashed /mnt/app/argus-rl by default so OTA
# upgrades are never shadowed by an older binary left on microSD. Set CAM_USE_SD_BIN=1
# in net.env to explicitly override with the microSD binary (staged into /mnt/tmp RAM).
(
    export ARGUS_RL_PASS
    while true; do
        BIN="/mnt/app/argus-rl"
        if [ "$CAM_USE_SD_BIN" = "1" ] && [ -r "$SD_MOUNT/argus-rl/argus-rl" ]; then
            if cp "$SD_MOUNT/argus-rl/argus-rl" /mnt/tmp/argus-rl && chmod 755 /mnt/tmp/argus-rl; then
                BIN="/mnt/tmp/argus-rl"
            fi
        fi

        auth_user="${ARGUS_RL_USER:-${CAM_AUTH_USER:-admin}}"
        set -- "$BIN" \
            --rtsp-bind '[::]:554' \
            --http-bind '[::]:8080' \
            --auth-user "$auth_user" \
            --ir-mode "$CAM_IR_MODE" \
            --ir-led-percent "$CAM_IR_LED_PERCENT" \
            --recovery-on-hdal-error \
            --ota-mtd9-device /dev/mtd9

        if [ "$CAM_NO_AUDIO" = "1" ]; then
            set -- "$@" --no-audio
        fi
        if [ "$CAM_WATCHDOG" = "1" ]; then
            set -- "$@" --watchdog
        fi

        printf '[vg_boot] starting %s\n' "$BIN"
        "$@"
        rc=$?
        printf '[vg_boot] %s exited rc=%s; restarting in 2s\n' "$BIN" "$rc"
        sleep 2
    done
) >> "$LOG_FILE" 2>&1 &

exit 0
