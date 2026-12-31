#!/bin/sh
# udhcpc-hook.sh — BusyBox udhcpc wrapper for /mnt/app/vg_boot.sh.
#
# Records the first valid IPv4/hostname token from DHCP Option 42 ($ntpsrv,
# requested via `udhcpc -O ntpsrv`) into /mnt/tmp/dhcp_ntp, then chains to
# /usr/share/udhcpc/default.script. Zero hardcoded network addresses.

set -fu

DHCP_NTP_FILE="${DHCP_NTP_FILE:-/mnt/tmp/dhcp_ntp}"
UDHCPC_DEFAULT_SCRIPT="${UDHCPC_DEFAULT_SCRIPT:-/usr/share/udhcpc/default.script}"

is_valid_ntp_host() {
    host="$1"
    case "$host" in
        ''|*[!A-Za-z0-9._-]*|-*|.*|*..) return 1 ;;
    esac
    if [ "${#host}" -gt 253 ]; then
        return 1
    fi
    return 0
}

action="${1:-}"
case "$action" in
    bound|renew)
        first_ntp=""
        for tok in ${ntpsrv:-}; do
            if is_valid_ntp_host "$tok"; then
                first_ntp="$tok"
                break
            fi
        done
        if [ -n "$first_ntp" ]; then
            tmp_ntp="${DHCP_NTP_FILE}.tmp.$$"
            if printf '%s\n' "$first_ntp" > "$tmp_ntp" 2>/dev/null; then
                mv -f "$tmp_ntp" "$DHCP_NTP_FILE" 2>/dev/null || rm -f "$tmp_ntp" 2>/dev/null || true
            else
                rm -f "$tmp_ntp" 2>/dev/null || true
            fi
        else
            rm -f "$DHCP_NTP_FILE" 2>/dev/null || true
        fi
        ;;
    leasefail|nak)
        rm -f "$DHCP_NTP_FILE" 2>/dev/null || true
        ;;
    deconfig)
        # Do not delete $DHCP_NTP_FILE on deconfig: background `udhcpc -b` invokes
        # deconfig on startup right after foreground `udhcpc -n -q` bound and wrote
        # $DHCP_NTP_FILE; vg_boot.sh already clears stale state before foreground DHCP.
        ;;
esac

if [ -x "$UDHCPC_DEFAULT_SCRIPT" ]; then
    exec "$UDHCPC_DEFAULT_SCRIPT" "$@"
fi
exit 0
