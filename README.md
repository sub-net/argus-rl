# argus-rl

Cleanroom Rust IP camera daemon and Novatek HDAL/board crates targeting ARMv7 hard-float Linux (`armv7-unknown-linux-gnueabihf`, glibc 2.30, Cortex-A9).

Zero bloated dependencies: `rtsp-server` and `nvt-pak` use pure Rust `std`, and all hardware/daemon crates depend only on `libc` and workspace crates.

- **Canonical repository:** <https://git.exil.es/Sub-Net-Public/argus-rl>
- **GitHub mirror:** <https://github.com/sub-net/argus-rl> · **All Sub-Net OSS:** <https://github.com/sub-net>

> **Hardware Compatibility & Brick/Recovery Warning**
>
> - **Tested ONLY on Reolink RLC-820A board revision `IPC_56064M8MP` (Novatek NT98566 / NA51089).**
> - **NO WARRANTY:** Provided under the MIT-NC License as-is. You flash your hardware at your own risk.
> - **Brick & UART recovery risk:** Flashing an incompatible board revision, an invalid `mtd5` UBI/SquashFS image, or losing PoE power while U-Boot writes `mtd5` can leave the camera unreachable over Ethernet. Recovery then requires opening the camera for UART (`/dev/ttyS0`, `115200 8N1`, `Ctrl+C` in U-Boot) and reflashing a valid stock image.
> - **On-device prerequisites:** This project replaces only the `/mnt/app` (`mtd5`) application partition. You supply your own on-device rootfs (`mtd4`), kernel modules, ISP `.cfg` files, and `/usr/lib/libhdal.so` (loaded at runtime via `dlopen`).
> - **Cleanroom provenance:** Written strictly from cleanroom hardware ABI specifications with zero vendor source or binaries redistributed.

## Architecture & Features

- **Memory footprint:** `~2.5–3.1 MiB` steady-state RSS on 128 MiB Linux RAM + 128 MiB HDAL media RAM.
- **Dual-stream video + audio:**
  - RTSP `/main`: `3840×2160` @ `25 fps` H.265 + `16 kHz` mono AAC-LC (RFC 7798 + RFC 3640, RTSP-over-TCP).
  - RTSP `/sub`: `640×360` @ `7 fps` H.264 video-only (RFC 6184, RTSP-over-TCP).
- **Pre-H.265 native 4K hardware JPEG:** `GET /snapshot.jpg?quality=1..100` (`TRIG_SNAPSHOT` via reusable pool-`0x64` DMA block, validated `FFD8..FFD9`).
- **Board peripherals:** Auto sensor detection (`/proc/sen_det/sen_name`), `/dev/nvt_isp` 3DNR hardware motion detection, SAR-ADC + ISP-LV day/night `DayNightController`, IR-cut coil guard (`<= 300 ms`), IR LED PWM1, and optional `/dev/watchdog` magic-close (`'V'`).
- **Unbrickable field OTA & recovery:** `--recovery-on-hdal-error` keeps HTTP diagnostics and OTA reachable even if HDAL init fails; `POST /api/v1/ota/pak` validates headers and whole-`.pak` + per-slot CRC32s in constant RAM, streams to `/dev/mtd9` (`MEMGETBADBLOCK`-aware), and writes the `"SPUB"` U-Boot trigger descriptor to PEB 0 last.

### Workspace Crates

| Crate | Purpose | External Deps |
|---|---|---|
| `crates/nvt-hdal-sys` | Cleanroom Novatek HDAL FFI types, compile-time layout assertions, runtime `dlopen("/usr/lib/libhdal.so")` loader | `libc` |
| `crates/nvt-hdal` | Safe RAII HDAL wrappers, `HdalBackend` (`Live` + host `MockBackend`), dual-stream video, 16 kHz AAC audio, HW JPEG `TRIG_SNAPSHOT` | `libc` |
| `crates/nvt-board` | `IPC_56064M8MP` peripherals: sensor detect, `/dev/nvt_isp` tuning/AE/3DNR motion, day/night IR-cut/PWM, `/dev/watchdog` | `libc` |
| `crates/nvt-pak` | Cleanroom v1 `.pak` firmware container builder and verifier (`build` / `verify`) | none (`std`) |
| `crates/rtsp-server` | Pure-Rust RFC 2326 RTSP-over-TCP server with H.265/H.264/AAC RTP packetizers, SDP builder, constant-time Basic auth | none (`std`) |
| `crates/hdal-smoke` | Standalone dual-stream HDAL smoke-test binary (Annex-B VPS/SPS/PPS/IDR check + clean reverse teardown) | `libc` |
| `crates/argus-rl` | Production camera daemon (RTSP, HTTP snapshots/API/metrics, IR/motion, degraded recovery, streaming `mtd9` OTA) | `libc` |

## Build & Cross-Compile

Host unit & E2E tests (uses `MockBackend`, runs on `x86_64`):

```bash
cargo fmt --all -- --check
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo test --locked --workspace
```

ARMv7 hard-float release build targeting **glibc 2.30** (`Cortex-A9`) using [`cargo-zigbuild`](https://github.com/rust-cross/cargo-zigbuild) and Zig:

```bash
rustup target add armv7-unknown-linux-gnueabihf
CARGO_TARGET_ARMV7_UNKNOWN_LINUX_GNUEABIHF_RUSTFLAGS="-C target-cpu=cortex-a9" \
  cargo zigbuild --locked --release \
  --target armv7-unknown-linux-gnueabihf.2.30 \
  --bin hdal-smoke \
  --bin argus-rl
```

> Avoid host cross-compilers linked against glibc `>= 2.34` or 64-bit `time_t` (`_time64`), which fail to load on glibc 2.30 camera rootfs.

## Building an `mtd5`-Only `.pak` Image

Requires `squashfs-tools` (`mksquashfs`) and `mtd-utils` (`ubinize`):

```bash
cargo build --locked --release --bin nvt-pak

# Optional: prepare credentials to bake into /mnt/app/auth.env (0600)
cp deploy/mtd5/auth.env.example /tmp/auth.env
chmod 600 /tmp/auth.env
# Edit /tmp/auth.env with your camera credentials (never commit it)

./scripts/build-mtd5-pak.sh \
  --bin-dir target/armv7-unknown-linux-gnueabihf/release \
  --nvt-pak target/release/nvt-pak \
  --version v0.4.1 \
  --auth-env /tmp/auth.env \
  --out-dir target/pak

rm -f /tmp/auth.env
```

`scripts/build-mtd5-pak.sh` intentionally omits stock `dvr.xml` and `watchdog_monitor_start`, checks SquashFS and UBI PEB bounds, and verifies the resulting `.pak` with `nvt-pak verify`.

## Flashing, OTA Updates, and Emergency Revert

### 1. First Flash (Stock Firmware -> `argus-rl`)

1. Confirm your camera reports hardware version **`IPC_56064M8MP`** before flashing.
2. Keep a verified copy of the official stock `.pak` for your camera on hand as an emergency revert image.
3. Configure a static DHCP lease for the camera's factory MAC address on your camera VLAN (boot defaults to factory MAC from `/dev/mtd7` + DHCP-first with `192.168.0.3` static fallback; see `deploy/mtd5/net.env.example`).
4. Upload `target/pak/IPC_56064M8MP.argus_rl_<ver>.pak` through the stock firmware upgrade UI with **`Reset Configuration` unchecked (`restoreCfg=0`)**.
5. Do not disconnect PoE power for 60–90 s while U-Boot writes `mtd5` and reboots.
6. Confirm the daemon came up: `curl -fsS http://<camera-ip>:8080/healthz`.

### 2. Subsequent HTTP OTA Updates (~30 s)

```bash
curl --fail-with-body -u "admin:${CAM_PASS}" -X POST \
  --data-binary "@IPC_56064M8MP.argus_rl_<ver>.pak" \
  "http://<camera-ip>:8080/api/v1/ota/pak"

curl --fail-with-body -u "admin:${CAM_PASS}" -X POST \
  "http://<camera-ip>:8080/api/v1/reboot"
```

### 3. Emergency Revert to Stock Firmware

Stream your verified stock `.pak` to `POST /api/v1/ota/pak` and call `POST /api/v1/reboot`, or place an override script at `argus-rl/boot.sh` on a FAT32 microSD card (mounted read-only at `/mnt/tmp/sd`).

### 4. RAM-Only Smoke Testing (Optional)

To test `hdal-smoke` without touching flash, stage `hdal-smoke` and `scripts/ram-smoke.sh` into `/mnt/tmp/` (20 MiB tmpfs) and run:

```sh
/mnt/tmp/ram-smoke.sh --inspect-only
/mnt/tmp/ram-smoke.sh --bin /mnt/tmp/hdal-smoke --frames 50
```

## HTTP, RTSP & Metrics API

| Protocol / Endpoint | Auth | Description |
|---|---|---|
| `rtsp://<camera-ip>:554/main` | Basic (if configured) | `3840×2160` H.265 + `16 kHz` mono AAC-LC (TCP interleaved) |
| `rtsp://<camera-ip>:554/sub` | Basic (if configured) | `640×360` @ `7 fps` H.264 video-only (TCP interleaved) |
| `GET /healthz` | None | JSON health status (`"ok"` or `"degraded"` + `hdal_error`), sensor, counters, IR/motion state |
| `GET /metrics` | None | Prometheus exposition (`text/plain; version=0.0.4`): video/audio frames & bytes, RSS, IR, motion |
| `GET /snapshot.jpg[?quality=1..100]` | Basic (if configured) | Native 4K hardware JPEG snapshot (`image/jpeg`, default quality 90) |
| `GET /api/v1/motion` | Basic (if configured) | ISP 3DNR hardware motion status JSON |
| `GET / POST /api/v1/ir` | Basic (if configured) | Query or set day/night IR mode (`auto`/`day`/`night`) and IR LED PWM percent |
| `GET /api/v1/diag` | Basic (if configured) | Bounded `dmesg`, `meminfo`, sensor, MAC/routing, and non-secret env presence (`present (<N> bytes)` / `absent`) |
| `POST /api/v1/smoke` | Basic (if configured) | Run `hdal-smoke` in degraded recovery mode (`409 Conflict` when live) |
| `POST /api/v1/ota/pak` | Basic (if configured) | Constant-RAM streaming `.pak` staging to `/dev/mtd9` (atomic PEB-0-last `"SPUB"`) |
| `POST /api/v1/reboot` | Basic (if configured) | Graceful HDAL/IR teardown, `sync()`, and kernel reboot |

## Generic `go2rtc` Configuration Example

```yaml
streams:
  camera_main:
    - "rtsp://admin:${CAM_PASSWORD}@<camera-ip>:554/main"
    - "http://admin:${CAM_PASSWORD}@<camera-ip>:8080/snapshot.jpg"
  camera_sub:
    - "rtsp://admin:${CAM_PASSWORD}@<camera-ip>:554/sub"
    - "ffmpeg:camera_sub#video=mjpeg"
```

Using `http://...:<port>/snapshot.jpg` pulls native hardware JPEG frames directly from the camera, eliminating 4K H.265 -> MJPEG CPU transcoding on the NVR host.

## License

MIT-NC — see [LICENSE](LICENSE).
