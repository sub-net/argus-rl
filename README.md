# argus-rl

Cleanroom Rust IP camera daemon and Novatek HDAL/board crates targeting ARMv7 hard-float Linux (`armv7-unknown-linux-gnueabihf`, glibc 2.30, Cortex-A9) with preliminary AArch64 LP64 cross-build support (`aarch64-unknown-linux-gnu`, glibc 2.35).

Zero bloated dependencies: `rtsp-server`, `nvt-pak`, and `onvif-lite` use pure Rust `std`, and all hardware/daemon crates depend only on `libc` and workspace crates. Since `v0.5.0`, the default backend is pure-Rust **`DirectIoctlBackend`** (`/dev/isf_flow0`, `/dev/nvtmpp`, `/proc/nvt_videosprite`) with **zero `libhdal.so` dependency** (optional rollback to `LibHdalBackend` via `--libhdal` / `CAM_DIRECT_IOCTL="0"`).

- **Canonical repository:** <https://git.exil.es/Sub-Net-Public/argus-rl>
- **GitHub mirror:** <https://github.com/sub-net/argus-rl> · **All Sub-Net OSS:** <https://github.com/sub-net>

> **Hardware Compatibility & Brick/Recovery Warning**
>
> - **Tested ONLY on Reolink RLC-820A board revision `IPC_56064M8MP` (Novatek NT98566 / NA51089).**
> - **NO WARRANTY:** Provided under the MITNC-1.1 License (`LicenseRef-MITNC-1.1`) as-is. You flash your hardware at your own risk.
> - **Brick & UART recovery risk:** Flashing an incompatible board revision, an invalid `mtd5` UBI/SquashFS image, or losing PoE power while U-Boot writes `mtd5` can leave the camera unreachable over Ethernet. Recovery then requires opening the camera for UART (`/dev/ttyS0`, `115200 8N1`, `Ctrl+C` in U-Boot) and reflashing a valid stock image.
> - **On-device prerequisites:** This project replaces only the `/mnt/app` (`mtd5`) application partition. You supply your own on-device rootfs (`mtd4`), kernel modules, and ISP `.cfg` files. `/usr/lib/libhdal.so` is only needed if you opt into `--libhdal` (`CAM_DIRECT_IOCTL="0"`).
> - **Cleanroom provenance:** Written strictly from cleanroom hardware ABI specifications with zero vendor source or binaries redistributed.

## Architecture & Features

- **Memory footprint:** `~2.3–2.7 MiB` steady-state RSS under default `DirectIoctlBackend` on 128 MiB Linux RAM + 128 MiB HDAL media RAM.
- **Dual-stream video + audio with RTCP sync:**
  - RTSP `/main`: `3840×2160` @ `25 fps` H.265 + `16 kHz` mono AAC-LC (RFC 7798 + RFC 3640, RTSP-over-TCP).
  - RTSP `/sub`: `640×360` @ `7 fps` H.264 video-only (RFC 6184, RTSP-over-TCP).
  - RFC 3550 **RTCP Sender Reports** (interleaved odd channels on IDR keyframes and every `5 s`) and synchronized RFC 2326 **`PLAY` `RTP-Info`** headers.
- **Pre-H.265 native 4K hardware JPEG:** `GET /snapshot.jpg?quality=1..100` (`TRIG_SNAPSHOT` via reusable pool-`0x64` DMA block, validated `FFD8..FFD9`).
- **Live video, ISP image & privacy mask control (persisted to `/mnt/para/argus-rl.conf`):**
  - Live bitrate, GOP, rate-control mode (`cbr`/`vbr`/`fixqp`), and FPS cadence reconfiguration for `main` and `sub` without stopping streams.
  - Up to **8 hardware IME privacy masks** (`region 0..=7`) via `/proc/nvt_videosprite` (0% CPU, no extra `nvtmpp` pools).
  - `/dev/nvt_isp` image tuning (brightness, contrast, saturation, sharpness, 2D/3D NR, mirror/flip, 50/60 Hz anti-flicker, EV, WDR).
- **Opt-in on-device NPU inference (`/dev/nvt_ai_module0`):** Zero idle RAM/CMA overhead when disabled (default). Load any external `.nvtm` v1 model at runtime via `POST /api/v1/npu/model` (up to `16 MiB`) or at boot (`CAM_NPU_MODEL` / `CAM_NPU_MODEL_URL`, `CAM_NPU_FPS`); dynamically allocates CMA from `/dev/nvtmpp` and frees it cleanly on `DELETE /api/v1/npu/model` or shutdown. Includes a zero-dep pure-Rust YOLOv8 DFL + NMS decoder. No model weights are bundled in flash.
- **Pure-Rust ONVIF Profile S (`onvif-lite`):** Mounted directly on `:8080` (`/onvif/device_service`, `/onvif/media_service`, capability-gated `/onvif/ptz_service`) with WS-Security `UsernameToken` (`PasswordDigest` + replay cache / `PasswordText`) + HTTP Basic auth, fail-closed when unset (`GetSystemDateAndTime` stays unauthenticated per ONVIF spec). Opt out via `--no-onvif` / `CAM_ONVIF="0"`.
- **Board peripherals & telemetry:** Auto sensor detection (`/proc/sen_det/sen_name`), `/dev/nvt_isp` 3DNR hardware motion detection and VA focus sharpness stats (`GET /api/v1/focus/stats`, single-mutex `AfPtzCoordinator` + `POST /api/v1/af/sweep`), SAR-ADC + ISP-LV day/night `DayNightController`, IR-cut coil guard (`<= 300 ms` + panic-hook & early-boot GPIO 34/35 de-energize), IR LED PWM1, read-only SoC die temperature (`/sys/class/thermal/thermal_zone0/temp`), **GPIO 49 hardware reset button** (`>= 5 s` continuous active-low hold wipes `/mnt/para/argus-rl.conf` + `/mnt/para/auth.env` and reboots), optional `/dev/watchdog` magic-close (`'V'`), and automatic DHCP Option 42 / RFC 4330 SNTPv4 clock sync (`CAM_NTP_SERVER`).
- **Unbrickable field OTA & recovery:** `--recovery-on-hdal-error` keeps HTTP diagnostics and OTA reachable on init or runtime HDAL errors; `POST /api/v1/ota/pak` validates headers, partition table, and whole-`.pak` + per-slot CRC32s in constant RAM, streams to `/dev/mtd9` (`MEMGETBADBLOCK`-aware), and writes the `"SPUB"` U-Boot trigger descriptor to PEB 0 last.

### Workspace Crates

| Crate | Purpose | External Deps |
|---|---|---|
| `crates/nvt-hdal-sys` | Cleanroom Novatek HDAL FFI + direct `/dev/isf_flow0`, `/dev/nvtmpp`, `/proc/nvt_videosprite`, `/dev/nvt_ai_module0` wire structs (ILP32 + AArch64 LP64), compile-time layout assertions, optional `libhdal.so` loader | `libc` |
| `crates/nvt-hdal` | Safe RAII HDAL wrappers, `HdalBackend` (`DirectIoctlBackend`, `LibHdalBackend`, host `MockBackend`), dual-stream video, 16 kHz AAC audio, HW JPEG, live RC/FPS, HW privacy masks, opt-in NPU runtime (`.nvtm` v1 + YOLOv8 DFL/NMS) | `libc` |
| `crates/nvt-board` | Novatek peripherals: sensor detect, `/dev/nvt_isp` image/AE/WDR/3DNR/VA focus stats, `AfPtzCoordinator`, day/night IR-cut/PWM, GPIO 49 reset button, SoC thermal reader, `/dev/watchdog`, optional PTZ/AF/spotlight drivers | `libc` |
| `crates/nvt-pak` | Cleanroom v1 `.pak` and v2 `.paks` firmware container builder and verifier (`build` / `build-paks` / `verify`) | none (`std`) |
| `crates/rtsp-server` | Pure-Rust RFC 2326 RTSP-over-TCP server with H.265/H.264/AAC RTP packetizers, RFC 3550 RTCP SR, synchronized `PLAY` `RTP-Info`, SDP builder, constant-time Basic auth | none (`std`) |
| `crates/onvif-lite` | Pure-Rust ONVIF Profile S SOAP 1.1/1.2 server (`Device`, `Media`, capability-gated `PTZ`) with SHA-1 WS-UsernameToken `PasswordDigest` + replay cache | none (`std`) |
| `crates/hdal-smoke` | Standalone dual-stream HDAL smoke-test binary (`--direct-ioctl` or `libhdal.so`, Annex-B VPS/SPS/PPS/IDR check + clean reverse teardown) | `libc` |
| `crates/argus-rl` | Production camera daemon (RTSP, ONVIF Profile S, HTTP snapshots/API/metrics, opt-in NPU runner, persistence, SNTP, IR/motion/image/video/masks/AF, GPIO 49 reset, degraded recovery, streaming `mtd9` OTA) | `libc` |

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

AArch64 LP64 cross-build targeting **glibc 2.35** (verified in CI with `readelf`: `ELF64 AArch64`, `/lib/ld-linux-aarch64.so.1`, `GLIBC <= 2.35`, zero `libhdal.so`):

```bash
rustup target add aarch64-unknown-linux-gnu
cargo zigbuild --locked --release \
  --target aarch64-unknown-linux-gnu.2.35 \
  --bin hdal-smoke \
  --bin argus-rl
```

> Avoid host cross-compilers linked against newer glibc symbols or ARMv7 64-bit `time_t` (`_time64`), which fail to load on camera rootfs.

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
  --version v0.6.0 \
  --auth-env /tmp/auth.env \
  --out-dir target/pak

rm -f /tmp/auth.env
```

`scripts/build-mtd5-pak.sh` intentionally omits stock `dvr.xml` and `watchdog_monitor_start`, checks SquashFS and UBI PEB bounds, and verifies the resulting `.pak` with `nvt-pak verify`. Public CI releases always publish unauthenticated `.pak` images.

## Runtime Configuration & Boot Environment (`deploy/mtd5/vg_boot.sh`)

`vg_boot.sh` parses optional env files with a strict allowlist `KEY=VALUE` parser (no shell sourcing or `eval`) in order:

1. `/mnt/app/auth.env` (optional baked defaults)
2. `/mnt/para/argus-rl.env` (persistent network/runtime overrides — see `deploy/mtd5/net.env.example`)
3. `/mnt/para/auth.env` (`0600` persistent credentials, separate from `argus-rl.env`)
4. `/mnt/tmp/sd/argus-rl/net.env` and `/mnt/tmp/sd/argus-rl/auth.env` (optional microSD overrides; SD `auth.env` is atomically persisted to `/mnt/para/auth.env`)

Key runtime environment variables:

- `CAM_DIRECT_IOCTL="1"` *(default)* — runs `argus-rl --direct-ioctl` (zero `libhdal.so`). Set `CAM_DIRECT_IOCTL="0"` in `/mnt/para/argus-rl.env` or SD `net.env` to roll back to `--libhdal`.
- `CAM_NTP_SERVER=""` *(default empty)* — automatically uses DHCP Option 42 (`ntpsrv`, captured via `udhcpc-hook.sh`) when offered by your DHCP server (`UDP :123`, 1 h resync with backoff), stays disabled if none is offered, or set `CAM_NTP_SERVER="off"` to opt out explicitly (or set an explicit IP/hostname to override DHCP).
- `CAM_NPU_MODEL=""` / `CAM_NPU_MODEL_URL=""` / `CAM_NPU_FPS=""` *(default empty/disabled)* — opt-in on-device `.nvtm` v1 NPU model path or `http://` URL (mutually exclusive) and inference rate cap (`0.1..=10.0`, default `2.0`). Models are kept external to flash and can also be uploaded/unloaded dynamically at runtime via `/api/v1/npu/model`.
- `CAM_ONVIF="1"` *(default enabled)* — set `CAM_ONVIF="0"` (`--no-onvif`) to disable ONVIF Profile S SOAP endpoints on `:8080`.
- `/mnt/para/argus-rl.conf` (`0600`) — atomically persisted runtime settings (image controls, video RC/FPS, privacy masks, motion config, IR mode).
- **Hardware factory reset:** hold the camera reset button (**GPIO 49**, active-low) continuously for **`>= 5 s`** to wipe `/mnt/para/argus-rl.conf` and `/mnt/para/auth.env` and reboot.

## Flashing, OTA Updates, and Emergency Revert

### 1. First Flash (Stock Firmware -> `argus-rl`)

1. Confirm your camera reports hardware version **`IPC_56064M8MP`** before flashing.
2. Keep a verified copy of the official stock `.pak` for your camera on hand as an emergency revert image.
3. Configure a static DHCP lease for the camera's factory MAC address on your camera VLAN (boot restores factory MAC from `/dev/mtd7` and runs DHCP-first with `192.168.0.3` static fallback; see `deploy/mtd5/net.env.example`).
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

> **Fail-closed admin security:** When no password (`ARGUS_RL_PASS`) is configured, all mutating `POST`/`DELETE` endpoints and `GET /api/v1/diag` return **`403 Forbidden`** unless `--allow-unauthenticated-admin` is explicitly passed. Read-only `/healthz`, `/metrics`, `/snapshot.jpg`, and status `GET` endpoints stay accessible when auth is unset, or require HTTP Basic auth (`401`) when configured.

| Protocol / Endpoint | Auth | Description |
|---|---|---|
| `rtsp://<camera-ip>:554/main` | Basic (if set) | `3840×2160` H.265 + `16 kHz` mono AAC-LC (TCP interleaved, RTCP SR + `RTP-Info`) |
| `rtsp://<camera-ip>:554/sub` | Basic (if set) | `640×360` @ `7 fps` H.264 video-only (TCP interleaved, RTCP SR + `RTP-Info`) |
| `GET /healthz` | None | JSON health (`"ok"` / `"degraded"`), sensor, `soc_temp_celsius`, `capabilities.{ptz,zoom,light}`, `stalled_streams`, counters, IR/motion state |
| `GET /metrics` | None | Prometheus exposition (`text/plain; version=0.0.4`): video/audio frames & bytes, RSS, IR, motion, plus additive `argus_rl_soc_temp_celsius`, `argus_rl_rtcp_sr_sent_total`, `argus_rl_ntp_synced`, `argus_rl_ntp_offset_seconds`, `argus_rl_npu_loaded`, `argus_rl_npu_inferences_total`, `argus_rl_npu_last_infer_ms`, `argus_rl_npu_detections_count` |
| `GET /snapshot.jpg[?quality=1..100]` | Basic (if set) | Native 4K hardware JPEG snapshot (`image/jpeg`, default quality 90) |
| `GET /api/v1/motion` | Basic (if set) | ISP 3DNR hardware motion status JSON |
| `GET / POST /api/v1/motion/config` | Basic (`POST` fail-closed) | Query or update `{"block_threshold":1..=100,"min_active_blocks":1..=64,"cooldown_ms":0..=600000}` (persisted) |
| `GET / POST /api/v1/ir` | Basic (`POST` fail-closed) | Query or set day/night IR mode (`auto`/`day`/`night`) and IR LED PWM percent (persisted) |
| `GET / POST /api/v1/image` | Basic (`POST` fail-closed) | Query or update ISP image controls (`brightness`, `contrast`, `saturation`, `sharpness`, `nr_2d`, `nr_3d` `0..=200`; `mirror`, `flip`; `anti_flicker` `"50hz"\|"60hz"\|"off"`; `ev` `0..=32`; `wdr_enable`; `wdr_strength` `null\|0..=128`; persisted) |
| `GET / POST /api/v1/video` | Basic (`POST` fail-closed) | Query or live-reconfigure `{"stream":"main"\|"sub","bitrate_bps":32000..=16000000,"gop":1..=4096,"fps":1..=25,"rc_mode":"cbr"\|"vbr"\|"fixqp"}` (`sub` max `4000000` bps; persisted) |
| `GET / POST / DELETE /api/v1/mask` | Basic (`POST`/`DELETE` fail-closed) | Manage up to 8 HW privacy masks: `POST {"region":0..=7,"x":0..=3840,"y":0..=2160,"width":1..=3840,"height":1..=2160,"color_rgb":0..=16777215?,"alpha":0..=255?}`; `DELETE /api/v1/mask` (all) or `/api/v1/mask/<0..=7>` / `?region=<0..=7>` (persisted) |
| `POST /api/v1/auth` | Basic (fail-closed) | Rotate credentials `{"user":"..."?,"pass":"..."}` — atomically writes `0600` `/mnt/para/auth.env` with read-back verification and swaps live HTTP auth immediately |
| `POST / DELETE /api/v1/npu/model` | Basic (fail-closed) | Upload raw `.nvtm` v1 binary (`<= 16 MiB`, auth checked before reading body) to load NPU dynamically, or `DELETE` to stop worker, close `OUT_5`, and destroy CMA pool (`0 B` idle) |
| `GET /api/v1/npu/detections` | Basic (if set) | Latest NPU inference JSON (`loaded`, `model_name`, `input_w`, `input_h`, `arena_bytes`, `infer_ms`, `frame_ts_ms`, `detections:[{class_id,score,x1,y1,x2,y2}]`) |
| `GET /api/v1/focus/stats` | Basic (if set) | Live `/dev/nvt_isp` VA focus sharpness telemetry (`weighted_score`, `total_score`, `peak_cell`, `af_state`) — available on fixed-lens cameras too |
| `POST /api/v1/af/sweep` | Basic (fail-closed) | Trigger contrast-AF sweep via `AfPtzCoordinator` (`501 Not Implemented` on fixed-lens cameras) |
| `POST /onvif/{device,media,ptz}_service` | WS-UsernameToken / Basic (fail-closed) | ONVIF Profile S SOAP 1.1/1.2 (`GetSystemDateAndTime` unauthenticated per spec; PTZ capability-gated; disable via `--no-onvif` / `CAM_ONVIF="0"`) |
| `GET / POST /api/v1/{ptz,zoom,light}` | Basic (`POST` fail-closed) | Capability-gated PTZ, optical zoom/AF, and spotlight controls (`501 Not Implemented` on fixed-lens cameras) |
| `GET /api/v1/diag` | Basic (fail-closed) | Bounded `dmesg`, `meminfo`, sensor, MAC/routing, credential-redacted log tail, and non-secret env presence |
| `POST /api/v1/smoke` | Basic (fail-closed) | Run `hdal-smoke` in degraded recovery mode (`409 Conflict` when live) |
| `POST /api/v1/ota/pak` | Basic (fail-closed) | Constant-RAM streaming `.pak` staging to `/dev/mtd9` (atomic PEB-0-last `"SPUB"`) |
| `POST /api/v1/reboot` | Basic (fail-closed) | Graceful HDAL/IR/spotlight teardown, `sync()`, and kernel reboot |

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

MITNC-1.1 (`LicenseRef-MITNC-1.1`) — see [LICENSE](LICENSE).
