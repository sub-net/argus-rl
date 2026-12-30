//! CLI for building and verifying v1 `.pak` and v2 `.paks` firmware images.

use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use nvt_pak::{
    BOARD_VER_IPC_56064M8MP, ContainerKind, DEFAULT_IMAGE_VERSION, PAK_MAGIC_OFFLINE,
    PAK_MAGIC_STANDARD, PAKS_MAGIC_REOL, PAKS_MAGIC_STANDARD, PakBuilder, PaksBoardBuilder,
    PaksBuilder, PaksImageInput, PartitionSlot, detect_container_magic, verify_pak_reader,
    verify_paks_reader,
};

const USAGE: &str = "\
Usage:
  nvt-pak build [OPTIONS] --out <OUT.pak>
  nvt-pak build-paks --board-id <ID> --image <NAME>:<DST_ADDR>:<PART_SIZE>:<VER>:<PATH> [...] --out <OUT.paks>
  nvt-pak verify <FILE.pak|FILE.paks>

Build options (v1 .pak; at least one payload required):
  --loader <PATH>       Attach mtd0 Novatek IPL payload
  --fdt <PATH>          Attach mtd1 FDT payload (0xd00dfeed)
  --uboot <PATH>        Attach mtd2 BCL1 U-Boot payload
  --kernel <PATH>       Attach mtd3 legacy uImage kernel payload
  --rootfs <PATH>       Attach mtd4 UBI# rootfs payload
  --app <PATH>          Attach mtd5 UBI# app payload (<= 11 MiB)
  --version <STR>       Image descriptor version string (default: v1.0.0.1)
  --board-ver <VAL>     Header board_ver hex/dec (default: 0x4002)
  --offline             Use offline magic 0x32725923 instead of 0x32725913
  --allow-unsafe-app    Allow app payload > 0x00a60000 safe UBI reserve (still < 0x00b00000)
  --out <PATH>          Output .pak file path (required)

Build-paks options (v2 .paks; supports one or more --board-id sections):
  --board-id <ID>       Start a new BDID board section (e.g. IPC_NT18NA58MP)
  --image <SPEC>        Attach an IMGS entry to the current board:
                        <name>:<dst_addr>:<part_size>:<ver>:<path>
                        (dst_addr and part_size accept hex 0x... or decimal)
  --magic <paks|reol>   Outer magic: paks (0x50414b53, default) or reol (0x52454f4c)
  --version-flags <VAL> Outer header version_flags hex/dec (default: 0)
  --out <PATH>          Output .paks file path (required)

General options:
  -h, --help            Print this help message
  -V, --version         Print version information";

#[derive(Debug, PartialEq, Eq)]
struct BuildArgs {
    loader: Option<PathBuf>,
    fdt: Option<PathBuf>,
    uboot: Option<PathBuf>,
    kernel: Option<PathBuf>,
    rootfs: Option<PathBuf>,
    app: Option<PathBuf>,
    version: String,
    board_ver: u32,
    offline: bool,
    allow_unsafe_app: bool,
    out: PathBuf,
}

#[derive(Debug, PartialEq, Eq)]
struct PaksImageArg {
    name: String,
    dst_addr: u32,
    partition_size: u32,
    version: String,
    path: PathBuf,
}

#[derive(Debug, PartialEq, Eq)]
struct PaksBoardArg {
    board_id: String,
    images: Vec<PaksImageArg>,
}

#[derive(Debug, PartialEq, Eq)]
struct BuildPaksArgs {
    magic: u32,
    version_flags: Option<u32>,
    boards: Vec<PaksBoardArg>,
    out: PathBuf,
}

#[derive(Debug, PartialEq, Eq)]
enum Command {
    Build(BuildArgs),
    BuildPaks(BuildPaksArgs),
    Verify(PathBuf),
    Help,
    Version,
}

fn main() -> ExitCode {
    let cmd = match parse_cli(std::env::args_os().skip(1)) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("error: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };

    match cmd {
        Command::Help => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        Command::Version => {
            println!("nvt-pak {}", env!("CARGO_PKG_VERSION"));
            ExitCode::SUCCESS
        }
        Command::Build(args) => match run_build(args) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("nvt-pak build: error: {e}");
                ExitCode::FAILURE
            }
        },
        Command::BuildPaks(args) => match run_build_paks(args) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("nvt-pak build-paks: error: {e}");
                ExitCode::FAILURE
            }
        },
        Command::Verify(path) => match run_verify(path) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("nvt-pak verify: error: {e}");
                ExitCode::FAILURE
            }
        },
    }
}

fn parse_cli<I, T>(iter: I) -> Result<Command, String>
where
    I: IntoIterator<Item = T>,
    T: Into<OsString>,
{
    let mut it = iter.into_iter().map(Into::into);
    let Some(first) = it.next() else {
        return Err("missing subcommand (`build`, `build-paks`, or `verify`)".to_owned());
    };
    let sub = first
        .to_str()
        .ok_or_else(|| format!("non-UTF-8 argument: {first:?}"))?;

    match sub {
        "-h" | "--help" => Ok(Command::Help),
        "-V" | "--version" => Ok(Command::Version),
        "verify" => {
            let path = it
                .next()
                .ok_or_else(|| "missing <FILE.pak|FILE.paks> path for `verify`".to_owned())?;
            if let Some(extra) = it.next() {
                return Err(format!("unexpected argument: {extra:?}"));
            }
            Ok(Command::Verify(PathBuf::from(path)))
        }
        "build" => parse_build_args(it),
        "build-paks" => parse_build_paks_args(it),
        other => Err(format!("unknown subcommand: {other}")),
    }
}

fn parse_build_args<I>(mut it: I) -> Result<Command, String>
where
    I: Iterator<Item = OsString>,
{
    let mut loader = None;
    let mut fdt = None;
    let mut uboot = None;
    let mut kernel = None;
    let mut rootfs = None;
    let mut app = None;
    let mut version = DEFAULT_IMAGE_VERSION.to_owned();
    let mut board_ver = BOARD_VER_IPC_56064M8MP;
    let mut offline = false;
    let mut allow_unsafe_app = false;
    let mut out: Option<PathBuf> = None;

    while let Some(raw) = it.next() {
        let s = raw
            .to_str()
            .ok_or_else(|| format!("non-UTF-8 argument: {raw:?}"))?;
        if s == "-h" || s == "--help" {
            return Ok(Command::Help);
        }
        if s == "--offline" {
            offline = true;
            continue;
        }
        if s == "--allow-unsafe-app" {
            allow_unsafe_app = true;
            continue;
        }

        let (flag, val) = if let Some((k, v)) = s.split_once('=') {
            (k, OsString::from(v))
        } else {
            let v = it.next().ok_or_else(|| format!("missing value for {s}"))?;
            (s, v)
        };

        match flag {
            "--loader" => loader = Some(PathBuf::from(val)),
            "--fdt" => fdt = Some(PathBuf::from(val)),
            "--uboot" => uboot = Some(PathBuf::from(val)),
            "--kernel" => kernel = Some(PathBuf::from(val)),
            "--rootfs" => rootfs = Some(PathBuf::from(val)),
            "--app" => app = Some(PathBuf::from(val)),
            "--out" => out = Some(PathBuf::from(val)),
            "--version" => {
                version = val
                    .to_str()
                    .ok_or_else(|| "--version must be UTF-8".to_owned())?
                    .to_owned();
            }
            "--board-ver" => {
                let txt = val
                    .to_str()
                    .ok_or_else(|| "--board-ver must be UTF-8".to_owned())?;
                board_ver = parse_u32_auto(txt)
                    .ok_or_else(|| format!("invalid --board-ver value: {txt:?}"))?;
            }
            other => return Err(format!("unknown flag: {other}")),
        }
    }

    let out = out.ok_or_else(|| "missing required --out <PATH>".to_owned())?;
    if loader.is_none()
        && fdt.is_none()
        && uboot.is_none()
        && kernel.is_none()
        && rootfs.is_none()
        && app.is_none()
    {
        return Err("at least one payload flag (--app, --rootfs, --kernel, --uboot, --fdt, --loader) is required".to_owned());
    }

    Ok(Command::Build(BuildArgs {
        loader,
        fdt,
        uboot,
        kernel,
        rootfs,
        app,
        version,
        board_ver,
        offline,
        allow_unsafe_app,
        out,
    }))
}

fn parse_build_paks_args<I>(mut it: I) -> Result<Command, String>
where
    I: Iterator<Item = OsString>,
{
    let mut magic = PAKS_MAGIC_STANDARD;
    let mut version_flags: Option<u32> = None;
    let mut boards: Vec<PaksBoardArg> = Vec::new();
    let mut out: Option<PathBuf> = None;

    while let Some(raw) = it.next() {
        let s = raw
            .to_str()
            .ok_or_else(|| format!("non-UTF-8 argument: {raw:?}"))?;
        if s == "-h" || s == "--help" {
            return Ok(Command::Help);
        }

        let (flag, val) = if let Some((k, v)) = s.split_once('=') {
            (k, OsString::from(v))
        } else {
            let v = it.next().ok_or_else(|| format!("missing value for {s}"))?;
            (s, v)
        };

        match flag {
            "--board-id" => {
                let id = val
                    .to_str()
                    .ok_or_else(|| "--board-id must be UTF-8".to_owned())?
                    .to_owned();
                if id.is_empty() {
                    return Err("--board-id must not be empty".to_owned());
                }
                boards.push(PaksBoardArg {
                    board_id: id,
                    images: Vec::new(),
                });
            }
            "--image" => {
                let spec = val
                    .to_str()
                    .ok_or_else(|| "--image spec must be UTF-8".to_owned())?;
                let img = parse_paks_image_spec(spec)?;
                let board = boards
                    .last_mut()
                    .ok_or_else(|| "--image must follow a --board-id <ID> flag".to_owned())?;
                board.images.push(img);
            }
            "--magic" => {
                let txt = val
                    .to_str()
                    .ok_or_else(|| "--magic must be UTF-8".to_owned())?;
                magic = match txt.to_ascii_lowercase().as_str() {
                    "paks" => PAKS_MAGIC_STANDARD,
                    "reol" => PAKS_MAGIC_REOL,
                    _ => parse_u32_auto(txt)
                        .ok_or_else(|| format!("invalid --magic value: {txt:?}"))?,
                };
            }
            "--version-flags" => {
                let txt = val
                    .to_str()
                    .ok_or_else(|| "--version-flags must be UTF-8".to_owned())?;
                version_flags = Some(
                    parse_u32_auto(txt)
                        .ok_or_else(|| format!("invalid --version-flags value: {txt:?}"))?,
                );
            }
            "--out" => out = Some(PathBuf::from(val)),
            other => return Err(format!("unknown flag: {other}")),
        }
    }

    let out = out.ok_or_else(|| "missing required --out <PATH>".to_owned())?;
    if boards.is_empty() {
        return Err("at least one --board-id <ID> section is required".to_owned());
    }
    for b in &boards {
        if b.images.is_empty() {
            return Err(format!("board {:?} has no --image entries", b.board_id));
        }
    }

    Ok(Command::BuildPaks(BuildPaksArgs {
        magic,
        version_flags,
        boards,
        out,
    }))
}

fn parse_paks_image_spec(spec: &str) -> Result<PaksImageArg, String> {
    let mut parts = spec.splitn(5, ':');
    let name = parts
        .next()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("invalid --image spec {spec:?}: missing <name>"))?;
    let dst_s = parts
        .next()
        .ok_or_else(|| format!("invalid --image spec {spec:?}: missing <dst_addr>"))?;
    let part_s = parts
        .next()
        .ok_or_else(|| format!("invalid --image spec {spec:?}: missing <part_size>"))?;
    let ver = parts
        .next()
        .ok_or_else(|| format!("invalid --image spec {spec:?}: missing <ver>"))?;
    let path_s = parts
        .next()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("invalid --image spec {spec:?}: missing <path>"))?;

    let dst_addr = parse_u32_auto(dst_s)
        .ok_or_else(|| format!("invalid <dst_addr> {dst_s:?} in --image spec {spec:?}"))?;
    let partition_size = parse_u32_auto(part_s)
        .ok_or_else(|| format!("invalid <part_size> {part_s:?} in --image spec {spec:?}"))?;

    Ok(PaksImageArg {
        name: name.to_owned(),
        dst_addr,
        partition_size,
        version: ver.to_owned(),
        path: PathBuf::from(path_s),
    })
}

fn parse_u32_auto(s: &str) -> Option<u32> {
    if let Some(hex) = s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        u32::from_str_radix(hex, 16).ok()
    } else {
        s.parse::<u32>().ok()
    }
}

fn run_build(args: BuildArgs) -> Result<(), String> {
    let magic = if args.offline {
        PAK_MAGIC_OFFLINE
    } else {
        PAK_MAGIC_STANDARD
    };
    let mut builder = PakBuilder::new()
        .with_magic(magic)
        .map_err(|e| e.to_string())?
        .with_board_ver(args.board_ver)
        .with_version(args.version)
        .map_err(|e| e.to_string())?
        .allow_unsafe_app_size(args.allow_unsafe_app);

    let inputs = [
        (PartitionSlot::Loader, args.loader),
        (PartitionSlot::Fdt, args.fdt),
        (PartitionSlot::Uboot, args.uboot),
        (PartitionSlot::Kernel, args.kernel),
        (PartitionSlot::Rootfs, args.rootfs),
        (PartitionSlot::App, args.app),
    ];

    for (slot, path_opt) in inputs {
        if let Some(path) = path_opt {
            let bytes =
                fs::read(&path).map_err(|e| format!("failed to read {}: {e}", path.display()))?;
            builder
                .set_partition(slot, bytes)
                .map_err(|e| format!("{}: {e}", path.display()))?;
        }
    }

    let file = File::create(&args.out)
        .map_err(|e| format!("failed to create {}: {e}", args.out.display()))?;
    let mut writer = BufWriter::with_capacity(64 * 1024, file);
    let header = builder.write_to(&mut writer).map_err(|e| e.to_string())?;
    writer
        .flush()
        .map_err(|e| format!("failed to flush {}: {e}", args.out.display()))?;
    drop(writer);

    let total_size = fs::metadata(&args.out)
        .map_err(|e| format!("stat {}: {e}", args.out.display()))?
        .len();

    println!(
        "Built {} ({} B): magic=0x{:08x} board_ver=0x{:08x} (board=0x{:02x}) crc32=0x{:08x}",
        args.out.display(),
        total_size,
        header.magic,
        header.board_ver,
        header.board_id(),
        header.crc32
    );
    for (idx, img) in header.images.iter().enumerate() {
        if img.size > 0 {
            let part = &header.partitions[idx];
            println!(
                "  [{idx:2}] {:<8} {:<10} start=0x{:08x} size=0x{:08x} ({} B / max {} B) ver={}",
                img.name,
                part.mtd_dev,
                img.start,
                img.size,
                img.size,
                part.partition_size,
                img.version
            );
        }
    }
    Ok(())
}

fn run_build_paks(args: BuildPaksArgs) -> Result<(), String> {
    let mut builder = PaksBuilder::new()
        .with_magic(args.magic)
        .map_err(|e| e.to_string())?;
    if let Some(vf) = args.version_flags {
        builder = builder.with_version_flags(vf);
    }

    for b in args.boards {
        let mut bb = PaksBoardBuilder::new(b.board_id);
        for img in b.images {
            let payload = fs::read(&img.path)
                .map_err(|e| format!("failed to read {}: {e}", img.path.display()))?;
            bb.add_image(PaksImageInput::new(
                img.name,
                img.version,
                img.dst_addr,
                img.partition_size,
                payload,
            ));
        }
        builder.add_board(bb);
    }

    let file = File::create(&args.out)
        .map_err(|e| format!("failed to create {}: {e}", args.out.display()))?;
    let mut writer = BufWriter::with_capacity(64 * 1024, file);
    let verified = builder.write_to(&mut writer).map_err(|e| e.to_string())?;
    writer
        .flush()
        .map_err(|e| format!("failed to flush {}: {e}", args.out.display()))?;
    drop(writer);

    println!(
        "Built v2 .paks {} ({} B): magic=0x{:08x} flags=0x{:08x} boards={} crc32=0x{:08x}",
        args.out.display(),
        verified.total_size,
        verified.header.magic,
        verified.header.version_flags,
        verified.header.bd_num,
        verified.computed_crc32
    );
    for bd in &verified.boards {
        println!(
            "  Board[{}] {} (data_size=0x{:08x}, imgs={}, crc32=0x{:08x})",
            bd.index, bd.header.board_id, bd.header.data_size, bd.header.img_num, bd.computed_crc32
        );
        for img in &bd.images {
            println!(
                "    [{:2}] {:<10} dst=0x{:08x} size=0x{:08x} part=0x{:08x} crc32=0x{:08x} ver={} fmt={}",
                img.index,
                img.header.name,
                img.header.dst_addr,
                img.header.size,
                img.header.partition_size,
                img.computed_crc32,
                img.header.version,
                img.format
            );
        }
    }
    Ok(())
}

fn run_verify(path: PathBuf) -> Result<(), String> {
    let mut file =
        File::open(&path).map_err(|e| format!("failed to open {}: {e}", path.display()))?;
    let mut first4 = [0u8; 4];
    file.read_exact(&mut first4)
        .map_err(|e| format!("failed to read magic from {}: {e}", path.display()))?;
    file.seek(SeekFrom::Start(0))
        .map_err(|e| format!("failed to rewind {}: {e}", path.display()))?;

    match detect_container_magic(first4) {
        ContainerKind::V1Pak => {
            let verified = verify_pak_reader(&mut file).map_err(|e| e.to_string())?;
            println!("OK: {} ({} B)", path.display(), verified.total_size);
            println!(
                "  magic=0x{:08x} board_ver=0x{:08x} (board=0x{:02x} ver=0x{:02x}) crc32=0x{:08x} (VALID)",
                verified.header.magic,
                verified.header.board_ver,
                verified.header.board_id(),
                verified.header.header_version(),
                verified.computed_crc32
            );
            println!(
                "  {:>3}  {:<10} {:<10} {:<10} {:>10} {:>10} {:>10}  Format",
                "Idx", "Name", "MTD", "Version", "Start", "Size", "PartSize"
            );
            for s in &verified.slots {
                let fmt_str = match s.format {
                    Some(f) => f.to_string(),
                    None => "(not included)".to_owned(),
                };
                let ver = if s.version.is_empty() {
                    "-"
                } else {
                    &s.version
                };
                println!(
                    "  {:>3}  {:<10} {:<10} {:<10} 0x{:08x} 0x{:08x} 0x{:08x}  {}",
                    s.index, s.name, s.mtd_dev, ver, s.start, s.size, s.partition_size, fmt_str
                );
            }
            Ok(())
        }
        ContainerKind::V2Paks => {
            let verified = verify_paks_reader(&mut file).map_err(|e| e.to_string())?;
            println!(
                "OK (v2 .paks): {} ({} B)",
                path.display(),
                verified.total_size
            );
            println!(
                "  magic=0x{:08x} flags=0x{:08x} boards={} ext_len={} crc32=0x{:08x} (VALID)",
                verified.header.magic,
                verified.header.version_flags,
                verified.header.bd_num,
                verified.header.ext_len,
                verified.computed_crc32
            );
            for bd in &verified.boards {
                let bver = if bd.header.board_version.is_empty() {
                    String::new()
                } else {
                    format!(" ver={}", bd.header.board_version)
                };
                println!(
                    "  Board[{}] {}{} @ 0x{:08x} data_size=0x{:08x} imgs={} ext_len={} crc32=0x{:08x} (VALID)",
                    bd.index,
                    bd.header.board_id,
                    bver,
                    bd.record_offset,
                    bd.header.data_size,
                    bd.header.img_num,
                    bd.header.ext_len,
                    bd.computed_crc32
                );
                println!(
                    "    {:>3}  {:<10} {:<12} {:>10} {:>10} {:>10} {:>10}  Format",
                    "Idx", "Name", "Version", "Offset", "DstAddr", "Size", "PartSize"
                );
                for img in &bd.images {
                    let ver = if img.header.version.is_empty() {
                        "-"
                    } else {
                        &img.header.version
                    };
                    println!(
                        "    {:>3}  {:<10} {:<12} 0x{:08x} 0x{:08x} 0x{:08x} 0x{:08x}  {}",
                        img.index,
                        img.header.name,
                        ver,
                        img.payload_offset,
                        img.header.dst_addr,
                        img.header.size,
                        img.header.partition_size,
                        img.format
                    );
                }
            }
            Ok(())
        }
        ContainerKind::Unknown(magic) => Err(format!(
            "unrecognized container magic 0x{magic:08x} (expected v1 .pak 0x{PAK_MAGIC_STANDARD:08x}/0x{PAK_MAGIC_OFFLINE:08x} or v2 .paks 0x{PAKS_MAGIC_STANDARD:08x}/0x{PAKS_MAGIC_REOL:08x})"
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU64, Ordering};

    static TMP_SEQ: AtomicU64 = AtomicU64::new(0);

    fn temp_path(name: &str) -> PathBuf {
        let n = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!("nvt-pak-cli-{}-{n}-{name}", std::process::id()))
    }

    #[test]
    fn parses_build_and_verify_cli() {
        let cmd = parse_cli([
            "build",
            "--app",
            "/tmp/app.ubi",
            "--version=v1.2.3.4",
            "--board-ver",
            "0x4002",
            "--out",
            "/tmp/out.pak",
        ])
        .unwrap();

        assert_eq!(
            cmd,
            Command::Build(BuildArgs {
                loader: None,
                fdt: None,
                uboot: None,
                kernel: None,
                rootfs: None,
                app: Some(PathBuf::from("/tmp/app.ubi")),
                version: "v1.2.3.4".to_owned(),
                board_ver: 0x4002,
                offline: false,
                allow_unsafe_app: false,
                out: PathBuf::from("/tmp/out.pak"),
            })
        );

        assert_eq!(
            parse_cli(["verify", "/tmp/out.pak"]).unwrap(),
            Command::Verify(PathBuf::from("/tmp/out.pak"))
        );
        assert!(parse_cli(["build", "--out", "/tmp/out.pak"]).is_err());
        assert!(parse_cli(["build", "--app", "/tmp/app.ubi"]).is_err());
    }

    #[test]
    fn parses_build_paks_cli_and_auto_detects_v1_and_v2_verify() {
        let cmd = parse_cli([
            "build-paks",
            "--board-id",
            "IPC_NT18NA58MP",
            "--image",
            "app:0x01480000:0x00b00000:v0.4.1:/tmp/app.ubi",
            "--magic",
            "reol",
            "--version-flags",
            "0x10",
            "--out",
            "/tmp/out.paks",
        ])
        .unwrap();

        assert_eq!(
            cmd,
            Command::BuildPaks(BuildPaksArgs {
                magic: PAKS_MAGIC_REOL,
                version_flags: Some(0x10),
                boards: vec![PaksBoardArg {
                    board_id: "IPC_NT18NA58MP".to_owned(),
                    images: vec![PaksImageArg {
                        name: "app".to_owned(),
                        dst_addr: 0x0148_0000,
                        partition_size: 0x00b0_0000,
                        version: "v0.4.1".to_owned(),
                        path: PathBuf::from("/tmp/app.ubi"),
                    }],
                }],
                out: PathBuf::from("/tmp/out.paks"),
            })
        );

        // Missing --board-id before --image is rejected
        assert!(
            parse_cli([
                "build-paks",
                "--image",
                "app:0x1000:0x2000:v1:/tmp/app.ubi",
                "--out",
                "/tmp/out.paks",
            ])
            .is_err()
        );

        // End-to-end auto-detect verify for both v1 .pak and v2 .paks on disk
        let ubi_path = temp_path("app.ubi");
        let pak_path = temp_path("v1.pak");
        let paks_path = temp_path("v2.paks");
        let mut fake_ubi = vec![0x42u8; 128 * 1024];
        fake_ubi[0..4].copy_from_slice(b"UBI#");
        fs::write(&ubi_path, &fake_ubi).unwrap();

        run_build(BuildArgs {
            loader: None,
            fdt: None,
            uboot: None,
            kernel: None,
            rootfs: None,
            app: Some(ubi_path.clone()),
            version: "v0.4.1".to_owned(),
            board_ver: BOARD_VER_IPC_56064M8MP,
            offline: false,
            allow_unsafe_app: false,
            out: pak_path.clone(),
        })
        .unwrap();
        run_verify(pak_path.clone()).unwrap();

        run_build_paks(BuildPaksArgs {
            magic: PAKS_MAGIC_STANDARD,
            version_flags: None,
            boards: vec![PaksBoardArg {
                board_id: "IPC_NT18NA58MP".to_owned(),
                images: vec![PaksImageArg {
                    name: "app".to_owned(),
                    dst_addr: 0x0148_0000,
                    partition_size: 0x00b0_0000,
                    version: "v0.4.1".to_owned(),
                    path: ubi_path.clone(),
                }],
            }],
            out: paks_path.clone(),
        })
        .unwrap();
        run_verify(paks_path.clone()).unwrap();

        let _ = fs::remove_file(&ubi_path);
        let _ = fs::remove_file(&pak_path);
        let _ = fs::remove_file(&paks_path);
    }
}
