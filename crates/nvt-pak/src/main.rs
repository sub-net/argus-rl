//! CLI for building and verifying v1 `.pak` firmware images (`IPC_56064M8MP`).

use std::ffi::OsString;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::process::ExitCode;

use nvt_pak::{
    BOARD_VER_IPC_56064M8MP, DEFAULT_IMAGE_VERSION, PAK_MAGIC_OFFLINE, PAK_MAGIC_STANDARD,
    PakBuilder, PartitionSlot, verify_pak_reader,
};

const USAGE: &str = "\
Usage:
  nvt-pak build [OPTIONS] --out <OUT.pak>
  nvt-pak verify <FILE.pak>

Build options (at least one payload required):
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
enum Command {
    Build(BuildArgs),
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
        return Err("missing subcommand (`build` or `verify`)".to_owned());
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
                .ok_or_else(|| "missing <FILE.pak> path for `verify`".to_owned())?;
            if let Some(extra) = it.next() {
                return Err(format!("unexpected argument: {extra:?}"));
            }
            Ok(Command::Verify(PathBuf::from(path)))
        }
        "build" => parse_build_args(it),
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

fn run_verify(path: PathBuf) -> Result<(), String> {
    let mut file =
        File::open(&path).map_err(|e| format!("failed to open {}: {e}", path.display()))?;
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
