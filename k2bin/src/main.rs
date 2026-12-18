mod unified;

use std::ffi::OsStr;
use std::path::Path;

const VERSION: &str = env!("CARGO_PKG_VERSION");

const SUPPORTED_APPLETS: &[&str] = &[
    "helix-splash",
    "k2busd",
    "k2cam",
    "k2gcode",
    "k2host",
    "k2init",
    "k2klippy",
    "k2pa",
    "k2raker",
    "k2screen",
    "k2splash",
    "k2vision",
    "klippy",
    "moonraker",
    "preprocess-cancellation",
    "preprocess_cancellation",
    "s6-svc",
    "s6-svscan",
    "s6-svstat",
    "systemctl",
];

fn applet_basename(arg0: &str) -> &str {
    Path::new(arg0)
        .file_name()
        .and_then(OsStr::to_str)
        .filter(|s| !s.is_empty())
        .unwrap_or(arg0)
}

fn print_help() {
    println!(
        "\
k2bin {VERSION} — single static multi-call binary for K2-OpenKlipper

USAGE:
  k2bin <applet> [args...]
  <applet-symlink> [args...]
  k2bin --list | --help | --version

APPLETS:
  k2busd                    RS485 closed-loop motor & CFS bus daemon and CLI
  k2cam                     V4L2 H.264 to WebRTC (WHEP) camera streamer
  k2gcode                   Streaming G-code object preprocessor, metadata & thumbnail extractor
  k2host                    Unified single-process zero-IPC daemon (k2klippy + k2raker + k2busd)
  k2init (s6-*/systemctl)   PID 1 supervisor and service control CLI
  k2klippy (klippy)         Pure-Rust Klipper host daemon
  k2pa                      Pressure advance & input shaper calibration math CLI
  k2raker (moonraker)       Moonraker API 1.4.0 server, Mainsail UI host & /webcam/ proxy
  k2screen                  Pure-Rust touchscreen runtime, hardware probe & simulator
  k2splash (helix-splash)   Pure-Rust early-boot /dev/fb0 splash screen
  k2vision                  Nozzle-camera capture & optical PA/Flow/Focus/Offset calibration
  preprocess-cancellation   Drop-in G-code exclude_object preprocessor alias"
    );
}

fn print_list() {
    for applet in SUPPORTED_APPLETS {
        println!("{applet}");
    }
}

#[cfg(target_os = "linux")]
fn set_process_comm(comm: &str) {
    let mut buf = [0u8; 16];
    let n = comm.len().min(15);
    buf[..n].copy_from_slice(&comm.as_bytes()[..n]);
    unsafe {
        let _ = libc::prctl(
            libc::PR_SET_NAME,
            buf.as_ptr() as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
            0 as libc::c_ulong,
        );
    }
}

#[cfg(not(target_os = "linux"))]
fn set_process_comm(_comm: &str) {}

fn dispatch_args(mut args: Vec<String>, update_comm: bool) -> i32 {
    if args.is_empty() {
        args.push("k2bin".to_string());
    }

    let first_base = applet_basename(&args[0]);
    if first_base == "k2bin" {
        match args.get(1).map(String::as_str) {
            None => {
                eprintln!("k2bin: missing <applet> argument (run `k2bin --help` or `k2bin --list`)");
                return 2;
            }
            Some("-V") | Some("--version") => {
                println!("k2bin {VERSION}");
                return 0;
            }
            Some("-h") | Some("--help") => {
                print_help();
                return 0;
            }
            Some("--list") => {
                print_list();
                return 0;
            }
            Some(opt) if opt.starts_with('-') => {
                eprintln!("k2bin: unknown option '{opt}' (run `k2bin --help` for usage)");
                return 2;
            }
            Some(_) => {
                args.remove(0);
            }
        }
    }

    let applet = applet_basename(&args[0]).to_string();
    if update_comm {
        set_process_comm(&applet);
    }

    match applet.as_str() {
        "k2busd" => k2busd::cli_main_args(args),
        "k2cam" => k2cam::cli_main_args(args),
        "k2gcode" | "preprocess-cancellation" | "preprocess_cancellation" => {
            k2gcode::cli_main_args(args)
        }
        "k2host" => unified::cli_main_args(args),
        "k2init" | "s6-svscan" | "s6-svc" | "s6-svstat" | "systemctl" => {
            k2init::cli_main_args(args)
        }
        "k2klippy" | "klippy" => k2klippy::cli_main_args(args),
        "k2pa" => k2pa::cli_main_args(args),
        "k2raker" | "moonraker" => k2raker::cli_main_args(args),
        "k2screen" => k2screen::cli_main_args(args),
        "k2splash" | "helix-splash" => k2screen::splash::cli_main_args(args),
        "k2vision" => k2vision::cli_main_args(args),
        other => {
            eprintln!("k2bin: unknown applet '{other}' (run `k2bin --list` for supported applets)");
            127
        }
    }
}

fn main() {
    let code = dispatch_args(std::env::args().collect(), true);
    std::process::exit(code);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(items: &[&str]) -> Vec<String> {
        items.iter().map(|v| (*v).to_string()).collect()
    }

    #[test]
    fn basename_extracts_applet_from_paths() {
        assert_eq!(applet_basename("/usr/bin/k2raker"), "k2raker");
        assert_eq!(
            applet_basename("/opt/k2-openklipper/k2gcode/k2gcode"),
            "k2gcode"
        );
        assert_eq!(
            applet_basename("./preprocess-cancellation"),
            "preprocess-cancellation"
        );
        assert_eq!(applet_basename("k2bin"), "k2bin");
    }

    #[test]
    fn k2bin_top_level_flags_and_unknown_applet() {
        assert_eq!(dispatch_args(s(&["k2bin", "--list"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "--help"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "-h"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "-V"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin"]), false), 2);
        assert_eq!(dispatch_args(s(&["k2bin", "--bogus"]), false), 2);
        assert_eq!(dispatch_args(s(&["k2bin", "nonexistent-applet"]), false), 127);
    }

    #[test]
    fn multicall_dispatches_all_applets_and_aliases() {
        // Explicit `k2bin <applet> ...` invocation
        assert_eq!(dispatch_args(s(&["k2bin", "k2busd", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2cam", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2gcode", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2host", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2pa", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2raker", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2screen", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2splash", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["k2bin", "k2vision", "--version"]), false), 0);

        // Symlinked `argv[0]` invocation (including aliases)
        assert_eq!(dispatch_args(s(&["/usr/bin/k2busd", "--help"]), false), 0);
        assert_eq!(dispatch_args(s(&["/usr/bin/k2host", "--help"]), false), 0);
        assert_eq!(dispatch_args(s(&["/usr/bin/k2cam", "--version"]), false), 0);
        assert_eq!(dispatch_args(s(&["/usr/bin/k2cam", "--help"]), false), 2);
        assert_eq!(
            dispatch_args(s(&["/usr/bin/preprocess-cancellation", "--version"]), false),
            0
        );
        assert_eq!(
            dispatch_args(s(&["/usr/bin/preprocess_cancellation", "--version"]), false),
            0
        );
        // Zero-arg `preprocess-cancellation` drop-in compatibility exits 0
        assert_eq!(
            dispatch_args(s(&["/usr/bin/preprocess-cancellation"]), false),
            0
        );
        assert_eq!(
            dispatch_args(s(&["k2bin", "preprocess-cancellation"]), false),
            0
        );
        assert_eq!(dispatch_args(s(&["/usr/bin/k2pa", "--help"]), false), 0);
        assert_eq!(
            dispatch_args(s(&["/usr/bin/moonraker", "--version"]), false),
            0
        );
        assert_eq!(
            dispatch_args(s(&["/opt/helixscreen/bin/helix-splash", "--version"]), false),
            0
        );
        assert_eq!(dispatch_args(s(&["/usr/bin/k2screen", "--help"]), false), 0);
        assert_eq!(dispatch_args(s(&["/usr/bin/k2vision", "--help"]), false), 0);
    }

    #[test]
    fn k2bin_dispatches_k2gcode_metadata_end_to_end() {
        let dir = std::env::temp_dir().join(format!("k2bin_gcode_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let gpath = dir.join("sample.gcode");
        std::fs::write(
            &gpath,
            "; generated by OrcaSlicer 2.3.0 on 2026-03-10 at 10:00:00\n\
             G90\nM83\n\
             ; printing object Cube.stl\n\
             G0 X10 Y10\nG1 X30 Y10 E0.5\nG1 X30 Y30 E0.5\n\
             ; stop printing object Cube.stl\n",
        )
        .unwrap();

        let rc = dispatch_args(
            vec![
                "k2bin".to_string(),
                "k2gcode".to_string(),
                "metadata".to_string(),
                "--check-objects".to_string(),
                gpath.to_string_lossy().into_owned(),
            ],
            false,
        );
        assert_eq!(rc, 0);
        let rewritten = std::fs::read_to_string(&gpath).unwrap();
        assert!(rewritten.contains("EXCLUDE_OBJECT_DEFINE NAME=Cube_stl"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn prctl_sets_and_truncates_thread_comm_name() {
        let handle = std::thread::spawn(|| {
            set_process_comm("k2raker");
            let mut got = [0u8; 16];
            let rc = unsafe {
                libc::prctl(
                    libc::PR_GET_NAME,
                    got.as_mut_ptr() as libc::c_ulong,
                    0 as libc::c_ulong,
                    0 as libc::c_ulong,
                    0 as libc::c_ulong,
                )
            };
            assert_eq!(rc, 0);
            let nul = got.iter().position(|&b| b == 0).unwrap_or(16);
            assert_eq!(&got[..nul], b"k2raker");

            // >15-byte applet name truncates cleanly to 15 bytes + NUL
            set_process_comm("preprocess-cancellation");
            let mut got2 = [0u8; 16];
            let rc2 = unsafe {
                libc::prctl(
                    libc::PR_GET_NAME,
                    got2.as_mut_ptr() as libc::c_ulong,
                    0 as libc::c_ulong,
                    0 as libc::c_ulong,
                    0 as libc::c_ulong,
                )
            };
            assert_eq!(rc2, 0);
            let nul2 = got2.iter().position(|&b| b == 0).unwrap_or(16);
            assert_eq!(nul2, 15);
            assert_eq!(&got2[..nul2], b"preprocess-canc");
        });
        handle.join().unwrap();
    }
}
