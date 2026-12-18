//! Pure-Rust display, touch, backlight, Wi-Fi, splash, and binary UI runtime
//! for Creality K2 series touchscreens.

use std::path::PathBuf;

use crate::fb::Rotation;
use crate::runtime::{capture_fb_to_png, run_main, RunConfig};
use crate::sim::{render_test_card, run_probe, run_sim_scenarios, serve_mock_ipc, ProbeConfig};

pub mod backlight;
pub mod client;
pub mod fb;
pub mod font_atlas;
pub mod runtime;
pub mod settings;
pub mod sim;
pub mod splash;
pub mod theme;
pub mod thumbs;
pub mod touch;
pub mod ui;
pub mod wifi;

const VERSION: &str = env!("CARGO_PKG_VERSION");

pub fn version_banner() -> String {
    format!("k2screen {VERSION} (pure-Rust fb/evdev/PWM5/wpa/K2UI)")
}

pub fn usage() -> &'static str {
    "k2screen — pure-Rust K2 touchscreen runtime, hardware probe & simulator

USAGE:
  k2screen <subcommand> [options]
  k2screen --version | --help

SUBCOMMANDS:
  run         Start the full-screen 800x480 touchscreen UI runtime
                [--splash-pid <pid>] [--rotate <0|90|180|270>]
                [--fb <path>] [--touch <path>] [--backlight <dir>]
                [--ui-sock <path>] [--gcodes-dir <dir>]
                [--config <path>] [--helix-settings <path>]
                [--sim] [--max-frames <n>] [--screenshot <png>]
  fb-snap     Capture physical /dev/fb0 into logical rotated PNG (read-only)
                --out <png> [--fb <path>] [--rotate <0|90|180|270>]
  probe       Read-only hardware & /run/k2raker-ui.sock diagnostic probe
                [--fb <path>] [--touch <path>] [--backlight <dir>]
                [--wpa-sock <path>] [--wpa-client-dir <dir>]
                [--ui-sock <path>] [--json]
  draw-test   Render Stage 1 2D verification test card PNG
                --out <png> [--width <px>] [--height <px>]
  sim         Run deterministic simulator scenarios or mock K2UI server
                [--scenario all|heating|printing|estop|backlight|wifi|screens]
                [--out-dir <dir>] [--mock-server <sock>]
                [--json]"
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    let slice = if args.is_empty() { &[][..] } else { &args[1..] };
    let Some(cmd) = slice.first().map(String::as_str) else {
        println!("{}", usage());
        return 0;
    };

    match cmd {
        "-V" | "--version" => {
            println!("{}", version_banner());
            0
        }
        "-h" | "--help" => {
            println!("{}", usage());
            0
        }
        "run" => run_ui_cli(&slice[1..]),
        "fb-snap" => run_fb_snap_cli(&slice[1..]),
        "probe" => run_probe_cli(&slice[1..]),
        "draw-test" => run_draw_test_cli(&slice[1..]),
        "sim" => run_sim_cli(&slice[1..]),
        other => {
            eprintln!("k2screen: unknown subcommand '{other}'\n\n{}", usage());
            2
        }
    }
}

fn next_flag_val<'a>(args: &'a [String], i: &mut usize, flag: &str) -> Result<&'a str, String> {
    *i += 1;
    args.get(*i)
        .map(String::as_str)
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn run_ui_cli(args: &[String]) -> i32 {
    let mut cfg = RunConfig::default();
    let mut i = 0usize;
    while i < args.len() {
        let arg = args[i].as_str();
        if let Some(val) = arg.strip_prefix("--splash-pid=") {
            cfg.splash_pid = val.parse::<u32>().ok();
        } else if let Some(val) = arg.strip_prefix("--rotate=") {
            cfg.rotation = Rotation::from_degrees_or_270(val.parse::<u16>().unwrap_or(270));
        } else {
            match arg {
                "--splash-pid" => match next_flag_val(args, &mut i, "--splash-pid") {
                    Ok(v) => cfg.splash_pid = v.parse::<u32>().ok(),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--rotate" => match next_flag_val(args, &mut i, "--rotate") {
                    Ok(v) => {
                        cfg.rotation = Rotation::from_degrees_or_270(v.parse::<u16>().unwrap_or(270))
                    }
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--fb" => match next_flag_val(args, &mut i, "--fb") {
                    Ok(v) => cfg.fb_path = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--touch" => match next_flag_val(args, &mut i, "--touch") {
                    Ok(v) => cfg.touch_path = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--backlight" => match next_flag_val(args, &mut i, "--backlight") {
                    Ok(v) => cfg.backlight_dir = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--ui-sock" => match next_flag_val(args, &mut i, "--ui-sock") {
                    Ok(v) => cfg.ui_ipc_sock = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--gcodes-dir" => match next_flag_val(args, &mut i, "--gcodes-dir") {
                    Ok(v) => cfg.gcodes_dir = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--config" => match next_flag_val(args, &mut i, "--config") {
                    Ok(v) => cfg.settings_path = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--helix-settings" => match next_flag_val(args, &mut i, "--helix-settings") {
                    Ok(v) => cfg.helix_settings_path = PathBuf::from(v),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--max-frames" => match next_flag_val(args, &mut i, "--max-frames") {
                    Ok(v) => cfg.max_frames = v.parse::<u32>().ok(),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--screenshot" => match next_flag_val(args, &mut i, "--screenshot") {
                    Ok(v) => cfg.screenshot_path = Some(PathBuf::from(v)),
                    Err(e) => {
                        eprintln!("k2screen run: {e}");
                        return 2;
                    }
                },
                "--sim" => cfg.sim_mode = true,
                other => {
                    eprintln!("k2screen run: unknown option '{other}'");
                    return 2;
                }
            }
        }
        i += 1;
    }
    run_main(&cfg)
}

fn run_fb_snap_cli(args: &[String]) -> i32 {
    let mut out_path: Option<PathBuf> = None;
    let mut fb_path = PathBuf::from("/dev/fb0");
    let mut rotation = Rotation::Deg270;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => match next_flag_val(args, &mut i, "--out") {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("k2screen fb-snap: {e}");
                    return 2;
                }
            },
            "--fb" => match next_flag_val(args, &mut i, "--fb") {
                Ok(v) => fb_path = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen fb-snap: {e}");
                    return 2;
                }
            },
            "--rotate" => match next_flag_val(args, &mut i, "--rotate") {
                Ok(v) => rotation = Rotation::from_degrees_or_270(v.parse::<u16>().unwrap_or(270)),
                Err(e) => {
                    eprintln!("k2screen fb-snap: {e}");
                    return 2;
                }
            },
            other => {
                eprintln!("k2screen fb-snap: unknown option '{other}'");
                return 2;
            }
        }
        i += 1;
    }
    let Some(out) = out_path else {
        eprintln!("k2screen fb-snap: missing required --out <png>");
        return 2;
    };
    match capture_fb_to_png(&fb_path, rotation, &out) {
        Ok((w, h)) => {
            println!("k2screen fb-snap: wrote {w}x{h} ({rotation:?}) to {}", out.display());
            0
        }
        Err(e) => {
            eprintln!("k2screen fb-snap: failed capturing {}: {e}", fb_path.display());
            1
        }
    }
}

fn run_probe_cli(args: &[String]) -> i32 {
    let mut cfg = ProbeConfig::default();
    let mut as_json = false;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--fb" => match next_flag_val(args, &mut i, "--fb") {
                Ok(v) => cfg.fb_path = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--touch" => match next_flag_val(args, &mut i, "--touch") {
                Ok(v) => cfg.touch_path = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--backlight" => match next_flag_val(args, &mut i, "--backlight") {
                Ok(v) => cfg.backlight_dir = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--wpa-sock" => match next_flag_val(args, &mut i, "--wpa-sock") {
                Ok(v) => cfg.wpa_ctrl_sock = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--wpa-client-dir" => match next_flag_val(args, &mut i, "--wpa-client-dir") {
                Ok(v) => cfg.wpa_client_dir = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--ui-sock" => match next_flag_val(args, &mut i, "--ui-sock") {
                Ok(v) => cfg.ui_ipc_sock = PathBuf::from(v),
                Err(e) => {
                    eprintln!("k2screen probe: {e}");
                    return 2;
                }
            },
            "--json" => as_json = true,
            other => {
                eprintln!("k2screen probe: unknown option '{other}'");
                return 2;
            }
        }
        i += 1;
    }

    let rep = run_probe(&cfg);
    if as_json {
        println!("{}", serde_json::to_string_pretty(&rep).unwrap_or_default());
    } else {
        println!("fb:        ok={} val={:?} err={:?}", rep.fb.ok, rep.fb.value, rep.fb.error);
        println!(
            "touch:     ok={} val={:?} err={:?}",
            rep.touch.ok, rep.touch.value, rep.touch.error
        );
        println!(
            "backlight: ok={} val={:?} err={:?}",
            rep.backlight.ok, rep.backlight.value, rep.backlight.error
        );
        println!(
            "wifi:      ok={} val={:?} err={:?}",
            rep.wifi.ok, rep.wifi.value, rep.wifi.error
        );
        println!(
            "ui_ipc:    ok={} val={:?} err={:?}",
            rep.ui_ipc.ok, rep.ui_ipc.value, rep.ui_ipc.error
        );
    }
    0
}

fn run_draw_test_cli(args: &[String]) -> i32 {
    let mut out_path: Option<PathBuf> = None;
    let mut width = 800u32;
    let mut height = 480u32;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => match next_flag_val(args, &mut i, "--out") {
                Ok(v) => out_path = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("k2screen draw-test: {e}");
                    return 2;
                }
            },
            "--width" => match next_flag_val(args, &mut i, "--width") {
                Ok(v) => width = v.parse::<u32>().unwrap_or(800).clamp(160, 2048),
                Err(e) => {
                    eprintln!("k2screen draw-test: {e}");
                    return 2;
                }
            },
            "--height" => match next_flag_val(args, &mut i, "--height") {
                Ok(v) => height = v.parse::<u32>().unwrap_or(480).clamp(160, 2048),
                Err(e) => {
                    eprintln!("k2screen draw-test: {e}");
                    return 2;
                }
            },
            other => {
                eprintln!("k2screen draw-test: unknown option '{other}'");
                return 2;
            }
        }
        i += 1;
    }
    let Some(out) = out_path else {
        eprintln!("k2screen draw-test: missing required --out <png>");
        return 2;
    };
    let card = render_test_card(width, height);
    if let Err(e) = card.save_png(&out) {
        eprintln!("k2screen draw-test: failed writing {}: {e}", out.display());
        return 1;
    }
    println!(
        "k2screen draw-test: wrote {}x{} ({:?}) to {}",
        width,
        height,
        Rotation::Deg270,
        out.display()
    );
    0
}

fn run_sim_cli(args: &[String]) -> i32 {
    let mut scenario = "all".to_string();
    let mut out_dir: Option<PathBuf> = None;
    let mut mock_server: Option<PathBuf> = None;
    let mut as_json = false;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--scenario" => match next_flag_val(args, &mut i, "--scenario") {
                Ok(v) => scenario = v.to_string(),
                Err(e) => {
                    eprintln!("k2screen sim: {e}");
                    return 2;
                }
            },
            "--out-dir" => match next_flag_val(args, &mut i, "--out-dir") {
                Ok(v) => out_dir = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("k2screen sim: {e}");
                    return 2;
                }
            },
            "--mock-server" => match next_flag_val(args, &mut i, "--mock-server") {
                Ok(v) => mock_server = Some(PathBuf::from(v)),
                Err(e) => {
                    eprintln!("k2screen sim: {e}");
                    return 2;
                }
            },
            "--json" => as_json = true,
            other => {
                eprintln!("k2screen sim: unknown option '{other}'");
                return 2;
            }
        }
        i += 1;
    }

    if let Some(sock) = mock_server {
        return match serve_mock_ipc(&sock) {
            Ok(()) => 0,
            Err(e) => {
                eprintln!("k2screen sim mock-server failed: {e}");
                1
            }
        };
    }

    match run_sim_scenarios(&scenario, out_dir.as_deref()) {
        Ok(res) => {
            let all_ok = res.iter().all(|r| r.passed);
            if as_json {
                println!("{}", serde_json::to_string_pretty(&res).unwrap_or_default());
            } else {
                for r in &res {
                    println!(
                        "[{}] {} hash={} ({})",
                        if r.passed { "PASS" } else { "FAIL" },
                        r.name,
                        r.frame_hash,
                        r.details
                    );
                }
            }
            if all_ok {
                0
            } else {
                1
            }
        }
        Err(e) => {
            eprintln!("k2screen sim: {e}");
            2
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(items: &[&str]) -> Vec<String> {
        items.iter().map(|v| (*v).to_string()).collect()
    }

    #[test]
    fn cli_entry_handles_version_help_draw_sim_and_probe() {
        assert_eq!(cli_main_args(s(&["k2screen"])), 0);
        assert_eq!(cli_main_args(s(&["k2screen", "--version"])), 0);
        assert_eq!(cli_main_args(s(&["k2screen", "--help"])), 0);
        assert_eq!(cli_main_args(s(&["k2screen", "nope"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "draw-test"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "fb-snap"])), 2);
        assert_eq!(
            cli_main_args(s(&["k2screen", "fb-snap", "--fb", "/nonexistent/fb0", "--out", "/tmp/x.png"])),
            1
        );

        let dir = std::env::temp_dir().join(format!("k2screen-cli-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let card = dir.join("card.png");
        let run_shot = dir.join("run_shot.png");
        assert_eq!(
            cli_main_args(s(&[
                "k2screen",
                "draw-test",
                "--out",
                card.to_str().unwrap(),
                "--width",
                "800",
                "--height",
                "480",
            ])),
            0
        );
        assert!(card.is_file());

        assert_eq!(
            cli_main_args(s(&[
                "k2screen",
                "run",
                "--sim",
                "--rotate=270",
                "--splash-pid=0",
                "--fb",
                "/dev/fb0",
                "--touch",
                "/dev/input/event0",
                "--backlight",
                "/sys/class/backlight/backlight",
                "--ui-sock",
                "/run/k2raker-ui.sock",
                "--gcodes-dir",
                dir.to_str().unwrap(),
                "--config",
                dir.join("cfg.json").to_str().unwrap(),
                "--helix-settings",
                dir.join("hx.json").to_str().unwrap(),
                "--splash-pid",
                "0",
                "--rotate",
                "270",
                "--max-frames",
                "2",
                "--screenshot",
                run_shot.to_str().unwrap(),
            ])),
            0
        );
        assert!(run_shot.is_file());
        // Non-sim missing /dev/fb0 exits 1 cleanly, unknown/missing flag exits 2
        assert_eq!(
            cli_main_args(s(&["k2screen", "run", "--fb", "/nonexistent/fb0"])),
            1
        );
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--bad-flag"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--fb"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--touch"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--backlight"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--ui-sock"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--gcodes-dir"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--config"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--helix-settings"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--splash-pid"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--rotate"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--max-frames"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "run", "--screenshot"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "fb-snap", "--out"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "fb-snap", "--fb"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "fb-snap", "--rotate"])), 2);
        assert_eq!(cli_main_args(s(&["k2screen", "fb-snap", "--bad"])), 2);

        assert_eq!(
            cli_main_args(s(&[
                "k2screen",
                "sim",
                "--scenario",
                "heating",
                "--out-dir",
                dir.to_str().unwrap(),
                "--json",
            ])),
            0
        );
        assert!(dir.join("heating.png").is_file());
        assert_eq!(
            cli_main_args(s(&["k2screen", "sim", "--scenario", "unknown_x"])),
            2
        );
        assert_eq!(
            cli_main_args(s(&[
                "k2screen",
                "probe",
                "--fb",
                "/nonexistent/fb",
                "--touch",
                "/nonexistent/ev",
                "--backlight",
                "/nonexistent/bl",
                "--wpa-sock",
                "/nonexistent/wpa",
                "--ui-sock",
                "/nonexistent/ui",
                "--json",
            ])),
            0
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
