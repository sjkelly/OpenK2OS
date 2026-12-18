//! Pure-Rust early-boot framebuffer splash applet (`k2splash` / `helix-splash`).
//!
//! Replaces the 1.4 MiB C++/LVGL `helix-splash` binary and eliminates early-boot
//! `libstdc++.so.6` paging while preserving the exact `SIGUSR1` handoff,
//! `/tmp/helix-splash-status` heartbeat, OOM safety floor, and 30s/180s lifetime
//! semantics expected by `os/init`, `os/s6/services/helixscreen/run`, and `helix-screen`.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::fb::{decode_lvgl_v9_bin, Canvas, FbDevice};

const VERSION: &str = env!("CARGO_PKG_VERSION");

const DEFAULT_WIDTH: u32 = 800;
const DEFAULT_HEIGHT: u32 = 480;
const DEFAULT_ROTATION: u16 = 270;
const DEFAULT_MIN_FREE_KB: u64 = 8192;
const MAX_LIFETIME_SECS: u64 = 30;
const MAX_HEARTBEAT_LIFETIME_SECS: u64 = 180;

const BG_FALLBACK_DARK: u32 = 0xff12_1212;
const BG_3D_DARK: u32 = 0xff2d_2d2d;
const BG_3D_LIGHT: u32 = 0xffdb_dbdf;
const TEXT_FG_DARK: u32 = 0xffe4_e4e7;
const TEXT_FG_LIGHT: u32 = 0xff1f_2937;

static QUIT: AtomicBool = AtomicBool::new(false);
static HANDOFF_READY: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_signal(sig: libc::c_int) {
    if sig == libc::SIGUSR1 {
        HANDOFF_READY.store(true, Ordering::SeqCst);
    }
    QUIT.store(true, Ordering::SeqCst);
}

#[cfg(target_os = "linux")]
fn install_signal_handlers() {
    unsafe {
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = handle_signal as *const () as usize;
        libc::sigemptyset(&mut sa.sa_mask);
        sa.sa_flags = 0;
        libc::sigaction(libc::SIGUSR1, &sa, std::ptr::null_mut());
        libc::sigaction(libc::SIGTERM, &sa, std::ptr::null_mut());
        libc::sigaction(libc::SIGINT, &sa, std::ptr::null_mut());
    }
}

#[cfg(not(target_os = "linux"))]
fn install_signal_handlers() {}

fn env_or(name: &str, default: &str) -> String {
    std::env::var(name)
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| default.to_string())
}

fn read_dark_mode() -> bool {
    for p in [
        "/run/helixscreen/config/settings.json",
        "/mnt/UDISK/printer_data_mainline/config/helixscreen/settings.json",
    ] {
        if let Ok(raw) = fs::read_to_string(p) {
            if raw.contains("\"dark_mode\": false") || raw.contains("\"dark_mode\":false") {
                return false;
            }
            if raw.contains("\"dark_mode\": true") || raw.contains("\"dark_mode\":true") {
                return true;
            }
        }
    }
    true
}

fn build_splash_canvas(width: u32, height: u32, data_dir: &Path, dark_mode: bool) -> (Canvas, u32) {
    let prerendered = data_dir.join("assets/images/prerendered");
    let splash_3d = if dark_mode {
        prerendered.join("splash-3d-dark-medium.bin")
    } else {
        prerendered.join("splash-3d-light-medium.bin")
    };
    if let Ok(bytes) = fs::read(&splash_3d) {
        if let Ok(img) = decode_lvgl_v9_bin(&bytes) {
            if img.width == width && img.height == height {
                let clear = if dark_mode { BG_3D_DARK } else { BG_3D_LIGHT };
                return (img, clear);
            }
            let clear = if dark_mode { BG_3D_DARK } else { BG_3D_LIGHT };
            let mut canvas = Canvas::new_filled(width, height, clear);
            canvas.blend_centered(&img, (width / 2) as i32, (height / 2) as i32);
            return (canvas, clear);
        }
    }

    let logo_bin = prerendered.join("splash-logo-medium.bin");
    let mut canvas = Canvas::new_filled(width, height, BG_FALLBACK_DARK);
    if let Ok(bytes) = fs::read(&logo_bin) {
        if let Ok(logo) = decode_lvgl_v9_bin(&bytes) {
            canvas.blend_centered(&logo, (width / 2) as i32, (height / 2) as i32);
            return (canvas, BG_FALLBACK_DARK);
        }
    }

    canvas.draw_text_centered(
        height / 2,
        2,
        TEXT_FG_DARK,
        None,
        "K2-OpenKlipper OS",
    );
    (canvas, BG_FALLBACK_DARK)
}

fn sanitize_status_line(raw: &str) -> String {
    let first = raw.lines().next().unwrap_or("").trim();
    first
        .chars()
        .filter(|c| c.is_ascii() && !c.is_ascii_control())
        .take(56)
        .collect()
}

fn file_sig(path: &Path) -> Option<(i128, u64)> {
    let meta = fs::metadata(path).ok()?;
    let mtime = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos() as i128)
        .unwrap_or(0);
    Some((mtime, meta.len()))
}

fn parse_meminfo_available_kb(raw: &str) -> Option<u64> {
    for line in raw.lines() {
        if let Some(rest) = line.strip_prefix("MemAvailable:") {
            let num = rest.split_whitespace().next()?.parse::<u64>().ok()?;
            return Some(num);
        }
    }
    None
}

fn read_mem_available_kb() -> Option<u64> {
    let raw = fs::read_to_string("/proc/meminfo").ok()?;
    parse_meminfo_available_kb(&raw)
}

fn should_continue_splash(
    elapsed_s: u64,
    last_heartbeat_s: Option<u64>,
    now_s: u64,
) -> bool {
    if elapsed_s >= MAX_HEARTBEAT_LIFETIME_SECS {
        return false;
    }
    match last_heartbeat_s {
        Some(hb) => now_s.saturating_sub(hb) < MAX_LIFETIME_SECS,
        None => elapsed_s < MAX_LIFETIME_SECS,
    }
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    let mut width = DEFAULT_WIDTH;
    let mut height = DEFAULT_HEIGHT;
    let mut rotation = std::env::var("HELIX_DISPLAY_ROTATION")
        .ok()
        .and_then(|s| s.parse::<u16>().ok())
        .unwrap_or(DEFAULT_ROTATION);

    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "-V" | "--version" => {
                println!("k2splash {VERSION} (helix-splash compatible)");
                return 0;
            }
            "-w" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<u32>() {
                    width = v.clamp(64, 4096);
                }
                i += 2;
            }
            "-h" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<u32>() {
                    height = v.clamp(64, 4096);
                }
                i += 2;
            }
            "-h" | "--help" => {
                println!(
                    "k2splash {VERSION} — pure-Rust early-boot framebuffer splash\n\
                     USAGE: k2splash [-w <width>] [-h <height>] [-r <0|90|180|270>]"
                );
                return 0;
            }
            "-r" if i + 1 < args.len() => {
                if let Ok(v) = args[i + 1].parse::<u16>() {
                    rotation = v;
                }
                i += 2;
            }
            _ => {
                i += 1;
            }
        }
    }

    QUIT.store(false, Ordering::SeqCst);
    HANDOFF_READY.store(false, Ordering::SeqCst);
    install_signal_handlers();

    let fb_path = env_or("HELIX_FB_DEVICE", "/dev/fb0");
    let mut fb = match FbDevice::open(&fb_path) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("k2splash: cannot open {fb_path}: {e}");
            return 0;
        }
    };

    let data_dir = PathBuf::from(env_or("HELIX_DATA_DIR", "/opt/helixscreen"));
    let status_path = PathBuf::from(env_or("HELIX_SPLASH_STATUS_FILE", "/tmp/helix-splash-status"));
    let min_free_kb = std::env::var("HELIX_SPLASH_MIN_FREE_KB")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(DEFAULT_MIN_FREE_KB);

    let dark_mode = read_dark_mode();
    let (base_canvas, clear_color) = build_splash_canvas(width, height, &data_dir, dark_mode);
    let mut active_canvas = base_canvas.clone();

    fb.blit_canvas(&active_canvas, rotation, None);

    let strip_y = height.saturating_sub(62);
    let strip_h = 52.min(height.saturating_sub(strip_y));
    let fg = if dark_mode { TEXT_FG_DARK } else { TEXT_FG_LIGHT };
    let bg_pill = if dark_mode { BG_3D_DARK } else { BG_3D_LIGHT };

    let start = Instant::now();
    let mut prev_sig: Option<(i128, u64)> = None;
    let mut last_hb_s: Option<u64> = None;
    let mut current_label = String::new();
    let mut shown_status = String::new();
    let mut last_mem_check_s = 0u64;

    while !QUIT.load(Ordering::SeqCst) {
        let elapsed_s = start.elapsed().as_secs();

        if let Some(sig) = file_sig(&status_path) {
            if prev_sig != Some(sig) {
                prev_sig = Some(sig);
                last_hb_s = Some(elapsed_s);
                if let Ok(content) = fs::read_to_string(&status_path) {
                    current_label = sanitize_status_line(&content);
                }
            }
        }

        let display_text = if current_label.is_empty() {
            String::new()
        } else {
            format!("{current_label} {elapsed_s}s")
        };

        if display_text != shown_status && strip_h > 0 {
            shown_status = display_text.clone();
            // Restore clean background slice from base_canvas, then draw updated text
            let w_us = width as usize;
            let y0 = strip_y as usize;
            let y1 = (strip_y + strip_h) as usize;
            active_canvas.pixels[y0 * w_us..y1 * w_us]
                .copy_from_slice(&base_canvas.pixels[y0 * w_us..y1 * w_us]);
            if !display_text.is_empty() {
                active_canvas.draw_text_centered(
                    strip_y + strip_h / 2,
                    2,
                    fg,
                    Some(bg_pill),
                    &display_text,
                );
            }
            fb.blit_canvas(&active_canvas, rotation, Some((0, strip_y, width, strip_h)));
        }

        if min_free_kb > 0 && elapsed_s > last_mem_check_s {
            last_mem_check_s = elapsed_s;
            if let Some(avail) = read_mem_available_kb() {
                if avail < min_free_kb {
                    eprintln!(
                        "k2splash: low memory ({avail} KiB < {min_free_kb} KiB), exiting"
                    );
                    break;
                }
            }
        }

        if !should_continue_splash(elapsed_s, last_hb_s, elapsed_s) {
            eprintln!("k2splash: lifetime ended after {elapsed_s}s without SIGUSR1");
            break;
        }

        std::thread::sleep(Duration::from_millis(100));
    }

    if !HANDOFF_READY.load(Ordering::SeqCst) {
        fb.clear(clear_color);
    }

    let _ = SystemTime::now();
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sanitize_and_meminfo_parsers_work() {
        assert_eq!(sanitize_status_line("Starting Klipper...\nline2"), "Starting Klipper...");
        assert_eq!(
            parse_meminfo_available_kb("MemTotal:       494856 kB\nMemAvailable:   399124 kB\n"),
            Some(399124)
        );
    }

    #[test]
    fn lifetime_policy_respects_heartbeats_and_cap() {
        assert!(should_continue_splash(10, None, 10));
        assert!(!should_continue_splash(30, None, 30));
        assert!(should_continue_splash(45, Some(25), 45));
        assert!(!should_continue_splash(60, Some(25), 60));
        assert!(!should_continue_splash(180, Some(179), 180));
    }
}
