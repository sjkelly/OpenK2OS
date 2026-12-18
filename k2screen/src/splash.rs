//! Pure-Rust early-boot framebuffer splash applet (`k2splash` / `helix-splash`).
//!
//! Preserves exact `SIGUSR1` handoff, `/tmp/helix-splash-status` heartbeat,
//! OOM safety floor, and 30s/180s lifetime semantics expected by `os/init` and
//! `os/s6/services/helixscreen/run` (and future `k2screen`).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::fb::{decode_lvgl_v9_bin, Canvas, DisplaySink, FbDevice, Rect, TextAlign};
use crate::theme::{draw_card, Theme};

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

fn env_or_pair(primary: &str, legacy: &str, default: &str) -> String {
    std::env::var(primary)
        .ok()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| env_or(legacy, default))
}

fn read_dark_mode() -> bool {
    for p in [
        "/mnt/UDISK/printer_data_mainline/config/k2screen/settings.json",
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

pub fn build_splash_canvas(width: u32, height: u32, data_dir: &Path, dark_mode: bool) -> (Canvas, u32) {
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
    if let Ok(bytes) = fs::read(&logo_bin) {
        if let Ok(logo) = decode_lvgl_v9_bin(&bytes) {
            let mut canvas = Canvas::new_filled(width, height, BG_FALLBACK_DARK);
            canvas.blend_centered(&logo, (width / 2) as i32, (height / 2) as i32);
            return (canvas, BG_FALLBACK_DARK);
        }
    }

    // Pure-Rust branded splash matching `k2screen` Theme background for zero-flash handoff
    let t = Theme::for_dark(dark_mode);
    let mut canvas = Canvas::new_filled(width, height, t.bg);
    if width >= 320 && height >= 200 {
        let card_w = 440i32.min(width as i32 - 40);
        let card_h = 210i32.min(height as i32 - 80);
        let cx = (width as i32 - card_w) / 2;
        let cy = (height as i32 - card_h) / 2;
        let card = Rect::new(cx, cy, card_w, card_h);
        draw_card(&mut canvas, card, 16, t.card_bg, t.border);

        let emblem = Rect::new(cx + (card_w - 96) / 2, cy + 24, 96, 58);
        canvas.fill_rounded_rect(emblem, 12, t.accent);
        canvas.draw_text_clipped(emblem, 3, t.accent_text, TextAlign::Center, "K2");

        canvas.draw_text_clipped(
            Rect::new(cx + 16, cy + 96, card_w - 32, 36),
            2,
            t.text,
            TextAlign::Center,
            "K2-OpenKlipper OS",
        );
        canvas.draw_text_clipped(
            Rect::new(cx + 16, cy + 140, card_w - 32, 24),
            1,
            t.text_muted,
            TextAlign::Center,
            "Pure-Rust Embedded Klipper",
        );
        canvas.fill_rect(
            (cx + 24).max(0) as u32,
            (cy + card_h - 14).max(0) as u32,
            (card_w - 48).max(0) as u32,
            4,
            t.accent,
        );
    } else {
        canvas.draw_text_centered(
            height / 2,
            2,
            t.text,
            None,
            "K2-OpenKlipper OS",
        );
    }
    (canvas, t.bg)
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
    let mut rotation = std::env::var("K2_DISPLAY_ROTATION")
        .ok()
        .filter(|s| !s.is_empty())
        .or_else(|| std::env::var("HELIX_DISPLAY_ROTATION").ok())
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

    let fb_path = env_or_pair("K2_FB_DEVICE", "HELIX_FB_DEVICE", "/dev/fb0");
    let mut fb = match FbDevice::open_with_rotation(&fb_path, rotation) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("k2splash: cannot open {fb_path}: {e}");
            return 0;
        }
    };

    let data_dir = PathBuf::from(env_or_pair(
        "K2_SPLASH_DATA_DIR",
        "HELIX_DATA_DIR",
        "/mnt/UDISK/printer_data_mainline/config/k2screen",
    ));
    let status_path = PathBuf::from(env_or_pair(
        "K2_SPLASH_STATUS_FILE",
        "HELIX_SPLASH_STATUS_FILE",
        "/tmp/k2splash-status",
    ));
    let min_free_kb = std::env::var("K2_SPLASH_MIN_FREE_KB")
        .ok()
        .filter(|s| !s.is_empty())
        .or_else(|| std::env::var("HELIX_SPLASH_MIN_FREE_KB").ok())
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(DEFAULT_MIN_FREE_KB);

    let dark_mode = read_dark_mode();
    run_splash_with_sink(
        &mut fb,
        width,
        height,
        &data_dir,
        &status_path,
        dark_mode,
        min_free_kb,
        Duration::from_millis(100),
        &QUIT,
        &HANDOFF_READY,
    );

    let _ = SystemTime::now();
    0
}

#[allow(clippy::too_many_arguments)]
pub fn run_splash_with_sink<S: DisplaySink>(
    sink: &mut S,
    width: u32,
    height: u32,
    data_dir: &Path,
    status_path: &Path,
    dark_mode: bool,
    min_free_kb: u64,
    tick: Duration,
    quit: &AtomicBool,
    handoff_ready: &AtomicBool,
) {
    let (base_canvas, clear_color) = build_splash_canvas(width, height, data_dir, dark_mode);
    let mut active_canvas = base_canvas.clone();

    let _ = sink.present_full(&active_canvas);

    let strip_y = height.saturating_sub(62);
    let strip_h = 52.min(height.saturating_sub(strip_y));
    let t = Theme::for_dark(dark_mode);
    let fg = t.text;
    let bg_pill = t.card_alt_bg;

    let start = Instant::now();
    let mut prev_sig: Option<(i128, u64)> = None;
    let mut last_hb_s: Option<u64> = None;
    let mut current_label = String::new();
    let mut shown_status = String::new();
    let mut last_mem_check_s = 0u64;

    while !quit.load(Ordering::SeqCst) {
        let elapsed_s = start.elapsed().as_secs();

        if let Some(sig) = file_sig(status_path) {
            if prev_sig != Some(sig) {
                prev_sig = Some(sig);
                last_hb_s = Some(elapsed_s);
                if let Ok(content) = fs::read_to_string(status_path) {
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
            let _ = sink.present_rect(
                &active_canvas,
                Rect::new(0, strip_y as i32, width as i32, strip_h as i32),
            );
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

        std::thread::sleep(tick);
    }

    if !handoff_ready.load(Ordering::SeqCst) {
        let _ = sink.clear_argb(clear_color);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fb::{Rotation, SimDisplay};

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

    fn make_raw_lvgl_xrgb_bin(w: u16, h: u16, argb: [u8; 4]) -> Vec<u8> {
        let mut blob = Vec::new();
        blob.extend_from_slice(&[0x19, 0x11]); // magic + XRGB8888
        blob.extend_from_slice(&0u16.to_le_bytes()); // uncompressed
        blob.extend_from_slice(&w.to_le_bytes());
        blob.extend_from_slice(&h.to_le_bytes());
        blob.extend_from_slice(&(w * 4).to_le_bytes());
        blob.extend_from_slice(&0u16.to_le_bytes());
        for _ in 0..(usize::from(w) * usize::from(h)) {
            blob.extend_from_slice(&argb);
        }
        blob
    }

    #[test]
    fn build_splash_canvas_and_cli_fallbacks_work() {
        let tmp = std::env::temp_dir().join(format!(
            "k2splash-test-{}-{}",
            std::process::id(),
            fastrand_seed()
        ));
        let pre = tmp.join("assets/images/prerendered");
        fs::create_dir_all(&pre).unwrap();

        // 1. Small canvas text fallback + full 800x480 pure-Rust dark & light splashes
        let (fallback_c, clear_fb) = build_splash_canvas(80, 40, &tmp, true);
        assert_eq!(clear_fb, Theme::dark().bg);
        assert_eq!(fallback_c.width, 80);

        let (rust_dark, clear_rd) = build_splash_canvas(800, 480, &tmp, true);
        assert_eq!(clear_rd, Theme::dark().bg);
        assert_eq!(rust_dark.get_pixel(0, 0), Some(Theme::dark().bg));
        assert_ne!(rust_dark.get_pixel(400, 180), Some(Theme::dark().bg));

        let (rust_light, clear_rl) = build_splash_canvas(800, 480, &tmp, false);
        assert_eq!(clear_rl, Theme::light().bg);
        assert_eq!(rust_light.get_pixel(0, 0), Some(Theme::light().bg));
        assert_ne!(rust_light.get_pixel(400, 180), Some(Theme::light().bg));

        // 2. Logo fallback
        fs::write(
            pre.join("splash-logo-medium.bin"),
            make_raw_lvgl_xrgb_bin(4, 4, [0x10, 0x20, 0x30, 0xff]),
        )
        .unwrap();
        let (logo_c, clear_logo) = build_splash_canvas(80, 40, &tmp, false);
        assert_eq!(clear_logo, BG_FALLBACK_DARK);
        assert_eq!(logo_c.get_pixel(40, 20), Some(0xff30_2010));

        // 3. Light 3D splash (non-exact size blends centered) & Dark 3D splash (exact size returns direct)
        fs::write(
            pre.join("splash-3d-light-medium.bin"),
            make_raw_lvgl_xrgb_bin(4, 4, [0xaa, 0xbb, 0xcc, 0xff]),
        )
        .unwrap();
        let (light_c, clear_light) = build_splash_canvas(40, 24, &tmp, false);
        assert_eq!(clear_light, BG_3D_LIGHT);
        assert_eq!(light_c.get_pixel(20, 12), Some(0xffcc_bbaa));

        fs::write(
            pre.join("splash-3d-dark-medium.bin"),
            make_raw_lvgl_xrgb_bin(40, 24, [0x22, 0x33, 0x44, 0xff]),
        )
        .unwrap();
        let (dark_c, clear_dark) = build_splash_canvas(40, 24, &tmp, true);
        assert_eq!(clear_dark, BG_3D_DARK);
        assert_eq!(dark_c.get_pixel(0, 0), Some(0xff44_3322));

        // file_sig & CLI version/help/missing-fb graceful exit
        assert!(file_sig(&pre.join("splash-3d-dark-medium.bin")).is_some());
        assert!(file_sig(&tmp.join("does-not-exist")).is_none());
        let _ = read_dark_mode();
        assert_eq!(
            cli_main_args(vec!["k2splash".into(), "--version".into()]),
            0
        );
        assert_eq!(
            cli_main_args(vec!["k2splash".into(), "--help".into()]),
            0
        );
        std::env::set_var("HELIX_FB_DEVICE", tmp.join("missing_fb0").to_str().unwrap());
        assert_eq!(
            cli_main_args(vec![
                "k2splash".into(),
                "-w".into(),
                "800".into(),
                "-h".into(),
                "480".into(),
                "-r".into(),
                "270".into(),
            ]),
            0
        );
        std::env::remove_var("HELIX_FB_DEVICE");

        // Exercise run_splash_with_sink status pill update, quit, and handoff preservation
        let status_file = tmp.join("status.txt");
        fs::write(&status_file, "Starting k2raker...").unwrap();
        let quit = AtomicBool::new(false);
        let handoff = AtomicBool::new(false);
        let mut sim = SimDisplay::new(160, 100, Rotation::Deg270);
        std::thread::scope(|s| {
            s.spawn(|| {
                std::thread::sleep(Duration::from_millis(30));
                quit.store(true, Ordering::SeqCst);
            });
            run_splash_with_sink(
                &mut sim,
                160,
                100,
                &tmp,
                &status_file,
                true,
                0,
                Duration::from_millis(5),
                &quit,
                &handoff,
            );
        });
        assert!(sim.present_count >= 2);
        assert_eq!(sim.canvas().get_pixel(0, 0), Some(BG_3D_DARK));

        // Handoff skips clear_argb
        let quit2 = AtomicBool::new(true);
        let handoff2 = AtomicBool::new(true);
        let mut sim2 = SimDisplay::new(160, 100, Rotation::Deg270);
        run_splash_with_sink(
            &mut sim2,
            160,
            100,
            &tmp,
            &status_file,
            false,
            0,
            Duration::from_millis(5),
            &quit2,
            &handoff2,
        );
        assert_eq!(sim2.present_count, 1);

        let _ = fs::remove_dir_all(&tmp);
    }

    fn fastrand_seed() -> u128 {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    }
}
