use std::fs;
use std::path::PathBuf;
use std::process::Command;

use serde_json::Value;

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_k2vision")
}

fn tmp_dir(name: &str) -> PathBuf {
    let mut p = std::env::temp_dir();
    p.push(format!("k2vision_cli_{}_{}", name, std::process::id()));
    let _ = fs::remove_dir_all(&p);
    fs::create_dir_all(&p).unwrap();
    p
}

fn write_png(path: &PathBuf, w: u32, h: u32, rgb: &[u8]) {
    let f = fs::File::create(path).unwrap();
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), w, h);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut writer = enc.write_header().unwrap();
    writer.write_image_data(rgb).unwrap();
}

#[test]
fn cli_version_and_power_off_json() {
    let out = Command::new(bin()).arg("--version").output().unwrap();
    assert!(out.status.success());
    let s = String::from_utf8(out.stdout).unwrap();
    assert!(s.starts_with("k2vision "), "got: {s}");

    let dir = tmp_dir("pwroff");
    let gpio = dir.join("value");
    fs::write(&gpio, b"0\n").unwrap();

    let out = Command::new(bin())
        .args(["power-off", "--gpio", gpio.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(out.status.success(), "stderr={}", String::from_utf8_lossy(&out.stderr));
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], true);
    assert_eq!(v["powered"], false);
    assert_eq!(fs::read_to_string(&gpio).unwrap().trim(), "1");
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_calibrate_offset_and_focus_json_end_to_end() {
    let dir = tmp_dir("offset");
    let w = 320usize;
    let h = 240usize;
    // Render 2 bright dots at (100, 120) and (220, 120) on dark background -> 120 px apart for 2.0 mm -> 60 px/mm
    let mut rgb = vec![45u8; w * h * 3];
    for y in 0..h {
        for x in 0..w {
            let d1 = ((x as f64 - 100.0).powi(2) + (y as f64 - 120.0).powi(2)).sqrt();
            let d2 = ((x as f64 - 220.0).powi(2) + (y as f64 - 120.0).powi(2)).sqrt();
            if d1 <= 14.0 || d2 <= 14.0 {
                let i = (y * w + x) * 3;
                rgb[i] = 230;
                rgb[i + 1] = 230;
                rgb[i + 2] = 225;
            }
        }
    }
    let img_p = dir.join("dots.png");
    let ov_p = dir.join("overlay.png");
    write_png(&img_p, w as u32, h as u32, &rgb);

    let out = Command::new(bin())
        .args([
            "calibrate-offset",
            "--image",
            img_p.to_str().unwrap(),
            "--dot1-mm",
            "174,175",
            "--dot2-mm",
            "176,175",
            "--cam-pos-mm",
            "175,196",
            "--overlay",
            ov_p.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out.status.success(), "stderr={}", String::from_utf8_lossy(&out.stderr));
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["ok"], true, "json={v}");
    let scale = v["px_per_mm"].as_f64().unwrap();
    let ox = v["offset_x_mm"].as_f64().unwrap();
    let oy = v["offset_y_mm"].as_f64().unwrap();
    assert!((scale - 60.0).abs() < 0.5, "scale={scale}");
    assert!(ox.abs() < 0.05, "ox={ox}");
    assert!((oy - 21.0).abs() < 0.05, "oy={oy}");
    assert!(ov_p.exists());

    // Also test focus subcommand on the same PNG vs a flat gray PNG
    let flat_p = dir.join("flat.png");
    write_png(&flat_p, w as u32, h as u32, &vec![100u8; w * h * 3]);
    let fout = Command::new(bin())
        .args([
            "focus",
            "--sample",
            &format!("2.0={}", flat_p.display()),
            "--sample",
            &format!("4.5={}", img_p.display()),
        ])
        .output()
        .unwrap();
    assert!(fout.status.success());
    let fv: Value = serde_json::from_slice(&fout.stdout).unwrap();
    assert_eq!(fv["ok"], true);
    assert_eq!(fv["best_z_mm"].as_f64().unwrap(), 4.5);

    let _ = fs::remove_dir_all(&dir);
}
