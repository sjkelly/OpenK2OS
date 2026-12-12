pub mod calib;
pub mod flow;
pub mod gpio;
pub mod img;
pub mod pa;
pub mod smart_prime;
#[doc(hidden)]
pub mod synth;
pub mod v4l2;

use std::fs;
use std::path::PathBuf;
use std::time::Duration;

use serde::Serialize;

use crate::calib::{analyze_focus_samples, calibrate_offset_two_dots};
use crate::flow::{
    analyze_flow_lines_single, analyze_flow_patch_single, analyze_flow_sweep, FlowMode, RasterAxis,
};
use crate::gpio::{NozzleCamPower, DEFAULT_GPIO_VALUE, DEFAULT_V4L_BY_ID_DIR};
use crate::img::{decode_jpeg, load_image, FrameStats};
use crate::pa::{analyze_pa_nested_single, analyze_pa_single, analyze_pa_sweep, ApexDir, PaMode};
use crate::smart_prime::{
    analyze_flow_smart_frame, analyze_pa_smart_frame, SmartFlowFrameConfig, SmartPaFrameConfig,
};
use crate::v4l2::{CaptureOptions, MjpegCamera};

const VERSION: &str = env!("CARGO_PKG_VERSION");

#[derive(Serialize)]
struct CaptureOutput {
    ok: bool,
    device: String,
    width: u32,
    height: u32,
    bytes: usize,
    out: String,
    stats: FrameStats,
}

fn usage() {
    eprintln!(
        "k2vision {VERSION} — pure-Rust nozzle-camera capture & optical calibration\n\
         \n\
         Subcommands:\n\
           capture          Power on nozzle cam, grab MJPEG frame, report focus/exposure JSON\n\
           power-off        Explicitly drive nozzle cam power GPIO off (gpio162 = 1)\n\
           focus            Score Z=image samples and report sharpest focal Z height\n\
           calibrate-offset Detect 2 printed fiducial dots -> px_per_mm & (offset_x, offset_y)\n\
           analyze-pa       Analyze PA=image sweep (nested speed-change or chevron) -> optimal PA\n\
           analyze-flow     Analyze FLOW=image lines or patches -> optimal flow_ratio\n"
    );
}

fn parse_kv_f64_path(s: &str) -> Result<(f64, String), String> {
    let (k, v) = s
        .split_once('=')
        .ok_or_else(|| format!("expected VALUE=PATH, got '{s}'"))?;
    let num: f64 = k
        .parse()
        .map_err(|_| format!("invalid numeric key '{k}' in '{s}'"))?;
    Ok((num, v.to_string()))
}

fn parse_pair_f64(s: &str) -> Result<(f64, f64), String> {
    let (a, b) = s
        .split_once(',')
        .ok_or_else(|| format!("expected X,Y, got '{s}'"))?;
    let x: f64 = a.trim().parse().map_err(|_| format!("invalid X '{a}'"))?;
    let y: f64 = b.trim().parse().map_err(|_| format!("invalid Y '{b}'"))?;
    Ok((x, y))
}

fn next_arg(args: &[String], i: &mut usize, flag: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("missing value for {flag}"))
}

fn cmd_capture(args: &[String]) -> Result<(), String> {
    let mut out_path = PathBuf::from("/tmp/nozzle_cam.jpg");
    let mut png_path: Option<PathBuf> = None;
    let mut gpio_path = PathBuf::from(DEFAULT_GPIO_VALUE);
    let mut by_id_dir = PathBuf::from(DEFAULT_V4L_BY_ID_DIR);
    let mut device: Option<String> = None;
    let mut keep_power = false;
    let mut no_power = false;
    let mut opts = CaptureOptions::default();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => out_path = PathBuf::from(next_arg(args, &mut i, "--out")?),
            "--png" => png_path = Some(PathBuf::from(next_arg(args, &mut i, "--png")?)),
            "--gpio" => gpio_path = PathBuf::from(next_arg(args, &mut i, "--gpio")?),
            "--by-id" => by_id_dir = PathBuf::from(next_arg(args, &mut i, "--by-id")?),
            "--device" => device = Some(next_arg(args, &mut i, "--device")?),
            "--width" => {
                opts.width = next_arg(args, &mut i, "--width")?
                    .parse()
                    .map_err(|_| "invalid --width")?
            }
            "--height" => {
                opts.height = next_arg(args, &mut i, "--height")?
                    .parse()
                    .map_err(|_| "invalid --height")?
            }
            "--fps" => {
                opts.fps = next_arg(args, &mut i, "--fps")?
                    .parse()
                    .map_err(|_| "invalid --fps")?
            }
            "--warmup-frames" => {
                opts.warmup_frames = next_arg(args, &mut i, "--warmup-frames")?
                    .parse()
                    .map_err(|_| "invalid --warmup-frames")?
            }
            "--timeout-ms" => {
                opts.timeout_ms = next_arg(args, &mut i, "--timeout-ms")?
                    .parse()
                    .map_err(|_| "invalid --timeout-ms")?
            }
            "--exposure" => {
                opts.exposure = Some(
                    next_arg(args, &mut i, "--exposure")?
                        .parse()
                        .map_err(|_| "invalid --exposure")?,
                )
            }
            "--brightness" => {
                opts.brightness = Some(
                    next_arg(args, &mut i, "--brightness")?
                        .parse()
                        .map_err(|_| "invalid --brightness")?,
                )
            }
            "--contrast" => {
                opts.contrast = Some(
                    next_arg(args, &mut i, "--contrast")?
                        .parse()
                        .map_err(|_| "invalid --contrast")?,
                )
            }
            "--gain" => {
                opts.gain = Some(
                    next_arg(args, &mut i, "--gain")?
                        .parse()
                        .map_err(|_| "invalid --gain")?,
                )
            }
            "--keep-power" => keep_power = true,
            "--no-power" => no_power = true,
            other => return Err(format!("unknown capture flag: {other}")),
        }
        i += 1;
    }

    let _power_guard = if no_power {
        None
    } else {
        Some(
            NozzleCamPower::turn_on(&gpio_path, keep_power)
                .map_err(|e| format!("failed to power on nozzle cam: {e}"))?,
        )
    };

    let dev_path = match device {
        Some(d) => d,
        None => gpio::wait_for_sub_camera(
            &by_id_dir,
            Duration::from_millis(opts.timeout_ms.max(500) as u64),
        )
        .map_err(|e| format!("nozzle camera did not enumerate: {e}"))?
        .to_string_lossy()
        .into_owned(),
    };

    let mut cam =
        MjpegCamera::open(&dev_path, &opts).map_err(|e| format!("open {dev_path}: {e}"))?;
    let frame = cam
        .grab_mjpeg(opts.warmup_frames, opts.timeout_ms)
        .map_err(|e| format!("grab frame from {dev_path}: {e}"))?;
    drop(cam);

    fs::write(&out_path, &frame.mjpeg)
        .map_err(|e| format!("write {}: {e}", out_path.display()))?;
    let rgb = decode_jpeg(&frame.mjpeg).map_err(|e| format!("decode captured MJPEG: {e}"))?;
    if let Some(pp) = png_path {
        rgb.save_png(&pp)
            .map_err(|e| format!("write {}: {e}", pp.display()))?;
    }
    let stats = rgb.to_luma().frame_stats();

    let out = CaptureOutput {
        ok: true,
        device: dev_path,
        width: frame.width,
        height: frame.height,
        bytes: frame.mjpeg.len(),
        out: out_path.to_string_lossy().into_owned(),
        stats,
    };
    println!("{}", serde_json::to_string(&out).unwrap());
    Ok(())
}

fn cmd_power_off(args: &[String]) -> Result<(), String> {
    let mut gpio_path = PathBuf::from(DEFAULT_GPIO_VALUE);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--gpio" => gpio_path = PathBuf::from(next_arg(args, &mut i, "--gpio")?),
            other => return Err(format!("unknown power-off flag: {other}")),
        }
        i += 1;
    }
    NozzleCamPower::turn_off_path(&gpio_path)
        .map_err(|e| format!("power off {}: {e}", gpio_path.display()))?;
    println!(
        "{}",
        serde_json::json!({"ok": true, "gpio": gpio_path.to_string_lossy(), "powered": false})
    );
    Ok(())
}

fn cmd_focus(args: &[String]) -> Result<(), String> {
    let mut pairs = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sample" => pairs.push(parse_kv_f64_path(&next_arg(args, &mut i, "--sample")?)?),
            other => return Err(format!("unknown focus flag: {other}")),
        }
        i += 1;
    }
    if pairs.is_empty() {
        return Err("focus requires at least one --sample Z=PATH".into());
    }
    let mut loaded = Vec::with_capacity(pairs.len());
    for (z, path) in pairs {
        let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
        loaded.push((z, path, img));
    }
    let refs: Vec<(f64, String, &img::RgbImage)> =
        loaded.iter().map(|(z, p, im)| (*z, p.clone(), im)).collect();
    let res = analyze_focus_samples(&refs);
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

fn cmd_calibrate_offset(args: &[String]) -> Result<(), String> {
    let mut image_path: Option<String> = None;
    let mut dot1: Option<(f64, f64)> = None;
    let mut dot2: Option<(f64, f64)> = None;
    let mut cam_pos: Option<(f64, f64)> = None;
    let mut flip_x = false;
    let mut flip_y = false;
    let mut overlay_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--image" => image_path = Some(next_arg(args, &mut i, "--image")?),
            "--dot1-mm" => dot1 = Some(parse_pair_f64(&next_arg(args, &mut i, "--dot1-mm")?)?),
            "--dot2-mm" => dot2 = Some(parse_pair_f64(&next_arg(args, &mut i, "--dot2-mm")?)?),
            "--cam-pos-mm" => {
                cam_pos = Some(parse_pair_f64(&next_arg(args, &mut i, "--cam-pos-mm")?)?)
            }
            "--flip-x" => flip_x = true,
            "--flip-y" => flip_y = true,
            "--overlay" => overlay_path = Some(next_arg(args, &mut i, "--overlay")?),
            other => return Err(format!("unknown calibrate-offset flag: {other}")),
        }
        i += 1;
    }

    let path = image_path.ok_or("calibrate-offset requires --image PATH")?;
    let d1 = dot1.ok_or("calibrate-offset requires --dot1-mm X,Y")?;
    let d2 = dot2.ok_or("calibrate-offset requires --dot2-mm X,Y")?;
    let cp = cam_pos.ok_or("calibrate-offset requires --cam-pos-mm X,Y")?;

    let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
    let mut ov = overlay_path.as_ref().map(|_| img.clone());
    let res = calibrate_offset_two_dots(&img, d1, d2, cp, flip_x, flip_y, ov.as_mut());
    if let (Some(op), Some(ov_img)) = (overlay_path, ov) {
        ov_img
            .save_png(&op)
            .map_err(|e| format!("save overlay {op}: {e}"))?;
    }
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

fn cmd_analyze_pa(args: &[String]) -> Result<(), String> {
    let mut samples = Vec::new();
    let mut mode = PaMode::Chevron;
    let mut apex_dir = ApexDir::Auto;
    let mut pair_spacing_mm = 2.6f64;
    let mut fast_len_mm = 10.0f64;
    let mut flip_y = false;
    let mut overlay_dir: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sample" => samples.push(parse_kv_f64_path(&next_arg(args, &mut i, "--sample")?)?),
            "--mode" => mode = PaMode::parse(&next_arg(args, &mut i, "--mode")?)?,
            "--apex-dir" => apex_dir = ApexDir::parse(&next_arg(args, &mut i, "--apex-dir")?)?,
            "--pair-spacing-mm" => {
                pair_spacing_mm = next_arg(args, &mut i, "--pair-spacing-mm")?
                    .parse()
                    .map_err(|_| "invalid --pair-spacing-mm")?
            }
            "--fast-len-mm" => {
                fast_len_mm = next_arg(args, &mut i, "--fast-len-mm")?
                    .parse()
                    .map_err(|_| "invalid --fast-len-mm")?
            }
            "--flip-y" => flip_y = true,
            "--overlay-dir" => {
                overlay_dir = Some(PathBuf::from(next_arg(args, &mut i, "--overlay-dir")?))
            }
            other => return Err(format!("unknown analyze-pa flag: {other}")),
        }
        i += 1;
    }
    if samples.is_empty() {
        return Err("analyze-pa requires --sample PA=PATH (at least 3 samples)".into());
    }
    if let Some(dir) = &overlay_dir {
        fs::create_dir_all(dir).map_err(|e| format!("mkdir {}: {e}", dir.display()))?;
    }

    let mut cands = Vec::with_capacity(samples.len());
    for (pa_val, path) in samples {
        let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
        let mut ov = overlay_dir.as_ref().map(|_| img.clone());
        let metrics = match mode {
            PaMode::Chevron => analyze_pa_single(pa_val, &path, &img, apex_dir, ov.as_mut()),
            PaMode::Nested => analyze_pa_nested_single(
                pa_val,
                &path,
                &img,
                pair_spacing_mm,
                fast_len_mm,
                flip_y,
                ov.as_mut(),
            ),
        };
        if let (Some(dir), Some(ov_img)) = (&overlay_dir, ov) {
            let out_p = dir.join(format!("pa_{:.4}.png", pa_val));
            ov_img
                .save_png(&out_p)
                .map_err(|e| format!("save {}: {e}", out_p.display()))?;
        }
        cands.push(metrics);
    }

    let res = analyze_pa_sweep(cands);
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

fn cmd_analyze_flow(args: &[String]) -> Result<(), String> {
    let mut mode = FlowMode::Lines;
    let mut axis = RasterAxis::Auto;
    let mut pitch_mm = 2.0f64;
    let mut target_width_mm = 0.42f64;
    let mut line_spacing_mm = 0.40f64;
    let mut px_per_mm = 65.0f64;
    let mut samples = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--mode" => mode = FlowMode::parse(&next_arg(args, &mut i, "--mode")?)?,
            "--axis" => axis = RasterAxis::parse(&next_arg(args, &mut i, "--axis")?)?,
            "--pitch-mm" => {
                pitch_mm = next_arg(args, &mut i, "--pitch-mm")?
                    .parse()
                    .map_err(|_| "invalid --pitch-mm")?
            }
            "--target-width-mm" => {
                target_width_mm = next_arg(args, &mut i, "--target-width-mm")?
                    .parse()
                    .map_err(|_| "invalid --target-width-mm")?
            }
            "--line-spacing-mm" => {
                line_spacing_mm = next_arg(args, &mut i, "--line-spacing-mm")?
                    .parse()
                    .map_err(|_| "invalid --line-spacing-mm")?
            }
            "--px-per-mm" => {
                px_per_mm = next_arg(args, &mut i, "--px-per-mm")?
                    .parse()
                    .map_err(|_| "invalid --px-per-mm")?
            }
            "--sample" => samples.push(parse_kv_f64_path(&next_arg(args, &mut i, "--sample")?)?),
            other => return Err(format!("unknown analyze-flow flag: {other}")),
        }
        i += 1;
    }
    if samples.is_empty() {
        return Err("analyze-flow requires --sample FLOW=PATH (at least 3 samples)".into());
    }

    let mut cands = Vec::with_capacity(samples.len());
    for (flow_val, path) in samples {
        let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
        let m = match mode {
            FlowMode::Lines => {
                analyze_flow_lines_single(flow_val, &path, &img, pitch_mm, target_width_mm, axis)
            }
            FlowMode::Patch => {
                analyze_flow_patch_single(flow_val, &path, &img, line_spacing_mm, px_per_mm, axis)
            }
        };
        cands.push(m);
    }

    let res = analyze_flow_sweep(mode, cands);
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

fn cmd_analyze_smart_flow(args: &[String]) -> Result<(), String> {
    let mut image_path: Option<String> = None;
    let mut nozzle_d = 0.4f64;
    let mut prior_flow = 1.0f64;
    let mut px_per_mm = 48.5f64;
    let mut overlay_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--image" => image_path = Some(next_arg(args, &mut i, "--image")?),
            "--nozzle-d" => {
                nozzle_d = next_arg(args, &mut i, "--nozzle-d")?
                    .parse()
                    .map_err(|_| "invalid --nozzle-d")?
            }
            "--prior-flow" => {
                prior_flow = next_arg(args, &mut i, "--prior-flow")?
                    .parse()
                    .map_err(|_| "invalid --prior-flow")?
            }
            "--px-per-mm" => {
                px_per_mm = next_arg(args, &mut i, "--px-per-mm")?
                    .parse()
                    .map_err(|_| "invalid --px-per-mm")?
            }
            "--overlay" => overlay_path = Some(next_arg(args, &mut i, "--overlay")?),
            other => return Err(format!("unknown analyze-smart-flow flag: {other}")),
        }
        i += 1;
    }
    let path = image_path.ok_or("analyze-smart-flow requires --image PATH")?;
    let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
    let cfg = SmartFlowFrameConfig::for_nozzle_and_prior(nozzle_d, prior_flow, px_per_mm);
    let mut ov = overlay_path.as_ref().map(|_| img.clone());
    let res = analyze_flow_smart_frame(&img, &cfg, ov.as_mut());
    if let (Some(op), Some(ov_img)) = (overlay_path, ov) {
        ov_img
            .save_png(&op)
            .map_err(|e| format!("save overlay {op}: {e}"))?;
    }
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

fn cmd_analyze_smart_pa(args: &[String]) -> Result<(), String> {
    let mut image_path: Option<String> = None;
    let mut prior_k0 = 0.040f64;
    let mut prior_n = 0.75f64;
    let mut ref_vel = 2.0f64;
    let mut nozzle_d = 0.4f64;
    let mut px_per_mm = 48.5f64;
    let mut flip_y = false;
    let mut overlay_path: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--image" => image_path = Some(next_arg(args, &mut i, "--image")?),
            "--prior-k0" => {
                prior_k0 = next_arg(args, &mut i, "--prior-k0")?
                    .parse()
                    .map_err(|_| "invalid --prior-k0")?
            }
            "--prior-exponent" => {
                prior_n = next_arg(args, &mut i, "--prior-exponent")?
                    .parse()
                    .map_err(|_| "invalid --prior-exponent")?
            }
            "--ref-vel" => {
                ref_vel = next_arg(args, &mut i, "--ref-vel")?
                    .parse()
                    .map_err(|_| "invalid --ref-vel")?
            }
            "--nozzle-d" => {
                nozzle_d = next_arg(args, &mut i, "--nozzle-d")?
                    .parse()
                    .map_err(|_| "invalid --nozzle-d")?
            }
            "--px-per-mm" => {
                px_per_mm = next_arg(args, &mut i, "--px-per-mm")?
                    .parse()
                    .map_err(|_| "invalid --px-per-mm")?
            }
            "--flip-y" => flip_y = true,
            "--overlay" => overlay_path = Some(next_arg(args, &mut i, "--overlay")?),
            other => return Err(format!("unknown analyze-smart-pa flag: {other}")),
        }
        i += 1;
    }
    let path = image_path.ok_or("analyze-smart-pa requires --image PATH")?;
    let img = load_image(&path).map_err(|e| format!("load {path}: {e}"))?;
    let cfg =
        SmartPaFrameConfig::for_prior(prior_k0, prior_n, ref_vel, nozzle_d, None, px_per_mm, flip_y);
    let mut ov = overlay_path.as_ref().map(|_| img.clone());
    let res = analyze_pa_smart_frame(&img, &cfg, ov.as_mut());
    if let (Some(op), Some(ov_img)) = (overlay_path, ov) {
        ov_img
            .save_png(&op)
            .map_err(|e| format!("save overlay {op}: {e}"))?;
    }
    println!("{}", serde_json::to_string(&res).unwrap());
    Ok(())
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    if args.len() < 2 {
        usage();
        return 2;
    }
    let res = match args[1].as_str() {
        "--version" | "-V" => {
            println!("k2vision {VERSION}");
            Ok(())
        }
        "--help" | "-h" | "help" => {
            usage();
            Ok(())
        }
        "capture" => cmd_capture(&args[2..]),
        "power-off" => cmd_power_off(&args[2..]),
        "focus" => cmd_focus(&args[2..]),
        "calibrate-offset" => cmd_calibrate_offset(&args[2..]),
        "analyze-pa" => cmd_analyze_pa(&args[2..]),
        "analyze-flow" => cmd_analyze_flow(&args[2..]),
        "analyze-smart-flow" => cmd_analyze_smart_flow(&args[2..]),
        "analyze-smart-pa" => cmd_analyze_smart_pa(&args[2..]),
        other => Err(format!("unknown subcommand '{other}'")),
    };
    if let Err(e) = res {
        eprintln!("k2vision error: {e}");
        return 1;
    }
    0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::img::RgbImage;
    use crate::synth::{
        make_pei_bed, render_flow_lines, render_flow_patch, render_offset_dots, render_pa_chevron,
    };

    #[test]
    fn pa_sweep_recovers_true_pa_white_pla_on_dark_pei() {
        let true_pa = 0.044;
        let pas = [0.012, 0.020, 0.028, 0.036, 0.044, 0.052, 0.060, 0.068, 0.076];
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let img = render_pa_chevron(
                400,
                300,
                k,
                true_pa,
                26.0,
                [48.0, 44.0, 42.0],
                [232.0, 230.0, 224.0],
                2.0,
                100 + idx as u64,
            );
            let m = analyze_pa_single(k, &format!("pa_{k:.3}.png"), &img, ApexDir::Auto, None);
            assert!(m.valid, "candidate PA={k} invalid: {:?}", m.reason);
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "PA sweep failed: {:?} (conf={:.2}, corr={:.2})", res.reason, res.confidence, res.bulge_correlation);
        assert!(
            (res.best_pa - true_pa).abs() < 0.005,
            "expected ~{true_pa:.4}, got {:.4} (zero={:?}, min={:?})",
            res.best_pa,
            res.zero_crossing_pa,
            res.min_score_pa
        );
        assert!(res.bulge_correlation < -0.90, "corr={:.3}", res.bulge_correlation);
        assert!(res.confidence > 0.70, "conf={:.3}", res.confidence);
    }

    #[test]
    fn pa_sweep_recovers_true_pa_black_filament_on_gold_pei() {
        // Dark filament on bright textured gold PEI tests polarity-invariant contrast!
        let true_pa = 0.062;
        let pas = [0.020, 0.030, 0.040, 0.050, 0.060, 0.070, 0.080, 0.090];
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let img = render_pa_chevron(
                400,
                300,
                k,
                true_pa,
                24.0,
                [175.0, 140.0, 72.0],
                [28.0, 28.0, 32.0],
                -3.0,
                200 + idx as u64,
            );
            let m = analyze_pa_single(k, &format!("blk_{k:.3}.png"), &img, ApexDir::Auto, None);
            assert!(m.valid, "dark filament PA={k} invalid: {:?}", m.reason);
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "dark PA sweep failed: {:?}", res.reason);
        assert!(
            (res.best_pa - true_pa).abs() < 0.006,
            "expected ~{true_pa:.4}, got {:.4}",
            res.best_pa
        );
    }

    #[test]
    fn pa_sweep_recovers_colored_red_filament_at_low_luma_contrast() {
        // Red filament whose luma closely matches medium-gray bed -> tests chroma contrast path!
        let true_pa = 0.034;
        let pas = [0.010, 0.018, 0.026, 0.034, 0.042, 0.050, 0.058, 0.066];
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let img = render_pa_chevron(
                400,
                300,
                k,
                true_pa,
                24.0,
                [95.0, 95.0, 95.0],
                [195.0, 50.0, 45.0],
                0.0,
                300 + idx as u64,
            );
            let m = analyze_pa_single(k, &format!("red_{k:.3}.png"), &img, ApexDir::Auto, None);
            assert!(m.valid, "red filament PA={k} invalid: {:?}", m.reason);
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "red PA sweep failed: {:?}", res.reason);
        assert!(
            (res.best_pa - true_pa).abs() < 0.006,
            "expected ~{true_pa:.4}, got {:.4}",
            res.best_pa
        );
    }

    #[test]
    fn pa_sweep_rejects_flat_noise_frames_safely() {
        let mut cands = Vec::new();
        for (idx, &k) in [0.02, 0.04, 0.06, 0.08].iter().enumerate() {
            let img = make_pei_bed(320, 240, [60.0, 58.0, 55.0], 6.0, 400 + idx as u64);
            cands.push(analyze_pa_single(k, "blank.png", &img, ApexDir::Auto, None));
        }
        let res = analyze_pa_sweep(cands);
        assert!(!res.ok, "blank frames must be rejected");
    }

    #[test]
    fn flow_lines_self_calibrates_pitch_and_solves_flow_ratio() {
        let true_flow = 0.96;
        let flows = [0.88, 0.92, 0.96, 1.00, 1.04, 1.08];
        let mut cands = Vec::new();
        for (idx, &f) in flows.iter().enumerate() {
            // Deliberately vary px_per_mm slightly per frame to prove pitch self-calibration works!
            let px_per_mm = 50.0 + idx as f64 * 0.4;
            let img = render_flow_lines(
                480,
                320,
                f,
                true_flow,
                2.0,
                0.45,
                px_per_mm,
                [46.0, 44.0, 42.0],
                [225.0, 222.0, 218.0],
                500 + idx as u64,
            );
            let m = analyze_flow_lines_single(f, "fl.png", &img, 2.0, 0.45, RasterAxis::Auto);
            assert!(m.valid, "flow={f} invalid: {:?}", m.reason);
            assert!(
                (m.px_per_mm - px_per_mm).abs() < 1.0,
                "pitch calibration drifted: got {:.3}, expected {:.3} (flow={f})",
                m.px_per_mm,
                px_per_mm
            );
            cands.push(m);
        }
        let res = analyze_flow_sweep(FlowMode::Lines, cands);
        assert!(res.ok, "flow lines failed: {:?}", res.reason);
        assert!(
            (res.best_flow_ratio - true_flow).abs() < 0.015,
            "expected ~{true_flow:.3}, got {:.3}",
            res.best_flow_ratio
        );
        assert!(res.r_squared.unwrap() > 0.98);
    }

    #[test]
    fn flow_patch_finds_knee_between_gaps_and_overextrusion_ridges() {
        let true_flow = 0.975;
        let flows = [0.85, 0.90, 0.95, 0.975, 1.00, 1.05, 1.10];
        let mut cands = Vec::new();
        for (idx, &f) in flows.iter().enumerate() {
            let img = render_flow_patch(
                400,
                300,
                f,
                true_flow,
                0.40,
                65.0,
                [210.0, 208.0, 200.0],
                600 + idx as u64,
            );
            cands.push(analyze_flow_patch_single(
                f,
                "patch.png",
                &img,
                0.40,
                65.0,
                RasterAxis::Auto,
            ));
        }
        let res = analyze_flow_sweep(FlowMode::Patch, cands);
        assert!(res.ok, "flow patch failed: {:?} (conf={:.2})", res.reason, res.confidence);
        assert!(
            (res.best_flow_ratio - true_flow).abs() < 0.02,
            "expected ~{true_flow:.3}, got {:.3}",
            res.best_flow_ratio
        );
    }

    #[test]
    fn calibrate_offset_recovers_exact_xy_offset_scale_and_rotation() {
        let true_off = (1.35, 20.85);
        let true_scale = 64.0;
        let true_rot = 2.4;
        let dot1 = (172.0, 175.0);
        let dot2 = (178.0, 175.0);
        let cam_pos = (175.0, 196.0);
        let img = render_offset_dots(
            640, 480, dot1, dot2, cam_pos, true_off, true_scale, true_rot, 700,
        );
        let mut ov = img.clone();
        let res = calibrate_offset_two_dots(&img, dot1, dot2, cam_pos, false, false, Some(&mut ov));
        assert!(res.ok, "offset cal failed: {:?}", res.reason);
        assert!((res.px_per_mm - true_scale).abs() < 0.8, "px_per_mm={:.2}", res.px_per_mm);
        assert!((res.offset_x_mm - true_off.0).abs() < 0.08, "ox={:.3}", res.offset_x_mm);
        assert!((res.offset_y_mm - true_off.1).abs() < 0.08, "oy={:.3}", res.offset_y_mm);
        assert!(
            (res.cam_rotation_deg - true_rot).abs() < 0.4,
            "rot={:.2}",
            res.cam_rotation_deg
        );
    }

    #[test]
    fn focus_sweep_picks_sharpest_z_height() {
        let sharp = render_pa_chevron(
            320,
            240,
            0.044,
            0.044,
            22.0,
            [50.0, 48.0, 45.0],
            [225.0, 222.0, 218.0],
            0.0,
            800,
        );
        // Simulate defocus by box-blurring RGB channels via luma approximation
        let blur_img = |src: &RgbImage, rad: usize| -> RgbImage {
            let l = src.to_luma().box_blur(rad);
            let mut data = Vec::with_capacity(src.width * src.height * 3);
            for &v in &l.data {
                let u = v.clamp(0.0, 255.0) as u8;
                data.extend_from_slice(&[u, u, u]);
            }
            RgbImage {
                width: src.width,
                height: src.height,
                data,
            }
        };
        let z2 = blur_img(&sharp, 4);
        let z4 = sharp;
        let z6 = blur_img(&z4, 3);
        let z8 = blur_img(&z4, 7);
        let res = analyze_focus_samples(&[
            (2.0, "z2.png".into(), &z2),
            (4.0, "z4.png".into(), &z4),
            (6.0, "z6.png".into(), &z6),
            (8.0, "z8.png".into(), &z8),
        ]);
        assert!(res.ok);
        assert_eq!(res.best_z_mm, 4.0);
    }

    #[test]
    fn pa_auto_orientation_works_for_all_four_cardinal_directions_and_high_noise() {
        let true_pa = 0.050;
        let pas = [0.018, 0.030, 0.042, 0.050, 0.058, 0.070, 0.082];
        for (dir_idx, rot_base) in [0.0f64, 90.0, 180.0, 270.0].iter().enumerate() {
            let mut cands = Vec::new();
            for (idx, &k) in pas.iter().enumerate() {
                // High PEI speckle + 6 deg camera tilt on top of each cardinal rotation
                let mut img = render_pa_chevron(
                    360,
                    360,
                    k,
                    true_pa,
                    22.0,
                    [52.0, 48.0, 44.0],
                    [224.0, 220.0, 214.0],
                    rot_base + 5.0,
                    1000 + dir_idx as u64 * 50 + idx as u64,
                );
                // Add extra sensor read noise
                let mut rng = crate::synth::Rng::new(2000 + dir_idx as u64 * 50 + idx as u64);
                for px in &mut img.data {
                    let v = (*px as f64 + rng.gauss() * 8.0).clamp(0.0, 255.0);
                    *px = v as u8;
                }
                let m = analyze_pa_single(k, "rot.png", &img, ApexDir::Auto, None);
                assert!(m.valid, "rot={rot_base} PA={k} failed: {:?}", m.reason);
                cands.push(m);
            }
            let res = analyze_pa_sweep(cands);
            assert!(
                res.ok && (res.best_pa - true_pa).abs() < 0.007,
                "rot={rot_base}: ok={} best_pa={:.4} conf={:.2} corr={:.2} reason={:?}",
                res.ok,
                res.best_pa,
                res.confidence,
                res.bulge_correlation,
                res.reason
            );
        }
    }

    #[test]
    fn png_roundtrip_and_cli_overlay_work() {
        let img = render_pa_chevron(
            240,
            180,
            0.04,
            0.04,
            18.0,
            [50.0, 50.0, 50.0],
            [220.0, 220.0, 220.0],
            0.0,
            900,
        );
        let tmp = std::env::temp_dir().join(format!("k2vision_rt_{}.png", std::process::id()));
        img.save_png(&tmp).unwrap();
        let loaded = load_image(&tmp).unwrap();
        assert_eq!(loaded.width, img.width);
        assert_eq!(loaded.height, img.height);
        assert_eq!(loaded.data, img.data);
        let _ = fs::remove_file(&tmp);
    }

    #[test]
    fn pa_and_offset_survive_harsh_textured_black_pei_specular_glints() {
        // Real K2 Plus textured black PEI under coaxial white LED produces intense 220-255
        // white specular glints across the entire bed background.
        let true_off = (-0.80, -21.00);
        let true_scale = 50.0;
        let dot1 = (87.0, 90.0);
        let dot2 = (93.0, 90.0);
        let cam_pos = (89.2, 69.0);
        let mut dot_img = render_offset_dots(
            640, 480, dot1, dot2, cam_pos, true_off, true_scale, 0.5, 910,
        );
        // Darken bed to realistic black PEI base then inject coaxial specular glints
        for px in dot_img.data.chunks_exact_mut(3) {
            let l = 0.299 * px[0] as f64 + 0.587 * px[1] as f64 + 0.114 * px[2] as f64;
            if l < 110.0 {
                px[0] = (px[0] / 4).min(12);
                px[1] = (px[1] / 4).min(12);
                px[2] = (px[2] / 4).min(14);
            }
        }
        crate::synth::inject_pei_specular_glints(&mut dot_img, 911, 110.0);
        // Also paint a realistic 14 px silk-PLA molten bridge connecting Dot 1 and Dot 2
        for y in 233..247 {
            for x in 170..470 {
                dot_img.set(x, y, [226, 212, 160]);
            }
        }
        let off = calibrate_offset_two_dots(&dot_img, dot1, dot2, cam_pos, false, false, None);
        assert!(off.ok, "glint offset cal failed: {:?}", off.reason);
        assert!((off.offset_x_mm - true_off.0).abs() < 0.12, "ox={:.3}", off.offset_x_mm);
        assert!((off.offset_y_mm - true_off.1).abs() < 0.12, "oy={:.3}", off.offset_y_mm);
        assert!((off.px_per_mm - true_scale).abs() < 1.2, "scale={:.2}", off.px_per_mm);

        // PA sweep with gold/amber filament over harsh sparkling black PEI
        let true_pa = 0.056;
        let pas = [0.020, 0.032, 0.044, 0.056, 0.068, 0.080, 0.092];
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let mut img = render_pa_chevron(
                400,
                300,
                k,
                true_pa,
                22.0,
                [8.0, 8.0, 10.0],
                [215.0, 165.0, 55.0],
                0.0,
                920 + idx as u64,
            );
            crate::synth::inject_pei_specular_glints(&mut img, 950 + idx as u64, 70.0);
            // Place a large bright PEI glare cluster directly outside the apex bisector (+65 px)
            // to ensure `r_outer` scans outward from the chevron peak rather than inward from +r_hi.
            for dy in -8isize..=8 {
                for dx in -8isize..=8 {
                    let gx = (305isize + dx) as usize;
                    let gy = (150isize + dy) as usize;
                    if gx < img.width && gy < img.height {
                        img.set(gx, gy, [252, 252, 255]);
                    }
                }
            }
            let m = analyze_pa_single(k, "pei.png", &img, ApexDir::Auto, None);
            assert!(m.valid, "glint PA={k} invalid: {:?}", m.reason);
            cands.push(m);
        }
        let pa_res = analyze_pa_sweep(cands);
        assert!(pa_res.ok, "glint PA sweep failed: {:?}", pa_res.reason);
        assert!(
            (pa_res.best_pa - true_pa).abs() < 0.008,
            "expected ~{true_pa:.4}, got {:.4}",
            pa_res.best_pa
        );
    }

    #[test]
    fn pa_nested_recovers_true_pa_over_harsh_pei_glints_and_lighting_tilt() {
        let true_pa = 0.062;
        let pas = [0.000, 0.015, 0.030, 0.045, 0.060, 0.075, 0.090, 0.105];
        let ppm = 20.0;
        let pair_mm = 2.6;
        let fast_mm = 10.0;
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let mut img = crate::synth::render_pa_nested_hairpin(
                480,
                360,
                k,
                true_pa,
                ppm,
                pair_mm,
                fast_mm,
                [8.0, 8.0, 10.0],
                [215.0, 165.0, 55.0],
                -0.8,
                false,
                1000 + idx as u64,
            );
            crate::synth::inject_pei_specular_glints(&mut img, 1050 + idx as u64, 70.0);
            let mut ov = img.clone();
            let m = analyze_pa_nested_single(k, "nested.png", &img, pair_mm, fast_mm, false, Some(&mut ov));
            assert!(m.valid, "nested PA={k} invalid: {:?}", m.reason);
            let est_ppm = m.px_per_mm.unwrap_or(0.0);
            assert!(
                (est_ppm - ppm).abs() / ppm < 0.05,
                "nested PA={k} bad px_per_mm={est_ppm:.2} (expected {ppm})"
            );
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "nested PA sweep failed: {:?}", res.reason);
        assert!(
            res.bulge_correlation < -0.92,
            "expected strong negative corr, got {:.3}",
            res.bulge_correlation
        );
        assert!(
            res.confidence >= 0.70,
            "expected high confidence, got {:.2}",
            res.confidence
        );
        assert!(
            (res.best_pa - true_pa).abs() < 0.007,
            "expected ~{true_pa:.4}, got {:.4} (zero={:?} min={:?})",
            res.best_pa,
            res.zero_crossing_pa,
            res.min_score_pa
        );
    }

    #[test]
    fn pa_nested_flip_y_and_dark_filament_on_gold_pei() {
        let true_pa = 0.048;
        let pas = [0.012, 0.024, 0.036, 0.048, 0.060, 0.072, 0.084];
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let img = crate::synth::render_pa_nested_hairpin(
                480,
                360,
                k,
                true_pa,
                20.0,
                2.6,
                10.0,
                [175.0, 145.0, 75.0],
                [26.0, 26.0, 28.0],
                1.1,
                true,
                1100 + idx as u64,
            );
            let m = analyze_pa_nested_single(k, "dark.png", &img, 2.6, 10.0, true, None);
            assert!(m.valid, "dark nested PA={k} invalid: {:?}", m.reason);
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "dark nested PA sweep failed: {:?}", res.reason);
        assert!(
            (res.best_pa - true_pa).abs() < 0.007,
            "expected ~{true_pa:.4}, got {:.4}",
            res.best_pa
        );
    }

    #[test]
    fn pa_nested_08mm_nozzle_wide_bead_and_narrow_low_pa_sweep() {
        let true_pa = 0.023;
        let pas = [0.005, 0.011, 0.017, 0.023, 0.029, 0.035, 0.041];
        let ppm = 20.0;
        let pair_mm = 3.2;
        let fast_mm = 10.0;
        let mut cands = Vec::new();
        for (idx, &k) in pas.iter().enumerate() {
            let mut img = crate::synth::render_pa_nested_hairpin_w(
                480,
                360,
                k,
                true_pa,
                ppm,
                pair_mm,
                fast_mm,
                0.92,
                [8.0, 8.0, 10.0],
                [215.0, 165.0, 55.0],
                -0.6,
                false,
                1200 + idx as u64,
            );
            crate::synth::inject_pei_specular_glints(&mut img, 1250 + idx as u64, 65.0);
            let m = analyze_pa_nested_single(k, "n08.png", &img, pair_mm, fast_mm, false, None);
            assert!(m.valid, "0.8mm nested PA={k} invalid: {:?}", m.reason);
            let est_ppm = m.px_per_mm.unwrap_or(0.0);
            assert!(
                (est_ppm - ppm).abs() / ppm < 0.05,
                "0.8mm nested PA={k} bad px_per_mm={est_ppm:.2}"
            );
            let est_w_mm = m.steady_width_px / est_ppm;
            assert!(
                (est_w_mm - 0.92).abs() < 0.12,
                "0.8mm steady width mismatch: {est_w_mm:.3} mm"
            );
            cands.push(m);
        }
        let res = analyze_pa_sweep(cands);
        assert!(res.ok, "0.8mm nested PA sweep failed: {:?}", res.reason);
        assert!(
            (res.best_pa - true_pa).abs() < 0.004,
            "0.8mm expected ~{true_pa:.4}, got {:.4}",
            res.best_pa
        );
    }

    #[test]
    fn smart_flow_single_frame_decouples_flow_ratio_and_first_layer_z_error_under_offset_shift() {
        let cfg = SmartFlowFrameConfig::for_nozzle_and_prior(0.40, 1.00, 48.5);
        // True filament needs 0.962 flow_ratio AND nozzle is +0.024 mm too high above the PEI bed,
        // plus camera optical scale is 49.4 px/mm and shifted +1.15 mm in X!
        let true_flow = 0.962;
        let true_z_err = 0.024;
        let true_ppm = 49.4;
        let mut img = crate::synth::render_smart_flow_frame(
            1200,
            900,
            &cfg,
            true_flow,
            true_z_err,
            true_ppm,
            1.15,
            [14.0, 14.0, 16.0],
            [218.0, 215.0, 208.0],
            1410,
        );
        crate::synth::inject_pei_specular_glints(&mut img, 1411, 80.0);

        let mut ov = img.clone();
        let res = analyze_flow_smart_frame(&img, &cfg, Some(&mut ov));
        assert!(res.ok, "smart flow frame failed: {:?}", res.reason);
        assert!(
            (res.px_per_mm - true_ppm).abs() < 0.9,
            "px_per_mm={:.3} vs {true_ppm}",
            res.px_per_mm
        );
        assert!(
            (res.best_flow_ratio - true_flow).abs() < 0.022,
            "best_flow_ratio={:.4} vs {true_flow}",
            res.best_flow_ratio
        );
        assert!(
            (res.est_z_error_mm - true_z_err).abs() < 0.012,
            "est_z_error_mm={:.4} vs {true_z_err}",
            res.est_z_error_mm
        );
        // Nozzle was +0.024 mm too high -> recommended Z_ADJUST must be negative (lowering nozzle)!
        assert!(
            res.recommended_z_adjust_mm < -0.008 && res.recommended_z_adjust_mm >= -0.035,
            "unexpected z_adjust={}",
            res.recommended_z_adjust_mm
        );
    }

    #[test]
    fn smart_pa_single_frame_solves_nonlinear_k0_exponent_and_flow_droop_on_glinting_pei() {
        let cfg = SmartPaFrameConfig::for_prior(0.044, 0.70, 2.0, 0.40, Some(22.0), 48.5, false);
        let true_k0 = 0.048;
        let true_n = 0.62;
        let true_beta = 1.6e-4; // ~4.1% slip droop at Q = 16 mm^3/s vs 1.0% at Q = 8 mm^3/s
        let mut img = crate::synth::render_smart_pa_frame(
            1280,
            960,
            &cfg,
            true_k0,
            true_n,
            true_beta,
            49.0,
            [10.0, 10.0, 12.0],
            [225.0, 195.0, 90.0],
            1510,
        );
        crate::synth::inject_pei_specular_glints(&mut img, 1511, 75.0);

        let mut ov = img.clone();
        let res = analyze_pa_smart_frame(&img, &cfg, Some(&mut ov));
        assert!(res.ok, "smart PA frame failed: {:?} pairs={:?}", res.reason, res.pairs);
        assert!(
            (res.best_pa_k0 - true_k0).abs() < 0.006,
            "expected k0~{true_k0:.4}, got {:.4}",
            res.best_pa_k0
        );
        assert!(
            (res.best_pa_exponent - true_n).abs() < 0.10,
            "expected n~{true_n:.3}, got {:.3}",
            res.best_pa_exponent
        );
        assert!(
            res.flow_droop_beta > 5.0e-5 && res.flow_droop_beta < 3.2e-4,
            "expected positive flow_droop_beta~1.6e-4, got {:.7} (ratio={:.4})",
            res.flow_droop_beta,
            res.high_to_mid_width_ratio
        );
    }
}
