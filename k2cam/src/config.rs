use std::fs;
use std::path::Path;

pub const DEFAULT_CFG_PATH: &str = "/mnt/UDISK/printer_data_mainline/config/k2cam.cfg";
pub const DEFAULT_DEVICE_BY_ID: &str = "/dev/v4l/by-id/main-video0";
pub const DEFAULT_DEVICE_FALLBACK: &str = "/dev/video0";
pub const DEFAULT_LISTEN: &str = "127.0.0.1:8080";
pub const DEFAULT_USB_SYSFS_ROOT: &str = "/sys/bus/platform";
pub const K2_CHAMBER_USB0_DEVICE: &str = "4101000.usb";

const ALLOWED_SIZES: &[(u32, u32)] = &[
    (640, 360),
    (640, 480),
    (800, 600),
    (1280, 720),
    (1920, 1080),
];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    pub device: String,
    pub listen: String,
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub max_viewers: usize,
    pub idle_timeout_secs: u64,
    pub power_gate: bool,
    pub usb_sysfs_root: String,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            device: detect_default_device(),
            listen: DEFAULT_LISTEN.to_string(),
            width: 1280,
            height: 720,
            fps: 15,
            max_viewers: 2,
            idle_timeout_secs: 10,
            power_gate: true,
            usb_sysfs_root: DEFAULT_USB_SYSFS_ROOT.to_string(),
        }
    }
}

pub fn detect_default_device() -> String {
    if Path::new(DEFAULT_DEVICE_BY_ID).exists()
        || Path::new(DEFAULT_USB_SYSFS_ROOT)
            .join("devices")
            .join(K2_CHAMBER_USB0_DEVICE)
            .exists()
    {
        DEFAULT_DEVICE_BY_ID.to_string()
    } else {
        DEFAULT_DEVICE_FALLBACK.to_string()
    }
}

fn parse_bool(val: &str) -> Option<bool> {
    match val.trim().to_ascii_lowercase().as_str() {
        "1" | "true" | "yes" | "on" => Some(true),
        "0" | "false" | "no" | "off" => Some(false),
        _ => None,
    }
}

pub fn parse_size(s: &str) -> Option<(u32, u32)> {
    let (w, h) = s.trim().split_once('x')?;
    let w: u32 = w.parse().ok()?;
    let h: u32 = h.parse().ok()?;
    ALLOWED_SIZES.iter().copied().find(|&sz| sz == (w, h))
}

impl Config {
    pub fn apply_cfg_text(&mut self, text: &str) {
        for raw in text.lines() {
            let line = raw.split('#').next().unwrap_or("").trim();
            let Some((k, v)) = line.split_once(':') else {
                continue;
            };
            let key = k.trim().to_ascii_lowercase();
            let val = v.trim();
            match key.as_str() {
                "device" if !val.is_empty() => self.device = val.to_string(),
                "listen" if !val.is_empty() => self.listen = val.to_string(),
                "size" => {
                    if let Some((w, h)) = parse_size(val) {
                        self.width = w;
                        self.height = h;
                    }
                }
                "fps" => {
                    if let Ok(n) = val.parse::<u32>() {
                        self.fps = n.clamp(5, 30);
                    }
                }
                "max_viewers" | "max_streams" => {
                    if let Ok(n) = val.parse::<usize>() {
                        self.max_viewers = n.clamp(1, 4);
                    }
                }
                "idle_timeout" => {
                    if let Ok(n) = val.parse::<u64>() {
                        self.idle_timeout_secs = n.min(3600);
                    }
                }
                "power_gate" => {
                    if let Some(b) = parse_bool(val) {
                        self.power_gate = b;
                    }
                }
                _ => {}
            }
        }
    }

    pub fn from_args(args: &[String]) -> Result<Self, String> {
        let mut cfg_path: Option<String> = None;
        let mut i = 1;
        while i < args.len() {
            if args[i] == "--config" {
                i += 1;
                cfg_path = Some(
                    args.get(i)
                        .ok_or_else(|| "--config requires a path".to_string())?
                        .clone(),
                );
            }
            i += 1;
        }

        let mut cfg = Config::default();
        let path = cfg_path.as_deref().unwrap_or(DEFAULT_CFG_PATH);
        if let Ok(text) = fs::read_to_string(path) {
            cfg.apply_cfg_text(&text);
        }

        // CLI flags override config file values.
        let mut i = 1;
        while i < args.len() {
            let flag = args[i].as_str();
            match flag {
                "--config" => {
                    i += 1;
                }
                "--device" => {
                    i += 1;
                    cfg.device = args
                        .get(i)
                        .ok_or_else(|| "--device requires a value".to_string())?
                        .clone();
                }
                "--listen" => {
                    i += 1;
                    cfg.listen = args
                        .get(i)
                        .ok_or_else(|| "--listen requires host:port".to_string())?
                        .clone();
                }
                "--size" => {
                    i += 1;
                    let s = args
                        .get(i)
                        .ok_or_else(|| "--size requires WxH".to_string())?;
                    if let Some((w, h)) = parse_size(s) {
                        cfg.width = w;
                        cfg.height = h;
                    } else {
                        return Err(format!("unsupported --size {s}"));
                    }
                }
                "--fps" => {
                    i += 1;
                    let n: u32 = args
                        .get(i)
                        .ok_or_else(|| "--fps requires an integer".to_string())?
                        .parse()
                        .map_err(|_| "invalid --fps".to_string())?;
                    cfg.fps = n.clamp(5, 30);
                }
                "--max-viewers" => {
                    i += 1;
                    let n: usize = args
                        .get(i)
                        .ok_or_else(|| "--max-viewers requires an integer".to_string())?
                        .parse()
                        .map_err(|_| "invalid --max-viewers".to_string())?;
                    cfg.max_viewers = n.clamp(1, 4);
                }
                "--idle-timeout" => {
                    i += 1;
                    let n: u64 = args
                        .get(i)
                        .ok_or_else(|| "--idle-timeout requires seconds".to_string())?
                        .parse()
                        .map_err(|_| "invalid --idle-timeout".to_string())?;
                    cfg.idle_timeout_secs = n.min(3600);
                }
                "--power-gate" => {
                    cfg.power_gate = true;
                }
                "--no-power-gate" => {
                    cfg.power_gate = false;
                }
                "--help" | "-h" => {
                    return Err("usage: k2cam [--config PATH] [--device DEV] [--listen HOST:PORT] [--size WxH] [--fps N] [--max-viewers N] [--idle-timeout SECS] [--power-gate|--no-power-gate]".to_string());
                }
                other => return Err(format!("unknown argument: {other}")),
            }
            i += 1;
        }
        Ok(cfg)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_and_clamps_cfg() {
        let mut cfg = Config::default();
        cfg.apply_cfg_text(
            "# comment\n\
             size: 1920x1080  # full hd\n\
             fps: 99\n\
             max_viewers: 0\n\
             idle_timeout: 99999\n\
             unknown: whatever\n",
        );
        assert_eq!((cfg.width, cfg.height), (1920, 1080));
        assert_eq!(cfg.fps, 30);
        assert_eq!(cfg.max_viewers, 1);
        assert_eq!(cfg.idle_timeout_secs, 3600);
    }

    #[test]
    fn default_listen_binds_loopback_only() {
        let cfg = Config::default();
        assert_eq!(cfg.listen, "127.0.0.1:8080");
    }

    #[test]
    fn invalid_size_keeps_default() {
        let mut cfg = Config::default();
        cfg.apply_cfg_text("size: 4096x2160\nfps: nope\n");
        assert_eq!((cfg.width, cfg.height), (1280, 720));
        assert_eq!(cfg.fps, 15);
    }

    #[test]
    fn apply_cfg_text_all_keys_and_parse_size_edges() {
        assert_eq!(parse_size("640x360"), Some((640, 360)));
        assert_eq!(parse_size(" 800x600 "), Some((800, 600)));
        assert_eq!(parse_size("1280"), None);
        assert_eq!(parse_size("axb"), None);
        assert_eq!(parse_size("1280xb"), None);
        assert_eq!(parse_size("100x100"), None);

        let mut cfg = Config::default();
        cfg.apply_cfg_text(
            "no_colon_line\n\
             device: /dev/video9\n\
             device:   \n\
             listen: 0.0.0.0:9090\n\
             listen: \n\
             fps: 1\n\
             max_streams: 99\n\
             idle_timeout: 42\n\
             idle_timeout: bad\n\
             power_gate: false\n",
        );
        assert_eq!(cfg.device, "/dev/video9");
        assert_eq!(cfg.listen, "0.0.0.0:9090");
        assert_eq!(cfg.fps, 5);
        assert_eq!(cfg.max_viewers, 4);
        assert_eq!(cfg.idle_timeout_secs, 42);
        assert!(!cfg.power_gate);
        cfg.apply_cfg_text("power_gate: on\npower_gate: invalid\n");
        assert!(cfg.power_gate);
    }

    #[test]
    fn from_args_loads_config_file_overrides_and_errors() {
        let path = std::env::temp_dir().join(format!("k2cam_cfg_{}.cfg", std::process::id()));
        fs::write(&path, "device: /dev/video2\nlisten: 127.0.0.1:9999\nsize: 640x480\nfps: 10\n").unwrap();
        let p = path.to_str().unwrap();

        let s = |v: &[&str]| v.iter().map(|x| (*x).to_string()).collect::<Vec<_>>();
        let cfg = Config::from_args(&s(&[
            "k2cam", "--config", p, "--device", "/dev/video5", "--listen", "127.0.0.1:7777",
            "--size", "1920x1080", "--fps", "25", "--max-viewers", "3", "--idle-timeout", "120",
            "--no-power-gate",
        ])).unwrap();
        let _ = fs::remove_file(&path);
        assert_eq!(cfg.device, "/dev/video5");
        assert_eq!(cfg.listen, "127.0.0.1:7777");
        assert_eq!((cfg.width, cfg.height), (1920, 1080));
        assert_eq!(cfg.fps, 25);
        assert_eq!(cfg.max_viewers, 3);
        assert_eq!(cfg.idle_timeout_secs, 120);
        assert!(!cfg.power_gate);

        let cfg_on = Config::from_args(&s(&["k2cam", "--no-power-gate", "--power-gate"])).unwrap();
        assert!(cfg_on.power_gate);

        for bad in [
            s(&["k2cam", "--config"]),
            s(&["k2cam", "--device"]),
            s(&["k2cam", "--listen"]),
            s(&["k2cam", "--size"]),
            s(&["k2cam", "--size", "100x100"]),
            s(&["k2cam", "--fps"]),
            s(&["k2cam", "--fps", "x"]),
            s(&["k2cam", "--max-viewers"]),
            s(&["k2cam", "--max-viewers", "x"]),
            s(&["k2cam", "--idle-timeout"]),
            s(&["k2cam", "--idle-timeout", "x"]),
            s(&["k2cam", "--help"]),
            s(&["k2cam", "-h"]),
            s(&["k2cam", "--unknown"]),
        ] {
            assert!(Config::from_args(&bad).is_err(), "expected error for {bad:?}");
        }
    }
}
