//! Persistent `k2screen` user settings (`settings.json`) with one-time migration
//! from HelixScreen's existing configuration.

use std::fs;
use std::io;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::backlight::{BacklightPolicy, K2_PWM5_FLOOR_PCT};

pub const DEFAULT_SETTINGS_PATH: &str =
    "/mnt/UDISK/printer_data_mainline/config/k2screen/settings.json";
pub const DEFAULT_HELIX_SETTINGS_PATH: &str =
    "/mnt/UDISK/printer_data_mainline/config/helixscreen/settings.json";

pub const SPOOL_MATERIALS: &[(&str, u16, u32)] = &[
    ("PLA", 220, 0xff0a_84ff),
    ("PETG", 240, 0xffff_9f0a),
    ("ABS", 260, 0xffff_453a),
    ("ASA", 260, 0xfff9_7316),
    ("TPU", 220, 0xffbf_5af2),
    ("PA", 280, 0xff30_d158),
    ("PC", 280, 0xff94_a3b8),
];

pub const NOZZLE_SIZES_MM: &[f32] = &[0.2, 0.4, 0.6, 0.8];

pub fn spool_material_spec(name: &str) -> (&'static str, u16, u32) {
    let up = name.trim().to_ascii_uppercase();
    SPOOL_MATERIALS
        .iter()
        .copied()
        .find(|(m, _, _)| *m == up)
        .unwrap_or(SPOOL_MATERIALS[0])
}

fn default_spool_material() -> String {
    "PLA".to_string()
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScreenSettings {
    pub dark_mode: bool,
    pub brightness_pct: u8,
    pub dim_sec: u32,
    pub dim_brightness_pct: u8,
    pub sleep_sec: u32,
    pub sleep_while_printing: bool,
    pub estop_confirm: bool,
    pub rotation_deg: u16,
    #[serde(default = "default_spool_material")]
    pub spool_material: String,
}

impl Default for ScreenSettings {
    fn default() -> Self {
        Self {
            dark_mode: true,
            brightness_pct: 80,
            dim_sec: 120,
            dim_brightness_pct: 20,
            sleep_sec: 300,
            sleep_while_printing: true,
            estop_confirm: true,
            rotation_deg: 270,
            spool_material: default_spool_material(),
        }
    }
}

#[derive(Debug, Deserialize)]
struct HelixDisplayCompat {
    rotate: Option<u16>,
    dim_sec: Option<u32>,
    dim_brightness: Option<u8>,
    sleep_sec: Option<u32>,
    sleep_while_printing: Option<bool>,
}

#[derive(Debug, Deserialize)]
struct HelixSafetyCompat {
    estop_require_confirmation: Option<bool>,
}

#[derive(Debug, Deserialize)]
struct HelixSettingsCompat {
    dark_mode: Option<bool>,
    brightness: Option<u8>,
    display: Option<HelixDisplayCompat>,
    safety: Option<HelixSafetyCompat>,
}

impl ScreenSettings {
    pub fn clamped(mut self) -> Self {
        self.brightness_pct = self.brightness_pct.clamp(K2_PWM5_FLOOR_PCT, 100);
        self.dim_brightness_pct = self.dim_brightness_pct.clamp(K2_PWM5_FLOOR_PCT, 100);
        self.rotation_deg = match self.rotation_deg % 360 {
            0 => 0,
            90 => 90,
            180 => 180,
            _ => 270,
        };
        self.spool_material = spool_material_spec(&self.spool_material).0.to_string();
        self
    }

    pub fn from_helix_json(raw: &str) -> Result<Self, serde_json::Error> {
        let hx: HelixSettingsCompat = serde_json::from_str(raw)?;
        let mut s = Self::default();
        if let Some(dm) = hx.dark_mode {
            s.dark_mode = dm;
        }
        if let Some(br) = hx.brightness {
            s.brightness_pct = br;
        }
        if let Some(disp) = hx.display {
            if let Some(rot) = disp.rotate {
                s.rotation_deg = rot;
            }
            if let Some(dim) = disp.dim_sec {
                s.dim_sec = dim;
            }
            if let Some(db) = disp.dim_brightness {
                s.dim_brightness_pct = db;
            }
            if let Some(slp) = disp.sleep_sec {
                s.sleep_sec = slp;
            }
            if let Some(swp) = disp.sleep_while_printing {
                s.sleep_while_printing = swp;
            }
        }
        if let Some(safety) = hx.safety {
            if let Some(ec) = safety.estop_require_confirmation {
                s.estop_confirm = ec;
            }
        }
        Ok(s.clamped())
    }

    /// Load `config_path`, or migrate fields from `helix_settings_path` on first launch.
    pub fn load_or_migrate(config_path: &Path, helix_settings_path: &Path) -> Self {
        if let Ok(raw) = fs::read_to_string(config_path) {
            if let Ok(parsed) = serde_json::from_str::<ScreenSettings>(&raw) {
                return parsed.clamped();
            }
        }
        if let Ok(raw) = fs::read_to_string(helix_settings_path) {
            if let Ok(migrated) = Self::from_helix_json(&raw) {
                let _ = migrated.save_atomic(config_path);
                return migrated;
            }
        }
        Self::default()
    }

    /// Atomically persist settings via `.tmp` write + rename.
    pub fn save_atomic(&self, path: &Path) -> io::Result<()> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)?;
            }
        }
        let json = serde_json::to_string_pretty(&self.clone().clamped())
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
        let tmp = path.with_extension("json.tmp");
        fs::write(&tmp, json.as_bytes())?;
        fs::rename(&tmp, path)
    }

    pub fn apply_to_backlight_policy(&self, policy: &mut BacklightPolicy) {
        let clamped = self.clone().clamped();
        policy.active_pct = clamped.brightness_pct;
        policy.dim_pct = clamped.dim_brightness_pct;
        policy.dim_after_ms = u64::from(clamped.dim_sec) * 1000;
        policy.sleep_after_ms = u64::from(clamped.sleep_sec) * 1000;
        policy.sleep_while_printing = clamped.sleep_while_printing;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    #[test]
    fn settings_migrate_from_helix_and_save_atomic() {
        let seed = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("k2screen-settings-{}-{seed}", std::process::id()));
        fs::create_dir_all(&tmp).unwrap();
        let k2_path = tmp.join("k2screen/settings.json");
        let hx_path = tmp.join("helixscreen/settings.json");
        fs::create_dir_all(hx_path.parent().unwrap()).unwrap();

        // Missing both -> defaults
        let def = ScreenSettings::load_or_migrate(&k2_path, &tmp.join("missing_helix.json"));
        assert_eq!(def, ScreenSettings::default());

        // Migrate from HelixScreen settings.json and persist atomically
        fs::write(
            &hx_path,
            r#"{
              "dark_mode": false,
              "brightness": 10,
              "display": {
                "rotate": 270,
                "dim_sec": 60,
                "dim_brightness": 25,
                "sleep_sec": 240,
                "sleep_while_printing": false
              },
              "safety": { "estop_require_confirmation": false }
            }"#,
        )
        .unwrap();

        let migrated = ScreenSettings::load_or_migrate(&k2_path, &hx_path);
        assert!(!migrated.dark_mode);
        assert_eq!(migrated.brightness_pct, K2_PWM5_FLOOR_PCT);
        assert_eq!(migrated.dim_sec, 60);
        assert_eq!(migrated.dim_brightness_pct, 25);
        assert_eq!(migrated.sleep_sec, 240);
        assert!(!migrated.sleep_while_printing);
        assert!(!migrated.estop_confirm);
        assert!(k2_path.is_file());

        // Direct k2screen save overrides HelixScreen file
        let mut updated = migrated.clone();
        updated.dark_mode = true;
        updated.brightness_pct = 95;
        updated.spool_material = "petg".into();
        updated.save_atomic(&k2_path).unwrap();
        let reloaded = ScreenSettings::load_or_migrate(&k2_path, &hx_path);
        assert_eq!(reloaded.brightness_pct, 95);
        assert!(reloaded.dark_mode);
        assert_eq!(reloaded.spool_material, "PETG");
        assert_eq!(spool_material_spec("unknown").0, "PLA");

        let mut policy = BacklightPolicy::new(0);
        reloaded.apply_to_backlight_policy(&mut policy);
        assert_eq!(policy.active_pct, 95);
        assert_eq!(policy.dim_after_ms, 60_000);
        assert_eq!(policy.sleep_after_ms, 240_000);
        assert!(!policy.sleep_while_printing);

        // Corrupt k2screen JSON falls back to HelixScreen migration
        fs::write(&k2_path, "{ not valid json").unwrap();
        let recovered = ScreenSettings::load_or_migrate(&k2_path, &hx_path);
        assert_eq!(recovered.dim_sec, 60);

        // Rotation clamping & all 7 polymer specs
        for (raw, exp) in [(0, 0), (90, 90), (180, 180), (270, 270), (45, 270)] {
            let s = ScreenSettings {
                rotation_deg: raw,
                ..ScreenSettings::default()
            }
            .clamped();
            assert_eq!(s.rotation_deg, exp);
        }
        for (name, temp, _) in SPOOL_MATERIALS {
            assert_eq!(spool_material_spec(&name.to_ascii_lowercase()).0, *name);
            assert_eq!(spool_material_spec(name).1, *temp);
        }
        assert_eq!(NOZZLE_SIZES_MM, &[0.2, 0.4, 0.6, 0.8]);

        let _ = fs::remove_dir_all(&tmp);
    }
}
