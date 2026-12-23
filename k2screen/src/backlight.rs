//! Pure-Rust K2 PWM5 sysfs backlight driver (`/sys/class/backlight/backlight`),
//! dim/sleep idle policy with touch-wake absorption, and `SimBacklight` mock.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

pub const DEFAULT_BACKLIGHT_DIR: &str = "/sys/class/backlight/backlight";
pub const DEFAULT_FB_BLANK_PATH: &str = "/sys/class/graphics/fb0/blank";
pub const K2_PWM5_FLOOR_PCT: u8 = 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BacklightProbeInfo {
    pub path_exists: bool,
    pub brightness_raw: u32,
    pub max_brightness: u32,
    pub brightness_pct: u8,
    pub bl_power: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BacklightState {
    Awake,
    Dimmed,
    Sleeping,
}

/// Hardware / simulated backlight controller abstraction.
pub trait BacklightControl {
    fn get_brightness_pct(&self) -> io::Result<u8>;
    fn set_brightness_pct(&mut self, pct: u8) -> io::Result<()>;
    fn set_power(&mut self, on: bool) -> io::Result<()>;
    fn probe(&self) -> io::Result<BacklightProbeInfo>;
}

/// Linux `/sys/class/backlight/<name>` controller enforcing K2 `PWM5` minimum floor while active,
/// and optionally blanking `/sys/class/graphics/fb0/blank` to gate Allwinner TCON0/DE2 clocks on sleep.
#[derive(Debug, Clone)]
pub struct SysfsBacklight {
    dir: PathBuf,
    floor_pct: u8,
    fb_blank_path: Option<PathBuf>,
    fb_blanked: bool,
}

impl SysfsBacklight {
    pub fn new(dir: impl Into<PathBuf>, floor_pct: u8) -> Self {
        Self {
            dir: dir.into(),
            floor_pct: floor_pct.clamp(1, 90),
            fb_blank_path: None,
            fb_blanked: false,
        }
    }

    /// Attach a framebuffer sysfs blanking control (e.g. `/sys/class/graphics/fb0/blank`)
    /// so sleeping powers down DE2/TCON0 scanout clocks after turning off the LED backlight.
    pub fn with_fb_blank_path(mut self, path: impl Into<PathBuf>) -> Self {
        self.fb_blank_path = Some(path.into());
        self
    }

    pub fn default_k2() -> Self {
        Self::new(DEFAULT_BACKLIGHT_DIR, K2_PWM5_FLOOR_PCT)
            .with_fb_blank_path(DEFAULT_FB_BLANK_PATH)
    }

    fn read_u32(&self, file: &str) -> io::Result<u32> {
        let raw = fs::read_to_string(self.dir.join(file))?;
        raw.trim().parse::<u32>().map_err(|e| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("invalid sysfs integer in {file}: {e}"),
            )
        })
    }

    fn write_u32(&self, file: &str, val: u32) -> io::Result<()> {
        fs::write(self.dir.join(file), format!("{val}\n"))
    }
}

impl BacklightControl for SysfsBacklight {
    fn get_brightness_pct(&self) -> io::Result<u8> {
        let info = self.probe()?;
        Ok(info.brightness_pct)
    }

    fn set_brightness_pct(&mut self, pct: u8) -> io::Result<()> {
        let max_b = self.read_u32("max_brightness")?.max(1);
        let eff_pct = if pct == 0 {
            0
        } else {
            pct.clamp(self.floor_pct, 100)
        };
        let raw = ((u64::from(max_b) * u64::from(eff_pct)) + 50) / 100;
        let clamped_raw = if eff_pct > 0 {
            raw.clamp(1, u64::from(max_b)) as u32
        } else {
            0
        };
        self.write_u32("brightness", clamped_raw)
    }

    fn set_power(&mut self, on: bool) -> io::Result<()> {
        let bl_power_path = self.dir.join("bl_power");
        if on {
            // Unblank display pipeline BEFORE lighting backlight so one clean frame scans out first.
            if let Some(ref fb_blank) = self.fb_blank_path {
                if fb_blank.exists() && fs::write(fb_blank, "0\n").is_ok() {
                    if self.fb_blanked {
                        std::thread::sleep(std::time::Duration::from_millis(25));
                    }
                    self.fb_blanked = false;
                }
            }
            if bl_power_path.exists() {
                // Standard Linux FB_BLANK_UNBLANK = 0
                self.write_u32("bl_power", 0)?;
            }
        } else {
            // Cut backlight FIRST, then blank DE2/TCON0 scanout clocks (best-effort if unsupported).
            if bl_power_path.exists() {
                // Standard Linux FB_BLANK_POWERDOWN = 4
                self.write_u32("bl_power", 4)?;
            }
            self.write_u32("brightness", 0)?;
            if let Some(ref fb_blank) = self.fb_blank_path {
                if fb_blank.exists() && fs::write(fb_blank, "4\n").is_ok() {
                    self.fb_blanked = true;
                }
            }
        }
        Ok(())
    }

    fn probe(&self) -> io::Result<BacklightProbeInfo> {
        if !Path::new(&self.dir).is_dir() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("backlight dir missing: {}", self.dir.display()),
            ));
        }
        let max_brightness = self.read_u32("max_brightness")?.max(1);
        let brightness_raw = self.read_u32("brightness")?;
        let bl_power = self.read_u32("bl_power").unwrap_or(0);
        let brightness_pct = ((u64::from(brightness_raw) * 100 + u64::from(max_brightness) / 2)
            / u64::from(max_brightness))
        .min(100) as u8;
        Ok(BacklightProbeInfo {
            path_exists: true,
            brightness_raw,
            max_brightness,
            brightness_pct,
            bl_power,
        })
    }
}

/// Dim + sleep idle policy matching K2 Plus hardware defaults and absorbing wake touches.
#[derive(Debug, Clone)]
pub struct BacklightPolicy {
    pub active_pct: u8,
    pub dim_pct: u8,
    pub floor_pct: u8,
    pub dim_after_ms: u64,
    pub sleep_after_ms: u64,
    pub sleep_while_printing: bool,
    state: BacklightState,
    last_activity_ms: u64,
}

impl Default for BacklightPolicy {
    fn default() -> Self {
        Self::new(0)
    }
}

impl BacklightPolicy {
    pub fn new(now_ms: u64) -> Self {
        Self {
            active_pct: 80,
            dim_pct: 20,
            floor_pct: K2_PWM5_FLOOR_PCT,
            dim_after_ms: 120_000,
            sleep_after_ms: 300_000,
            sleep_while_printing: true,
            state: BacklightState::Awake,
            last_activity_ms: now_ms,
        }
    }

    pub fn state(&self) -> BacklightState {
        self.state
    }

    /// Record touch activity; returns `true` if screen woke from Dimmed/Sleeping so
    /// callers absorb the wake touch instead of accidentally clicking an underlying widget.
    pub fn on_touch(&mut self, now_ms: u64, ctrl: &mut dyn BacklightControl) -> io::Result<bool> {
        self.wake(now_ms, ctrl)
    }

    /// Wake the panel from Dimmed/Sleeping to active brightness and reset the idle timer.
    /// Returns `true` if the panel actually woke from a dimmed or sleeping state.
    pub fn wake(&mut self, now_ms: u64, ctrl: &mut dyn BacklightControl) -> io::Result<bool> {
        self.last_activity_ms = now_ms;
        match self.state {
            BacklightState::Awake => Ok(false),
            BacklightState::Dimmed => {
                self.state = BacklightState::Awake;
                ctrl.set_brightness_pct(self.active_pct.max(self.floor_pct))?;
                Ok(true)
            }
            BacklightState::Sleeping => {
                self.state = BacklightState::Awake;
                ctrl.set_power(true)?;
                ctrl.set_brightness_pct(self.active_pct.max(self.floor_pct))?;
                Ok(true)
            }
        }
    }

    pub fn tick(
        &mut self,
        now_ms: u64,
        is_printing: bool,
        ctrl: &mut dyn BacklightControl,
    ) -> io::Result<BacklightState> {
        let idle = now_ms.saturating_sub(self.last_activity_ms);
        let allow_sleep = self.sleep_after_ms > 0 && (!is_printing || self.sleep_while_printing);

        if allow_sleep && idle >= self.sleep_after_ms {
            if self.state != BacklightState::Sleeping {
                self.state = BacklightState::Sleeping;
                ctrl.set_power(false)?;
            }
        } else if self.dim_after_ms > 0 && idle >= self.dim_after_ms {
            if self.state == BacklightState::Awake {
                self.state = BacklightState::Dimmed;
                ctrl.set_brightness_pct(self.dim_pct.max(self.floor_pct))?;
            }
        }
        Ok(self.state)
    }

    /// Force immediate screen sleep (Next touch wakes cleanly with absorption).
    pub fn sleep_now(&mut self, ctrl: &mut dyn BacklightControl) -> io::Result<()> {
        if self.state != BacklightState::Sleeping {
            self.state = BacklightState::Sleeping;
            ctrl.set_power(false)?;
        }
        Ok(())
    }
}

/// Deterministic in-memory backlight simulator recording all brightness & power transitions.
#[derive(Debug, Clone)]
pub struct SimBacklight {
    pub brightness_pct: u8,
    pub power_on: bool,
    pub floor_pct: u8,
    pub history: Vec<(u8, bool)>,
}

impl Default for SimBacklight {
    fn default() -> Self {
        Self::new(80, K2_PWM5_FLOOR_PCT)
    }
}

impl SimBacklight {
    pub fn new(initial_pct: u8, floor_pct: u8) -> Self {
        Self {
            brightness_pct: initial_pct,
            power_on: true,
            floor_pct,
            history: vec![(initial_pct, true)],
        }
    }
}

impl BacklightControl for SimBacklight {
    fn get_brightness_pct(&self) -> io::Result<u8> {
        Ok(self.brightness_pct)
    }

    fn set_brightness_pct(&mut self, pct: u8) -> io::Result<()> {
        let eff = if pct == 0 {
            0
        } else {
            pct.clamp(self.floor_pct, 100)
        };
        self.brightness_pct = eff;
        self.history.push((self.brightness_pct, self.power_on));
        Ok(())
    }

    fn set_power(&mut self, on: bool) -> io::Result<()> {
        self.power_on = on;
        if !on {
            self.brightness_pct = 0;
        }
        self.history.push((self.brightness_pct, self.power_on));
        Ok(())
    }

    fn probe(&self) -> io::Result<BacklightProbeInfo> {
        Ok(BacklightProbeInfo {
            path_exists: true,
            brightness_raw: ((u32::from(self.brightness_pct) * 255) + 50) / 100,
            max_brightness: 255,
            brightness_pct: self.brightness_pct,
            bl_power: if self.power_on { 0 } else { 4 },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sysfs_backlight_enforces_floor_and_power_roundtrip() {
        let dir = std::env::temp_dir().join(format!(
            "k2screen-bl-test-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("max_brightness"), "255\n").unwrap();
        fs::write(dir.join("brightness"), "204\n").unwrap();
        fs::write(dir.join("bl_power"), "0\n").unwrap();

        let mut bl = SysfsBacklight::new(&dir, 20);
        let p = bl.probe().unwrap();
        assert_eq!(p.max_brightness, 255);
        assert_eq!(p.brightness_pct, 80);
        assert_eq!(p.bl_power, 0);

        // 5% below PWM5 floor -> clamped to 20% -> raw 51
        bl.set_brightness_pct(5).unwrap();
        assert_eq!(fs::read_to_string(dir.join("brightness")).unwrap().trim(), "51");
        assert_eq!(bl.get_brightness_pct().unwrap(), 20);

        // Zero brightness writes raw 0
        bl.set_brightness_pct(0).unwrap();
        assert_eq!(fs::read_to_string(dir.join("brightness")).unwrap().trim(), "0");

        // Invalid sysfs file returns InvalidData error
        fs::write(dir.join("brightness"), "not-a-number\n").unwrap();
        assert!(bl.probe().is_err());
        fs::write(dir.join("brightness"), "51\n").unwrap();

        // Missing directory probe returns NotFound
        let missing = SysfsBacklight::new(dir.join("missing"), 20);
        assert!(missing.probe().is_err());
        let _ = SysfsBacklight::default_k2();

        // Power off sets bl_power=4 & brightness=0, and blanks fb0 when configured
        let fb_blank = dir.join("fb_blank");
        fs::write(&fb_blank, "0\n").unwrap();
        let mut bl = bl.with_fb_blank_path(&fb_blank);
        bl.set_power(false).unwrap();
        assert_eq!(fs::read_to_string(dir.join("bl_power")).unwrap().trim(), "4");
        assert_eq!(fs::read_to_string(dir.join("brightness")).unwrap().trim(), "0");
        assert_eq!(fs::read_to_string(&fb_blank).unwrap().trim(), "4");

        bl.set_power(true).unwrap();
        bl.set_brightness_pct(80).unwrap();
        assert_eq!(fs::read_to_string(dir.join("bl_power")).unwrap().trim(), "0");
        assert_eq!(fs::read_to_string(dir.join("brightness")).unwrap().trim(), "204");
        assert_eq!(fs::read_to_string(&fb_blank).unwrap().trim(), "0");

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn backlight_policy_dim_sleep_and_touch_wake_absorption() {
        let mut bl = SimBacklight::default();
        let mut pol = BacklightPolicy::new(1000);

        // Awake touch does not absorb event
        assert!(!pol.on_touch(2000, &mut bl).unwrap());
        assert_eq!(pol.tick(121_000, false, &mut bl).unwrap(), BacklightState::Awake);
        assert_eq!(pol.tick(122_000, false, &mut bl).unwrap(), BacklightState::Dimmed);
        assert_eq!(bl.brightness_pct, 20);

        // Sleep suppressed when sleep_while_printing=false
        pol.sleep_while_printing = false;
        assert_eq!(pol.tick(400_000, true, &mut bl).unwrap(), BacklightState::Dimmed);

        // Idle sleep when allowed
        assert_eq!(pol.tick(400_000, false, &mut bl).unwrap(), BacklightState::Sleeping);
        assert!(!bl.power_on);
        assert_eq!(bl.brightness_pct, 0);

        // First touch on dark screen absorbs click and restores 80%
        assert!(pol.on_touch(401_000, &mut bl).unwrap());
        assert_eq!(pol.state(), BacklightState::Awake);
        assert!(bl.power_on);
        assert_eq!(bl.brightness_pct, 80);

        // Next touch immediately passes through
        assert!(!pol.on_touch(401_100, &mut bl).unwrap());

        // Dimmed state touch wakes immediately with absorption & SimBacklight probe/get work
        assert_eq!(pol.tick(522_000, false, &mut bl).unwrap(), BacklightState::Dimmed);
        assert_eq!(bl.get_brightness_pct().unwrap(), 20);
        assert!(pol.on_touch(523_000, &mut bl).unwrap());
        assert_eq!(pol.state(), BacklightState::Awake);
        assert_eq!(bl.get_brightness_pct().unwrap(), 80);

        // Explicit sleep_now & SimBacklight zero/probe
        pol.sleep_now(&mut bl).unwrap();
        assert_eq!(pol.state(), BacklightState::Sleeping);
        let p = bl.probe().unwrap();
        assert_eq!(p.bl_power, 4);
        assert_eq!(p.brightness_pct, 0);
        bl.set_brightness_pct(0).unwrap();
        assert_eq!(bl.brightness_pct, 0);
        let def_pol = BacklightPolicy::default();
        assert_eq!(def_pol.state(), BacklightState::Awake);
    }
}
