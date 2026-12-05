use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

/// Default sysfs value path for the K2 Plus nozzle camera power gate (SoC PF2 = gpio162, active-low).
pub const DEFAULT_GPIO_VALUE: &str = "/sys/class/gpio/gpio162/value";
/// Directory populated by /etc/hotplug.d/usb/60-v4l with `sub-video*` symlinks for the nozzle cam.
pub const DEFAULT_V4L_BY_ID_DIR: &str = "/dev/v4l/by-id";

/// RAII guard for the K2 Plus nozzle camera power GPIO (active-low: "0" = ON, "1" = OFF).
///
/// Unless `keep_on` is explicitly set (e.g. between consecutive shots in a multi-point scan),
/// dropping this guard always powers the camera back off even on errors or early returns.
pub struct NozzleCamPower {
    value_path: PathBuf,
    keep_on: bool,
    powered: bool,
}

impl NozzleCamPower {
    pub fn turn_on<P: AsRef<Path>>(value_path: P, keep_on: bool) -> io::Result<Self> {
        let path = value_path.as_ref().to_path_buf();
        if !path.exists() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("nozzle camera GPIO value path not found: {}", path.display()),
            ));
        }
        fs::write(&path, b"0\n")?;
        Ok(Self {
            value_path: path,
            keep_on,
            powered: true,
        })
    }

    pub fn turn_off_path<P: AsRef<Path>>(value_path: P) -> io::Result<()> {
        fs::write(value_path.as_ref(), b"1\n")
    }

    #[allow(dead_code)]
    pub fn turn_off_now(&mut self) -> io::Result<()> {
        if self.powered {
            fs::write(&self.value_path, b"1\n")?;
            self.powered = false;
        }
        Ok(())
    }
}

impl Drop for NozzleCamPower {
    fn drop(&mut self) {
        if self.powered && !self.keep_on {
            let _ = fs::write(&self.value_path, b"1\n");
            self.powered = false;
        }
    }
}

/// Find the nozzle camera V4L2 symlink (`sub-video*`) inside `by_id_dir`.
pub fn find_sub_camera_in<P: AsRef<Path>>(by_id_dir: P) -> Option<PathBuf> {
    let entries = fs::read_dir(by_id_dir.as_ref()).ok()?;
    let mut matches: Vec<PathBuf> = entries
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .map(|s| s.starts_with("sub-video"))
                .unwrap_or(false)
        })
        .collect();
    matches.sort();
    matches.into_iter().next()
}

/// Poll `by_id_dir` for a `sub-video*` device to enumerate after powering on the nozzle camera.
pub fn wait_for_sub_camera<P: AsRef<Path>>(by_id_dir: P, timeout: Duration) -> io::Result<PathBuf> {
    let deadline = Instant::now() + timeout;
    loop {
        if let Some(dev) = find_sub_camera_in(&by_id_dir) {
            if dev.exists() {
                return Ok(dev);
            }
        }
        if Instant::now() >= deadline {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                format!(
                    "timed out after {} ms waiting for sub-video* in {}",
                    timeout.as_millis(),
                    by_id_dir.as_ref().display()
                ),
            ));
        }
        thread::sleep(Duration::from_millis(100));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let mut p = std::env::temp_dir();
        p.push(format!("k2vision_gpio_test_{}_{}", tag, std::process::id()));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        p
    }

    #[test]
    fn raii_power_guard_drives_low_then_high_on_drop() {
        let dir = temp_dir("raii");
        let val = dir.join("value");
        fs::write(&val, b"1\n").unwrap();

        {
            let _guard = NozzleCamPower::turn_on(&val, false).unwrap();
            assert_eq!(fs::read_to_string(&val).unwrap().trim(), "0");
        }
        assert_eq!(fs::read_to_string(&val).unwrap().trim(), "1");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn keep_on_leaves_gpio_active_until_explicit_off() {
        let dir = temp_dir("keep");
        let val = dir.join("value");
        fs::write(&val, b"1\n").unwrap();

        {
            let _guard = NozzleCamPower::turn_on(&val, true).unwrap();
            assert_eq!(fs::read_to_string(&val).unwrap().trim(), "0");
        }
        assert_eq!(fs::read_to_string(&val).unwrap().trim(), "0");
        NozzleCamPower::turn_off_path(&val).unwrap();
        assert_eq!(fs::read_to_string(&val).unwrap().trim(), "1");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn find_sub_camera_ignores_main_camera_and_picks_lowest_sub() {
        let dir = temp_dir("find");
        fs::write(dir.join("main-video0"), b"").unwrap();
        fs::write(dir.join("sub-video4"), b"").unwrap();
        fs::write(dir.join("sub-video2"), b"").unwrap();

        let found = find_sub_camera_in(&dir).unwrap();
        assert_eq!(found.file_name().unwrap().to_str().unwrap(), "sub-video2");
        let _ = fs::remove_dir_all(&dir);
    }
}
