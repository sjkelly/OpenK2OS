//! Pure-Rust Linux evdev touchscreen driver (`Goodix GT911`), ABI-safe `RawInputEvent`,
//! LVGL-matching rotation calibration, gesture detector, and deterministic `SimTouch` injector.

use std::collections::VecDeque;
use std::fs::{File, OpenOptions};
use std::io::{self, ErrorKind, Read};
use std::os::fd::AsRawFd;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::fb::Rotation;

pub const DEFAULT_TOUCH_PATH: &str = "/dev/input/event0";

// Linux evdev constants (`linux/input-event-codes.h`)
pub const EV_SYN: u16 = 0x00;
pub const EV_KEY: u16 = 0x01;
pub const EV_ABS: u16 = 0x03;

pub const SYN_REPORT: u16 = 0;
pub const BTN_TOUCH: u16 = 0x14a;

pub const ABS_X: u16 = 0x00;
pub const ABS_Y: u16 = 0x01;
pub const ABS_MT_SLOT: u16 = 0x2f;
pub const ABS_MT_POSITION_X: u16 = 0x35;
pub const ABS_MT_POSITION_Y: u16 = 0x36;
pub const ABS_MT_TRACKING_ID: u16 = 0x39;

const IOC_READ: libc::c_ulong = 2;
const IOC_NRSHIFT: u32 = 0;
const IOC_TYPESHIFT: u32 = 8;
const IOC_SIZESHIFT: u32 = 16;
const IOC_DIRSHIFT: u32 = 30;

const fn ior(ty: u8, nr: u8, size: usize) -> libc::c_ulong {
    (IOC_READ << IOC_DIRSHIFT)
        | ((size as libc::c_ulong) << IOC_SIZESHIFT)
        | ((ty as libc::c_ulong) << IOC_TYPESHIFT)
        | ((nr as libc::c_ulong) << IOC_NRSHIFT)
}

#[inline]
const fn eviocgname(len: usize) -> libc::c_ulong {
    ior(b'E', 0x06, len)
}

#[inline]
const fn eviocgabs(axis: u16) -> libc::c_ulong {
    ior(b'E', 0x40 + (axis as u8), std::mem::size_of::<InputAbsInfo>())
}

/// Kernel `struct input_event` layout using `c_ulong` timeval fields rather than `libc::input_event`.
///
/// On 32-bit ARMv7 musl 1.2+, `libc::time_t` is 64-bit (`sizeof(libc::input_event) == 24`),
/// whereas 32-bit Linux kernels write 16-byte `input_event` records (`2 * sizeof(c_ulong) + 8`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RawInputEvent {
    pub tv_sec: libc::c_ulong,
    pub tv_usec: libc::c_ulong,
    pub type_: u16,
    pub code: u16,
    pub value: i32,
}

const _: () = assert!(
    std::mem::size_of::<RawInputEvent>() == 2 * std::mem::size_of::<libc::c_ulong>() + 8
);

impl RawInputEvent {
    pub fn new(type_: u16, code: u16, value: i32) -> Self {
        Self {
            tv_sec: 0,
            tv_usec: 0,
            type_,
            code,
            value,
        }
    }

    pub fn to_ne_bytes(self) -> Vec<u8> {
        let len = std::mem::size_of::<Self>();
        let mut out = vec![0u8; len];
        unsafe {
            std::ptr::copy_nonoverlapping(
                (&self as *const Self).cast::<u8>(),
                out.as_mut_ptr(),
                len,
            );
        }
        out
    }

    pub fn from_ne_bytes(bytes: &[u8]) -> Option<Self> {
        let sz = std::mem::size_of::<Self>();
        if bytes.len() < sz {
            return None;
        }
        let mut ev = Self::default();
        unsafe {
            std::ptr::copy_nonoverlapping(
                bytes.as_ptr(),
                (&mut ev as *mut Self).cast::<u8>(),
                sz,
            );
        }
        Some(ev)
    }
}

/// Kernel `struct input_absinfo` returned by `EVIOCGABS(axis)`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct InputAbsInfo {
    pub value: i32,
    pub minimum: i32,
    pub maximum: i32,
    pub fuzz: i32,
    pub flat: i32,
    pub resolution: i32,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TouchDeviceInfo {
    pub path: String,
    pub name: String,
    pub abs_x: Option<InputAbsInfo>,
    pub abs_y: Option<InputAbsInfo>,
    pub abs_mt_x: Option<InputAbsInfo>,
    pub abs_mt_y: Option<InputAbsInfo>,
}

/// Touch coordinate calibration mapping raw evdev coordinates to logical screen pixels.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TouchCalibration {
    pub phys_w: i32,
    pub phys_h: i32,
    pub raw_min_x: i32,
    pub raw_max_x: i32,
    pub raw_min_y: i32,
    pub raw_max_y: i32,
    pub swap_axes: bool,
    pub rotation: Rotation,
    pub affine_valid: bool,
    pub affine: [f32; 6],
}

impl Default for TouchCalibration {
    fn default() -> Self {
        Self::for_k2plus(Rotation::Deg270)
    }
}

impl TouchCalibration {
    pub fn for_k2plus(rotation: Rotation) -> Self {
        Self {
            phys_w: 480,
            phys_h: 800,
            raw_min_x: 0,
            raw_max_x: 479,
            raw_min_y: 0,
            raw_max_y: 799,
            swap_axes: false,
            rotation,
            affine_valid: false,
            affine: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        }
    }

    pub fn from_abs_bounds(
        phys_w: u32,
        phys_h: u32,
        rotation: Rotation,
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
    ) -> Self {
        Self {
            phys_w: phys_w.max(1) as i32,
            phys_h: phys_h.max(1) as i32,
            raw_min_x: min_x,
            raw_max_x: if max_x > min_x {
                max_x
            } else {
                phys_w.saturating_sub(1) as i32
            },
            raw_min_y: min_y,
            raw_max_y: if max_y > min_y {
                max_y
            } else {
                phys_h.saturating_sub(1) as i32
            },
            swap_axes: false,
            rotation,
            affine_valid: false,
            affine: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        }
    }

    pub fn map_raw_to_logical(&self, raw_x: i32, raw_y: i32) -> (i32, i32) {
        let (sx, sy) = if self.swap_axes {
            (raw_y, raw_x)
        } else {
            (raw_x, raw_y)
        };
        let mut px = scale_axis(sx, self.raw_min_x, self.raw_max_x, self.phys_w - 1);
        let mut py = scale_axis(sy, self.raw_min_y, self.raw_max_y, self.phys_h - 1);

        if self.affine_valid {
            let [a, b, c, d, e, f] = self.affine;
            let fx = (px as f32) * a + (py as f32) * b + c;
            let fy = (px as f32) * d + (py as f32) * e + f;
            px = (fx.round() as i32).clamp(0, self.phys_w - 1);
            py = (fy.round() as i32).clamp(0, self.phys_h - 1);
        }

        rotate_phys_point_to_logical(px, py, self.phys_w, self.phys_h, self.rotation)
    }
}

#[inline]
fn scale_axis(v: i32, in_min: i32, in_max: i32, out_max: i32) -> i32 {
    if out_max <= 0 {
        return 0;
    }
    let scaled = if in_max != in_min {
        ((v - in_min) as i64 * out_max as i64) / ((in_max - in_min) as i64)
    } else {
        v as i64
    };
    scaled.clamp(0, out_max as i64) as i32
}

/// Exact inverse of [`crate::fb::blit_pixels_rotated`] and match for LVGL `lv_display_rotate_point`.
pub fn rotate_phys_point_to_logical(
    px: i32,
    py: i32,
    phys_w: i32,
    phys_h: i32,
    rotation: Rotation,
) -> (i32, i32) {
    match rotation {
        Rotation::Deg0 => (px, py),
        Rotation::Deg90 => (phys_h - 1 - py, px),
        Rotation::Deg180 => (phys_w - 1 - px, phys_h - 1 - py),
        Rotation::Deg270 => (py, phys_w - 1 - px),
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TouchEvent {
    Down { id: u32, x: i32, y: i32 },
    Move { id: u32, x: i32, y: i32 },
    Up { id: u32, x: i32, y: i32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SwipeDir {
    Left,
    Right,
    Up,
    Down,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TouchGesture {
    Tap { x: i32, y: i32 },
    LongPress { x: i32, y: i32 },
    DragStart { x: i32, y: i32 },
    DragMove { x: i32, y: i32, dx: i32, dy: i32 },
    DragEnd { x: i32, y: i32 },
    Swipe { dir: SwipeDir, start_x: i32, start_y: i32, end_x: i32, end_y: i32 },
}

const MAX_SLOTS: usize = 8;

#[derive(Debug, Clone, Copy, Default)]
struct MtSlotState {
    active: bool,
    was_active: bool,
    dirty: bool,
    raw_x: i32,
    raw_y: i32,
}

/// Stateful Linux evdev parser supporting Multi-Touch Protocol B (`ABS_MT_*`)
/// and single-touch (`BTN_TOUCH` + `ABS_X`/`ABS_Y`) controllers.
#[derive(Debug, Clone, Default)]
pub struct EvdevParser {
    calibration: TouchCalibration,
    current_slot: usize,
    slots: [MtSlotState; MAX_SLOTS],
    saw_mt: bool,
    single_active: bool,
    single_was_active: bool,
    single_dirty: bool,
    single_x: i32,
    single_y: i32,
}

impl EvdevParser {
    pub fn new(calibration: TouchCalibration) -> Self {
        Self {
            calibration,
            current_slot: 0,
            slots: [MtSlotState::default(); MAX_SLOTS],
            saw_mt: false,
            single_active: false,
            single_was_active: false,
            single_dirty: false,
            single_x: 0,
            single_y: 0,
        }
    }

    pub fn calibration(&self) -> &TouchCalibration {
        &self.calibration
    }

    pub fn feed_event(&mut self, ev: RawInputEvent, out: &mut Vec<TouchEvent>) {
        match ev.type_ {
            EV_ABS => match ev.code {
                ABS_MT_SLOT => {
                    self.saw_mt = true;
                    if (ev.value as usize) < MAX_SLOTS && ev.value >= 0 {
                        self.current_slot = ev.value as usize;
                    }
                }
                ABS_MT_TRACKING_ID => {
                    self.saw_mt = true;
                    let slot = &mut self.slots[self.current_slot];
                    if ev.value == -1 {
                        slot.active = false;
                    } else {
                        slot.active = true;
                    }
                    slot.dirty = true;
                }
                ABS_MT_POSITION_X => {
                    self.saw_mt = true;
                    let slot = &mut self.slots[self.current_slot];
                    slot.raw_x = ev.value;
                    slot.dirty = true;
                }
                ABS_MT_POSITION_Y => {
                    self.saw_mt = true;
                    let slot = &mut self.slots[self.current_slot];
                    slot.raw_y = ev.value;
                    slot.dirty = true;
                }
                ABS_X => {
                    self.single_x = ev.value;
                    self.single_dirty = true;
                }
                ABS_Y => {
                    self.single_y = ev.value;
                    self.single_dirty = true;
                }
                _ => {}
            },
            EV_KEY => {
                if ev.code == BTN_TOUCH {
                    self.single_active = ev.value != 0;
                    self.single_dirty = true;
                }
            }
            EV_SYN if ev.code == SYN_REPORT => {
                if self.saw_mt {
                    for (slot_idx, slot) in self.slots.iter_mut().enumerate() {
                        if !slot.dirty {
                            continue;
                        }
                        slot.dirty = false;
                        let (lx, ly) = self.calibration.map_raw_to_logical(slot.raw_x, slot.raw_y);
                        let id = slot_idx as u32;
                        match (slot.was_active, slot.active) {
                            (false, true) => {
                                out.push(TouchEvent::Down { id, x: lx, y: ly });
                            }
                            (true, true) => {
                                out.push(TouchEvent::Move { id, x: lx, y: ly });
                            }
                            (true, false) => {
                                out.push(TouchEvent::Up { id, x: lx, y: ly });
                            }
                            (false, false) => {}
                        }
                        slot.was_active = slot.active;
                    }
                    self.single_dirty = false;
                    self.single_was_active = self.slots.iter().any(|s| s.was_active);
                } else if self.single_dirty {
                    self.single_dirty = false;
                    let (lx, ly) = self
                        .calibration
                        .map_raw_to_logical(self.single_x, self.single_y);
                    match (self.single_was_active, self.single_active) {
                        (false, true) => out.push(TouchEvent::Down { id: 0, x: lx, y: ly }),
                        (true, true) => out.push(TouchEvent::Move { id: 0, x: lx, y: ly }),
                        (true, false) => out.push(TouchEvent::Up { id: 0, x: lx, y: ly }),
                        (false, false) => {}
                    }
                    self.single_was_active = self.single_active;
                }
            }
            _ => {}
        }
    }
}

/// Pure single-pointer gesture detector recognizing Tap, LongPress, Drag, and 4-way Swipe.
#[derive(Debug, Clone)]
pub struct GestureDetector {
    pub long_press_ms: u64,
    pub drag_threshold_px: i32,
    pub swipe_threshold_px: i32,
    active_id: Option<u32>,
    start_x: i32,
    start_y: i32,
    last_x: i32,
    last_y: i32,
    down_ms: u64,
    dragging: bool,
    long_press_fired: bool,
}

impl Default for GestureDetector {
    fn default() -> Self {
        Self {
            long_press_ms: 500,
            drag_threshold_px: 10,
            swipe_threshold_px: 40,
            active_id: None,
            start_x: 0,
            start_y: 0,
            last_x: 0,
            last_y: 0,
            down_ms: 0,
            dragging: false,
            long_press_fired: false,
        }
    }
}

impl GestureDetector {
    pub fn on_event(&mut self, ev: TouchEvent, now_ms: u64) -> Option<TouchGesture> {
        match ev {
            TouchEvent::Down { id, x, y } => {
                if self.active_id.is_some() {
                    return None;
                }
                self.active_id = Some(id);
                self.start_x = x;
                self.start_y = y;
                self.last_x = x;
                self.last_y = y;
                self.down_ms = now_ms;
                self.dragging = false;
                self.long_press_fired = false;
                None
            }
            TouchEvent::Move { id, x, y } => {
                if self.active_id != Some(id) {
                    return None;
                }
                let dx_total = (x - self.start_x).abs();
                let dy_total = (y - self.start_y).abs();
                let step_dx = x - self.last_x;
                let step_dy = y - self.last_y;
                self.last_x = x;
                self.last_y = y;

                if !self.dragging {
                    if dx_total >= self.drag_threshold_px || dy_total >= self.drag_threshold_px {
                        self.dragging = true;
                        return Some(TouchGesture::DragStart { x, y });
                    }
                    None
                } else if step_dx != 0 || step_dy != 0 {
                    Some(TouchGesture::DragMove {
                        x,
                        y,
                        dx: step_dx,
                        dy: step_dy,
                    })
                } else {
                    None
                }
            }
            TouchEvent::Up { id, x, y } => {
                if self.active_id != Some(id) {
                    return None;
                }
                self.active_id = None;
                let dx_total = x - self.start_x;
                let dy_total = y - self.start_y;
                let dist_sq = dx_total * dx_total + dy_total * dy_total;

                if self.dragging {
                    self.dragging = false;
                    if dist_sq >= self.swipe_threshold_px * self.swipe_threshold_px {
                        let dir = if dx_total.abs() >= dy_total.abs() {
                            if dx_total >= 0 {
                                SwipeDir::Right
                            } else {
                                SwipeDir::Left
                            }
                        } else if dy_total >= 0 {
                            SwipeDir::Down
                        } else {
                            SwipeDir::Up
                        };
                        return Some(TouchGesture::Swipe {
                            dir,
                            start_x: self.start_x,
                            start_y: self.start_y,
                            end_x: x,
                            end_y: y,
                        });
                    }
                    return Some(TouchGesture::DragEnd { x, y });
                }

                if self.long_press_fired
                    || now_ms.saturating_sub(self.down_ms) >= self.long_press_ms
                {
                    return Some(TouchGesture::LongPress { x, y });
                }

                Some(TouchGesture::Tap { x, y })
            }
        }
    }

    pub fn is_active(&self) -> bool {
        self.active_id.is_some()
    }

    pub fn tick(&mut self, now_ms: u64) -> Option<TouchGesture> {
        if self.active_id.is_some()
            && !self.dragging
            && !self.long_press_fired
            && now_ms.saturating_sub(self.down_ms) >= self.long_press_ms
        {
            self.long_press_fired = true;
            return Some(TouchGesture::LongPress {
                x: self.last_x,
                y: self.last_y,
            });
        }
        None
    }
}

/// Abstract touch event source implemented by hardware evdev and [`SimTouch`].
pub trait InputSource {
    fn raw_fd(&self) -> Option<std::os::unix::io::RawFd> {
        None
    }
    fn poll_events(&mut self, out: &mut Vec<TouchEvent>) -> io::Result<()>;
}

/// Hardware `/dev/input/event0` Goodix evdev reader + strictly read-only [`EvdevTouch::probe_device`].
pub struct EvdevTouch {
    file: File,
    parser: EvdevParser,
}

impl EvdevTouch {
    pub fn probe_device(path: impl AsRef<Path>) -> io::Result<TouchDeviceInfo> {
        let p = path.as_ref();
        let file = OpenOptions::new().read(true).open(p)?;
        let fd = file.as_raw_fd();
        let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
        if flags >= 0 {
            unsafe {
                let _ = libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
            }
        }

        let mut name_buf = [0u8; 128];
        let name = unsafe {
            let rc = libc::ioctl(
                fd,
                eviocgname(name_buf.len()) as _,
                name_buf.as_mut_ptr(),
            );
            if rc >= 0 {
                let len = name_buf
                    .iter()
                    .position(|&b| b == 0)
                    .unwrap_or((rc as usize).min(name_buf.len()));
                String::from_utf8_lossy(&name_buf[..len]).trim().to_string()
            } else {
                String::new()
            }
        };

        let read_abs = |axis: u16| -> Option<InputAbsInfo> {
            let mut info = InputAbsInfo::default();
            let rc = unsafe { libc::ioctl(fd, eviocgabs(axis) as _, &mut info) };
            if rc >= 0 && info.maximum > info.minimum {
                Some(info)
            } else if rc >= 0 && axis <= ABS_MT_POSITION_Y {
                Some(info)
            } else {
                None
            }
        };

        Ok(TouchDeviceInfo {
            path: p.display().to_string(),
            name,
            abs_x: read_abs(ABS_X),
            abs_y: read_abs(ABS_Y),
            abs_mt_x: read_abs(ABS_MT_POSITION_X),
            abs_mt_y: read_abs(ABS_MT_POSITION_Y),
        })
    }

    pub fn open(
        path: impl AsRef<Path>,
        phys_w: u32,
        phys_h: u32,
        rotation: Rotation,
    ) -> io::Result<Self> {
        let info = Self::probe_device(&path)?;
        let (x_bounds, y_bounds) = if let (Some(mx), Some(my)) = (info.abs_mt_x, info.abs_mt_y) {
            if mx.maximum > mx.minimum && my.maximum > my.minimum {
                (mx, my)
            } else if let (Some(ax), Some(ay)) = (info.abs_x, info.abs_y) {
                (ax, ay)
            } else {
                (mx, my)
            }
        } else if let (Some(ax), Some(ay)) = (info.abs_x, info.abs_y) {
            (ax, ay)
        } else {
            (
                InputAbsInfo {
                    minimum: 0,
                    maximum: phys_w.saturating_sub(1) as i32,
                    ..InputAbsInfo::default()
                },
                InputAbsInfo {
                    minimum: 0,
                    maximum: phys_h.saturating_sub(1) as i32,
                    ..InputAbsInfo::default()
                },
            )
        };

        let cal = TouchCalibration::from_abs_bounds(
            phys_w,
            phys_h,
            rotation,
            x_bounds.minimum,
            x_bounds.maximum,
            y_bounds.minimum,
            y_bounds.maximum,
        );

        let file = OpenOptions::new().read(true).open(path)?;
        let fd = file.as_raw_fd();
        let flags = unsafe { libc::fcntl(fd, libc::F_GETFL) };
        if flags >= 0 {
            unsafe {
                let _ = libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
            }
        }

        Ok(Self {
            file,
            parser: EvdevParser::new(cal),
        })
    }

    pub fn calibration(&self) -> &TouchCalibration {
        self.parser.calibration()
    }
}

impl InputSource for EvdevTouch {
    fn raw_fd(&self) -> Option<std::os::unix::io::RawFd> {
        Some(self.file.as_raw_fd())
    }

    fn poll_events(&mut self, out: &mut Vec<TouchEvent>) -> io::Result<()> {
        let ev_sz = std::mem::size_of::<RawInputEvent>();
        let mut buf = vec![0u8; ev_sz * 32];
        loop {
            match self.file.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    for chunk in buf[..n].chunks_exact(ev_sz) {
                        if let Some(ev) = RawInputEvent::from_ne_bytes(chunk) {
                            self.parser.feed_event(ev, out);
                        }
                    }
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }
}

/// Deterministic scripted touch simulator for automated UI & gesture tests.
#[derive(Debug, Default)]
pub struct SimTouch {
    queue: VecDeque<TouchEvent>,
    parser: EvdevParser,
}

impl SimTouch {
    pub fn new(calibration: TouchCalibration) -> Self {
        Self {
            queue: VecDeque::new(),
            parser: EvdevParser::new(calibration),
        }
    }

    pub fn push_event(&mut self, ev: TouchEvent) {
        self.queue.push_back(ev);
    }

    pub fn push_tap(&mut self, x: i32, y: i32) {
        self.queue.push_back(TouchEvent::Down { id: 0, x, y });
        self.queue.push_back(TouchEvent::Up { id: 0, x, y });
    }

    pub fn push_drag(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, steps: u32) {
        let n = steps.max(1);
        self.queue.push_back(TouchEvent::Down { id: 0, x: x0, y: y0 });
        for i in 1..=n {
            let x = x0 + ((x1 - x0) * i as i32) / n as i32;
            let y = y0 + ((y1 - y0) * i as i32) / n as i32;
            self.queue.push_back(TouchEvent::Move { id: 0, x, y });
        }
        self.queue.push_back(TouchEvent::Up { id: 0, x: x1, y: y1 });
    }

    pub fn push_raw_packets(&mut self, packets: &[RawInputEvent]) {
        let mut parsed = Vec::new();
        for &pkt in packets {
            self.parser.feed_event(pkt, &mut parsed);
        }
        self.queue.extend(parsed);
    }

    pub fn default_k2_sim() -> Self {
        Self::new(TouchCalibration::for_k2plus(Rotation::Deg270))
    }

    pub fn default_path() -> &'static Path {
        Path::new("/dev/input/event0")
    }

    pub fn probe_missing_path_ok(&self) -> PathBuf {
        PathBuf::from("/dev/input/event0")
    }
}

impl InputSource for SimTouch {
    fn poll_events(&mut self, out: &mut Vec<TouchEvent>) -> io::Result<()> {
        while let Some(ev) = self.queue.pop_front() {
            out.push(ev);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fb::blit_pixels_rotated;

    #[test]
    fn touch_rotation_is_exact_inverse_of_fb_blit_across_all_angles() {
        let phys_w = 16i32;
        let phys_h = 24i32;

        for rot in [Rotation::Deg0, Rotation::Deg90, Rotation::Deg180, Rotation::Deg270] {
            let (log_w, log_h) = rot.logical_dimensions(phys_w as u32, phys_h as u32);
            let mut cal = TouchCalibration::from_abs_bounds(
                phys_w as u32,
                phys_h as u32,
                rot,
                0,
                phys_w - 1,
                0,
                phys_h - 1,
            );

            // Probe corners + interior points
            for (lx, ly) in [
                (0, 0),
                (log_w as i32 - 1, 0),
                (0, log_h as i32 - 1),
                (log_w as i32 - 1, log_h as i32 - 1),
                (log_w as i32 / 3, log_h as i32 / 2),
            ] {
                let mut src = vec![0u32; (log_w * log_h) as usize];
                src[(ly as usize) * (log_w as usize) + (lx as usize)] = 0xdead_beef;
                let mut phys = vec![0u32; (phys_w * phys_h) as usize];
                blit_pixels_rotated(
                    &src,
                    log_w as usize,
                    log_h as usize,
                    &mut phys,
                    phys_w as usize,
                    phys_h as usize,
                    phys_w as usize,
                    rot.degrees(),
                    None,
                );
                let idx = phys.iter().position(|&p| p == 0xdead_beef).unwrap();
                let px = (idx % phys_w as usize) as i32;
                let py = (idx / phys_w as usize) as i32;

                let (got_lx, got_ly) = cal.map_raw_to_logical(px, py);
                assert_eq!(
                    (got_lx, got_ly),
                    (lx, ly),
                    "rotation {rot:?} roundtrip failed for logical ({lx},{ly}) -> phys ({px},{py})"
                );
            }

            // Also verify affine calibration identity pass
            cal.affine_valid = true;
            assert_eq!(cal.map_raw_to_logical(0, 0), rotate_phys_point_to_logical(0, 0, phys_w, phys_h, rot));
        }
    }

    #[test]
    fn evdev_mt_protocol_b_and_single_touch_parsing() {
        let mut parser = EvdevParser::new(TouchCalibration::for_k2plus(Rotation::Deg270));
        let mut events = Vec::new();

        // K2 Plus 270°: logical top-left (0, 0) corresponds to raw_x=479, raw_y=0
        let packets = [
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, 0),
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, 42),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_X, 479),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_Y, 0),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            // Move down in logical Y by 100px => raw_x decreases by 100 (to 379), raw_y=120 => lx=120
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_X, 379),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_Y, 120),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            // Finger up
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, -1),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
        ];
        for pkt in packets {
            let bytes = pkt.to_ne_bytes();
            let round = RawInputEvent::from_ne_bytes(&bytes).unwrap();
            parser.feed_event(round, &mut events);
        }

        assert_eq!(
            events,
            vec![
                TouchEvent::Down { id: 0, x: 0, y: 0 },
                TouchEvent::Move { id: 0, x: 120, y: 100 },
                TouchEvent::Up { id: 0, x: 120, y: 100 },
            ]
        );

        // Single-touch fallback
        let mut st_parser = EvdevParser::new(TouchCalibration::for_k2plus(Rotation::Deg0));
        let mut st_events = Vec::new();
        for pkt in [
            RawInputEvent::new(EV_KEY, BTN_TOUCH, 1),
            RawInputEvent::new(EV_ABS, ABS_X, 100),
            RawInputEvent::new(EV_ABS, ABS_Y, 200),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            RawInputEvent::new(EV_KEY, BTN_TOUCH, 0),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
        ] {
            st_parser.feed_event(pkt, &mut st_events);
        }
        assert_eq!(
            st_events,
            vec![
                TouchEvent::Down { id: 0, x: 100, y: 200 },
                TouchEvent::Up { id: 0, x: 100, y: 200 },
            ]
        );
    }

    #[test]
    fn gesture_detector_recognizes_tap_long_press_drag_and_swipes() {
        let mut g = GestureDetector::default();

        // Tap
        assert_eq!(g.on_event(TouchEvent::Down { id: 0, x: 50, y: 50 }, 100), None);
        assert_eq!(
            g.on_event(TouchEvent::Move { id: 0, x: 53, y: 52 }, 150),
            None
        );
        assert_eq!(
            g.on_event(TouchEvent::Up { id: 0, x: 53, y: 52 }, 200),
            Some(TouchGesture::Tap { x: 53, y: 52 })
        );

        // Long press via timer tick
        assert_eq!(g.on_event(TouchEvent::Down { id: 1, x: 80, y: 80 }, 1000), None);
        assert_eq!(g.tick(1200), None);
        assert_eq!(
            g.tick(1500),
            Some(TouchGesture::LongPress { x: 80, y: 80 })
        );
        assert_eq!(
            g.on_event(TouchEvent::Up { id: 1, x: 80, y: 80 }, 1600),
            Some(TouchGesture::LongPress { x: 80, y: 80 })
        );

        // Drag (moved > 10px, < 40px)
        assert_eq!(g.on_event(TouchEvent::Down { id: 2, x: 10, y: 10 }, 2000), None);
        assert_eq!(
            g.on_event(TouchEvent::Move { id: 2, x: 25, y: 10 }, 2020),
            Some(TouchGesture::DragStart { x: 25, y: 10 })
        );
        assert_eq!(
            g.on_event(TouchEvent::Move { id: 2, x: 30, y: 10 }, 2040),
            Some(TouchGesture::DragMove {
                x: 30,
                y: 10,
                dx: 5,
                dy: 0,
            })
        );
        assert_eq!(
            g.on_event(TouchEvent::Up { id: 2, x: 30, y: 10 }, 2060),
            Some(TouchGesture::DragEnd { x: 30, y: 10 })
        );

        // Swipes in 4 directions
        for (x0, y0, x1, y1, expected) in [
            (200, 100, 100, 100, SwipeDir::Left),
            (100, 100, 220, 105, SwipeDir::Right),
            (100, 200, 100, 100, SwipeDir::Up),
            (100, 100, 100, 210, SwipeDir::Down),
        ] {
            let mut sim = SimTouch::default_k2_sim();
            sim.push_drag(x0, y0, x1, y1, 2);
            let mut evs = Vec::new();
            sim.poll_events(&mut evs).unwrap();
            let mut last_gesture = None;
            for (i, ev) in evs.into_iter().enumerate() {
                if let Some(res) = g.on_event(ev, 3000 + (i as u64) * 20) {
                    last_gesture = Some(res);
                }
            }
            assert_eq!(
                last_gesture,
                Some(TouchGesture::Swipe {
                    dir: expected,
                    start_x: x0,
                    start_y: y0,
                    end_x: x1,
                    end_y: y1,
                })
            );
        }

        // Multi-finger secondary contact ignored while active; zero-delta move ignored; short drag ends cleanly
        assert_eq!(g.on_event(TouchEvent::Down { id: 5, x: 50, y: 50 }, 5000), None);
        assert_eq!(g.on_event(TouchEvent::Down { id: 6, x: 100, y: 100 }, 5005), None);
        assert_eq!(g.on_event(TouchEvent::Move { id: 6, x: 120, y: 120 }, 5010), None);
        assert_eq!(g.on_event(TouchEvent::Move { id: 5, x: 65, y: 50 }, 5020), Some(TouchGesture::DragStart { x: 65, y: 50 }));
        assert_eq!(g.on_event(TouchEvent::Move { id: 5, x: 65, y: 50 }, 5030), None);
        assert_eq!(g.on_event(TouchEvent::Up { id: 5, x: 65, y: 50 }, 5040), Some(TouchGesture::DragEnd { x: 65, y: 50 }));

        // SimTouch raw packet injection, tap helper & EvdevTouch probe error path
        let mut sim = SimTouch::default_k2_sim();
        sim.push_tap(30, 40);
        sim.push_event(TouchEvent::Move { id: 0, x: 31, y: 41 });
        sim.push_raw_packets(&[
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, 0),
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, 1),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_X, 479),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_Y, 0),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, -1),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
        ]);
        let mut out = Vec::new();
        sim.poll_events(&mut out).unwrap();
        assert_eq!(out.len(), 5);
        assert_eq!(SimTouch::default_path(), Path::new("/dev/input/event0"));
        assert!(EvdevTouch::probe_device("/nonexistent/event99").is_err());
        assert_eq!(scale_axis(10, 0, 0, 100), 10);
    }

    #[test]
    fn evdev_multi_slot_invalid_slots_and_affine_calibration() {
        let mut cal = TouchCalibration::for_k2plus(Rotation::Deg0);
        cal.affine = [1.0, 0.0, 10.0, 0.0, 1.0, -5.0];
        cal.affine_valid = true;
        // Out-of-bounds affine outputs clamp cleanly to logical 0..479 x 0..799
        assert_eq!(cal.map_raw_to_logical(0, 0), (10, 0));
        assert_eq!(cal.map_raw_to_logical(479, 799), (479, 794));

        let mut parser = EvdevParser::new(TouchCalibration::for_k2plus(Rotation::Deg0));
        assert_eq!(parser.calibration().rotation, Rotation::Deg0);
        let mut out = Vec::new();
        for pkt in [
            // Invalid slot numbers must be ignored safely
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, -2),
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, 99),
            // Two simultaneous slots (0 and 1)
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, 0),
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, 10),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_X, 50),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_Y, 60),
            RawInputEvent::new(EV_ABS, ABS_MT_SLOT, 1),
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, 11),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_X, 200),
            RawInputEvent::new(EV_ABS, ABS_MT_POSITION_Y, 300),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            // Release slot 1 while keeping slot 0
            RawInputEvent::new(EV_ABS, ABS_MT_TRACKING_ID, -1),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
        ] {
            parser.feed_event(pkt, &mut out);
        }
        assert_eq!(
            out,
            vec![
                TouchEvent::Down { id: 0, x: 50, y: 60 },
                TouchEvent::Down { id: 1, x: 200, y: 300 },
                TouchEvent::Up { id: 1, x: 200, y: 300 },
            ]
        );

        // Single-touch move path & short raw byte buffer guard
        let mut st = EvdevParser::new(TouchCalibration::for_k2plus(Rotation::Deg0));
        let mut st_out = Vec::new();
        for pkt in [
            RawInputEvent::new(EV_KEY, BTN_TOUCH, 1),
            RawInputEvent::new(EV_ABS, ABS_X, 40),
            RawInputEvent::new(EV_ABS, ABS_Y, 50),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
            RawInputEvent::new(EV_ABS, ABS_X, 48),
            RawInputEvent::new(EV_ABS, ABS_Y, 58),
            RawInputEvent::new(EV_SYN, SYN_REPORT, 0),
        ] {
            st.feed_event(pkt, &mut st_out);
        }
        assert_eq!(
            st_out,
            vec![
                TouchEvent::Down { id: 0, x: 40, y: 50 },
                TouchEvent::Move { id: 0, x: 48, y: 58 },
            ]
        );
        assert!(RawInputEvent::from_ne_bytes(&[0u8; 4]).is_none());
    }
}
