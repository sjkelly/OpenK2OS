//! Pure-Rust Linux framebuffer (`/dev/fb0`), rotated dirty-rect ARGB8888 blitter,
//! 2D anti-aliased UI primitives, PNG/JPEG/LVGL-LZ4 image codecs, and deterministic
//! headless framebuffer simulator (`SimDisplay`).

use std::fs::{File, OpenOptions};
use std::io::{self, BufReader, BufWriter, ErrorKind};
use std::os::fd::AsRawFd;
use std::path::Path;
use std::ptr;

use serde::{Deserialize, Serialize};
use zune_jpeg::JpegDecoder;

use crate::font_atlas::{FontFace, ATLAS_DATA, FACE_LG, FACE_MD, FACE_SM, FACE_XL};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FontSize {
    Sm,
    Md,
    Lg,
    Xl,
}

impl FontSize {
    #[inline]
    pub const fn from_scale(scale: u32) -> Self {
        match scale {
            0 => Self::Sm,
            1 => Self::Md,
            2 => Self::Lg,
            _ => Self::Xl,
        }
    }

    #[inline]
    pub fn face(self) -> &'static FontFace {
        match self {
            Self::Sm => &FACE_SM,
            Self::Md => &FACE_MD,
            Self::Lg => &FACE_LG,
            Self::Xl => &FACE_XL,
        }
    }
}

pub const DEFAULT_FB_PATH: &str = "/dev/fb0";

const FBIOGET_VSCREENINFO: libc::c_ulong = 0x4600;
const FBIOGET_FSCREENINFO: libc::c_ulong = 0x4602;

const LV_IMAGE_HEADER_MAGIC: u8 = 0x19;
const LV_COLOR_FORMAT_ARGB8888: u8 = 0x10;
const LV_COLOR_FORMAT_XRGB8888: u8 = 0x11;
const LV_IMAGE_FLAGS_COMPRESSED: u16 = 0x0008;
const LV_IMAGE_COMPRESS_NONE: u32 = 0;
const LV_IMAGE_COMPRESS_LZ4: u32 = 2;

/// Display rotation in clockwise logical-to-physical mapping matching LVGL.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Rotation {
    Deg0,
    Deg90,
    Deg180,
    #[default]
    Deg270,
}

impl Rotation {
    pub fn from_degrees(deg: u16) -> Option<Self> {
        match deg % 360 {
            0 => Some(Self::Deg0),
            90 => Some(Self::Deg90),
            180 => Some(Self::Deg180),
            270 => Some(Self::Deg270),
            _ => None,
        }
    }

    pub fn from_degrees_or_270(deg: u16) -> Self {
        Self::from_degrees(deg).unwrap_or(Self::Deg270)
    }

    pub fn degrees(self) -> u16 {
        match self {
            Self::Deg0 => 0,
            Self::Deg90 => 90,
            Self::Deg180 => 180,
            Self::Deg270 => 270,
        }
    }

    pub fn logical_dimensions(self, phys_w: u32, phys_h: u32) -> (u32, u32) {
        match self {
            Self::Deg0 | Self::Deg180 => (phys_w, phys_h),
            Self::Deg90 | Self::Deg270 => (phys_h, phys_w),
        }
    }
}

/// Logical 2D integer rectangle `(x, y, w, h)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub struct Rect {
    pub x: i32,
    pub y: i32,
    pub w: i32,
    pub h: i32,
}

impl Rect {
    pub const fn new(x: i32, y: i32, w: i32, h: i32) -> Self {
        Self { x, y, w, h }
    }

    pub const fn is_empty(self) -> bool {
        self.w <= 0 || self.h <= 0
    }

    pub const fn center(self) -> (i32, i32) {
        (self.x + self.w / 2, self.y + self.h / 2)
    }

    pub const fn contains(self, px: i32, py: i32) -> bool {
        px >= self.x
            && py >= self.y
            && px < self.x.saturating_add(self.w)
            && py < self.y.saturating_add(self.h)
    }

    pub fn union(self, other: Self) -> Self {
        if self.is_empty() {
            return other;
        }
        if other.is_empty() {
            return self;
        }
        let x0 = self.x.min(other.x);
        let y0 = self.y.min(other.y);
        let x1 = self.x.saturating_add(self.w).max(other.x.saturating_add(other.w));
        let y1 = self.y.saturating_add(self.h).max(other.y.saturating_add(other.h));
        Self::new(x0, y0, x1 - x0, y1 - y0)
    }

    pub fn intersect(self, other: Self) -> Self {
        if self.is_empty() || other.is_empty() {
            return Self::default();
        }
        let x0 = self.x.max(other.x);
        let y0 = self.y.max(other.y);
        let x1 = self.x.saturating_add(self.w).min(other.x.saturating_add(other.w));
        let y1 = self.y.saturating_add(self.h).min(other.y.saturating_add(other.h));
        if x1 <= x0 || y1 <= y0 {
            Self::default()
        } else {
            Self::new(x0, y0, x1 - x0, y1 - y0)
        }
    }

    pub fn clamp_u32(self, max_w: u32, max_h: u32) -> Option<(u32, u32, u32, u32)> {
        let clamped = self.intersect(Rect::new(0, 0, max_w as i32, max_h as i32));
        if clamped.is_empty() {
            None
        } else {
            Some((
                clamped.x as u32,
                clamped.y as u32,
                clamped.w as u32,
                clamped.h as u32,
            ))
        }
    }
}

/// Accumulates bounding dirty rectangles for partial framebuffer blits.
#[derive(Debug, Clone, Default)]
pub struct DirtyTracker {
    dirty: Option<Rect>,
}

impl DirtyTracker {
    pub fn mark(&mut self, rect: Rect) {
        if rect.is_empty() {
            return;
        }
        self.dirty = Some(match self.dirty {
            Some(prev) => prev.union(rect),
            None => rect,
        });
    }

    pub fn mark_full(&mut self, width: u32, height: u32) {
        self.mark(Rect::new(0, 0, width as i32, height as i32));
    }

    pub fn is_dirty(&self) -> bool {
        self.dirty.is_some_and(|r| !r.is_empty())
    }

    pub fn take(&mut self) -> Option<Rect> {
        self.dirty.take().filter(|r| !r.is_empty())
    }

    pub fn clear(&mut self) {
        self.dirty = None;
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextAlign {
    Left,
    Center,
    Right,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FbBitfield {
    offset: u32,
    length: u32,
    msb_right: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FbVarScreeninfo {
    xres: u32,
    yres: u32,
    xres_virtual: u32,
    yres_virtual: u32,
    xoffset: u32,
    yoffset: u32,
    bits_per_pixel: u32,
    grayscale: u32,
    red: FbBitfield,
    green: FbBitfield,
    blue: FbBitfield,
    transp: FbBitfield,
    nonstd: u32,
    activate: u32,
    height: u32,
    width: u32,
    accel_flags: u32,
    pixclock: u32,
    left_margin: u32,
    right_margin: u32,
    upper_margin: u32,
    lower_margin: u32,
    hsync_len: u32,
    vsync_len: u32,
    sync: u32,
    vmode: u32,
    rotate: u32,
    colorspace: u32,
    reserved: [u32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct FbFixScreeninfo {
    id: [u8; 16],
    smem_start: libc::c_ulong,
    smem_len: u32,
    fb_type: u32,
    type_aux: u32,
    visual: u32,
    xpanstep: u16,
    ypanstep: u16,
    ywrapstep: u16,
    line_length: u32,
    mmio_start: libc::c_ulong,
    mmio_len: u32,
    accel: u32,
    capabilities: u16,
    reserved: [u16; 2],
}

/// Physical framebuffer metadata returned by [`FbDevice::probe`] and [`FbDevice::open`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FbInfo {
    pub xres: u32,
    pub yres: u32,
    pub line_length: u32,
    pub bits_per_pixel: u32,
    pub smem_len: usize,
}

fn query_fb_info(file: &File) -> io::Result<FbInfo> {
    let fd = file.as_raw_fd();
    let mut vinfo = FbVarScreeninfo::default();
    let mut finfo = FbFixScreeninfo::default();
    unsafe {
        if libc::ioctl(fd, FBIOGET_VSCREENINFO as _, &mut vinfo) < 0 {
            return Err(io::Error::last_os_error());
        }
        if libc::ioctl(fd, FBIOGET_FSCREENINFO as _, &mut finfo) < 0 {
            return Err(io::Error::last_os_error());
        }
    }

    let map_len = finfo.smem_len as usize;
    if map_len == 0 || vinfo.xres == 0 || vinfo.yres == 0 || finfo.line_length == 0 {
        return Err(io::Error::new(
            ErrorKind::InvalidData,
            "invalid framebuffer geometry",
        ));
    }

    Ok(FbInfo {
        xres: vinfo.xres,
        yres: vinfo.yres,
        line_length: finfo.line_length,
        bits_per_pixel: vinfo.bits_per_pixel,
        smem_len: map_len,
    })
}

/// Display target abstraction shared by hardware `/dev/fb0` and headless [`SimDisplay`].
pub trait DisplaySink {
    fn logical_size(&self) -> (u32, u32);
    fn present_rect(&mut self, canvas: &Canvas, rect: Rect) -> io::Result<()>;
    fn present_full(&mut self, canvas: &Canvas) -> io::Result<()>;
    fn clear_argb(&mut self, _argb: u32) -> io::Result<()> {
        Ok(())
    }
}

/// Memory-mapped Linux `/dev/fb0` handle with RAII cleanup.
pub struct FbDevice {
    _file: File,
    info: FbInfo,
    rotation: u16,
    map_ptr: *mut u8,
    map_len: usize,
}

impl FbDevice {
    /// Strictly read-only framebuffer metadata probe (never maps or writes pixels).
    pub fn probe(path: impl AsRef<Path>) -> io::Result<FbInfo> {
        let file = File::open(path)?;
        query_fb_info(&file)
    }

    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        Self::open_with_rotation(path, 270)
    }

    pub fn open_with_rotation(path: impl AsRef<Path>, rotation: u16) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        let info = query_fb_info(&file)?;
        let fd = file.as_raw_fd();

        let map_ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                info.smem_len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        if map_ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }

        Ok(Self {
            _file: file,
            info,
            rotation,
            map_ptr: map_ptr.cast::<u8>(),
            map_len: info.smem_len,
        })
    }

    /// Strictly read-only physical framebuffer capture decoded back into a logical [`Canvas`].
    pub fn capture_canvas(path: impl AsRef<Path>, rotation: Rotation) -> io::Result<Canvas> {
        let file = File::open(path)?;
        let info = query_fb_info(&file)?;
        if info.bits_per_pixel != 32 {
            return Err(io::Error::new(
                ErrorKind::InvalidData,
                format!("unsupported framebuffer bpp {}", info.bits_per_pixel),
            ));
        }
        let fd = file.as_raw_fd();
        let map_ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                info.smem_len,
                libc::PROT_READ,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        if map_ptr == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        struct MmapGuard(*mut u8, usize);
        impl Drop for MmapGuard {
            fn drop(&mut self) {
                unsafe {
                    libc::munmap(self.0.cast::<libc::c_void>(), self.1);
                }
            }
        }
        let _guard = MmapGuard(map_ptr.cast::<u8>(), info.smem_len);
        let src = unsafe {
            std::slice::from_raw_parts(map_ptr.cast::<u32>(), info.smem_len / 4)
        };
        let stride_px = (info.line_length / 4) as usize;
        Ok(unblit_pixels_rotated(
            src,
            info.xres as usize,
            info.yres as usize,
            stride_px,
            rotation,
        ))
    }

    pub fn info(&self) -> FbInfo {
        self.info
    }

    pub fn rotation(&self) -> Rotation {
        Rotation::from_degrees_or_270(self.rotation)
    }

    /// Mutable pixel slice over the mapped framebuffer (`0xAARRGGBB`).
    pub fn as_u32_mut(&mut self) -> &mut [u32] {
        unsafe { std::slice::from_raw_parts_mut(self.map_ptr.cast::<u32>(), self.map_len / 4) }
    }

    /// Fill the visible framebuffer with a solid ARGB8888 color.
    pub fn clear(&mut self, argb: u32) {
        let info = self.info;
        if info.bits_per_pixel != 32 {
            return;
        }
        let stride_px = (info.line_length / 4) as usize;
        let xres = info.xres as usize;
        let yres = info.yres as usize;
        let dst = self.as_u32_mut();
        for y in 0..yres {
            let row_start = y * stride_px;
            let row_end = row_start + xres;
            if row_end <= dst.len() {
                dst[row_start..row_end].fill(argb);
            }
        }
    }

    /// Blit a logical `Canvas` (or dirty rectangle `(x, y, w, h)`) onto `/dev/fb0`.
    pub fn blit_canvas(
        &mut self,
        canvas: &Canvas,
        rotation: u16,
        dirty_rect: Option<(u32, u32, u32, u32)>,
    ) {
        let info = self.info;
        if info.bits_per_pixel != 32 {
            return;
        }
        let dst_stride_px = (info.line_length / 4) as usize;
        let dst_w = info.xres as usize;
        let dst_h = info.yres as usize;
        let dst = self.as_u32_mut();

        blit_pixels_rotated(
            &canvas.pixels,
            canvas.width as usize,
            canvas.height as usize,
            dst,
            dst_w,
            dst_h,
            dst_stride_px,
            rotation,
            dirty_rect,
        );
    }
}

impl DisplaySink for FbDevice {
    fn logical_size(&self) -> (u32, u32) {
        self.rotation()
            .logical_dimensions(self.info.xres, self.info.yres)
    }

    fn present_rect(&mut self, canvas: &Canvas, rect: Rect) -> io::Result<()> {
        if let Some(clamped) = rect.clamp_u32(canvas.width, canvas.height) {
            self.blit_canvas(canvas, self.rotation, Some(clamped));
        }
        Ok(())
    }

    fn present_full(&mut self, canvas: &Canvas) -> io::Result<()> {
        self.blit_canvas(canvas, self.rotation, None);
        Ok(())
    }

    fn clear_argb(&mut self, argb: u32) -> io::Result<()> {
        self.clear(argb);
        Ok(())
    }
}

impl Drop for FbDevice {
    fn drop(&mut self) {
        if !self.map_ptr.is_null() && self.map_len > 0 {
            unsafe {
                libc::munmap(self.map_ptr.cast::<libc::c_void>(), self.map_len);
            }
        }
    }
}

/// Deterministic in-memory framebuffer simulator supporting rotated blits, dirty-rect tracking,
/// FNV-1a frame hashing, and PNG export.
#[derive(Debug, Clone)]
pub struct SimDisplay {
    canvas: Canvas,
    phys_w: usize,
    phys_h: usize,
    phys_pixels: Vec<u32>,
    rotation: Rotation,
    pub present_count: usize,
    pub dirty_rects: Vec<Rect>,
    pub blitted_pixels: u64,
}

impl SimDisplay {
    pub fn new(logical_w: u32, logical_h: u32, rotation: Rotation) -> Self {
        let (phys_w, phys_h) = match rotation {
            Rotation::Deg0 | Rotation::Deg180 => (logical_w as usize, logical_h as usize),
            Rotation::Deg90 | Rotation::Deg270 => (logical_h as usize, logical_w as usize),
        };
        Self {
            canvas: Canvas::new_filled(logical_w, logical_h, 0xff00_0000),
            phys_w,
            phys_h,
            phys_pixels: vec![0xff00_0000; phys_w * phys_h],
            rotation,
            present_count: 0,
            dirty_rects: Vec::new(),
            blitted_pixels: 0,
        }
    }

    pub fn canvas(&self) -> &Canvas {
        &self.canvas
    }

    pub fn phys_pixels(&self) -> &[u32] {
        &self.phys_pixels
    }

    pub fn phys_size(&self) -> (usize, usize) {
        (self.phys_w, self.phys_h)
    }

    /// Deterministic 64-bit FNV-1a hash of the simulated physical framebuffer.
    pub fn frame_hash(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for &px in &self.phys_pixels {
            for b in px.to_le_bytes() {
                h ^= u64::from(b);
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        }
        h
    }

    pub fn save_png(&self, path: impl AsRef<Path>) -> io::Result<()> {
        self.canvas.save_png(path)
    }
}

impl DisplaySink for SimDisplay {
    fn logical_size(&self) -> (u32, u32) {
        (self.canvas.width, self.canvas.height)
    }

    fn present_rect(&mut self, canvas: &Canvas, rect: Rect) -> io::Result<()> {
        let Some((x, y, w, h)) = rect.clamp_u32(self.canvas.width, self.canvas.height) else {
            return Ok(());
        };
        let cw = canvas.width.min(self.canvas.width) as usize;
        let x0 = x as usize;
        let y0 = y as usize;
        let x1 = (x + w).min(canvas.width).min(self.canvas.width) as usize;
        let y1 = (y + h).min(canvas.height).min(self.canvas.height) as usize;
        let lw = self.canvas.width as usize;
        for row in y0..y1 {
            let s_off = row * (canvas.width as usize);
            let d_off = row * lw;
            let end = x1.min(cw);
            if end > x0 {
                self.canvas.pixels[d_off + x0..d_off + end]
                    .copy_from_slice(&canvas.pixels[s_off + x0..s_off + end]);
            }
        }
        blit_pixels_rotated(
            &canvas.pixels,
            canvas.width as usize,
            canvas.height as usize,
            &mut self.phys_pixels,
            self.phys_w,
            self.phys_h,
            self.phys_w,
            self.rotation.degrees(),
            Some((x, y, w, h)),
        );
        self.present_count += 1;
        self.dirty_rects.push(Rect::new(x as i32, y as i32, w as i32, h as i32));
        self.blitted_pixels += u64::from(w) * u64::from(h);
        Ok(())
    }

    fn present_full(&mut self, canvas: &Canvas) -> io::Result<()> {
        self.present_rect(
            canvas,
            Rect::new(0, 0, canvas.width as i32, canvas.height as i32),
        )
    }

    fn clear_argb(&mut self, argb: u32) -> io::Result<()> {
        self.canvas.pixels.fill(argb);
        self.phys_pixels.fill(argb);
        Ok(())
    }
}

/// Software ARGB8888 pixel buffer in logical display orientation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Canvas {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u32>,
}

impl Canvas {
    pub fn new_filled(width: u32, height: u32, argb: u32) -> Self {
        let len = (width as usize).saturating_mul(height as usize);
        Self {
            width,
            height,
            pixels: vec![argb; len],
        }
    }

    #[inline]
    pub fn get_pixel(&self, x: i32, y: i32) -> Option<u32> {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return None;
        }
        Some(self.pixels[(y as usize) * (self.width as usize) + (x as usize)])
    }

    #[inline]
    pub fn set_pixel(&mut self, x: i32, y: i32, argb: u32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        self.pixels[(y as usize) * (self.width as usize) + (x as usize)] = argb;
    }

    #[inline]
    pub fn blend_pixel(&mut self, x: i32, y: i32, argb: u32) {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return;
        }
        let a = (argb >> 24) & 0xff;
        if a == 0 {
            return;
        }
        let idx = (y as usize) * (self.width as usize) + (x as usize);
        if a == 255 {
            self.pixels[idx] = argb;
        } else {
            self.pixels[idx] = alpha_blend(self.pixels[idx], argb, a);
        }
    }

    pub fn fill_rect(&mut self, x: u32, y: u32, w: u32, h: u32, argb: u32) {
        let x0 = x.min(self.width) as usize;
        let y0 = y.min(self.height) as usize;
        let x1 = x.saturating_add(w).min(self.width) as usize;
        let y1 = y.saturating_add(h).min(self.height) as usize;
        let stride = self.width as usize;
        for row in y0..y1 {
            self.pixels[row * stride + x0..row * stride + x1].fill(argb);
        }
    }

    pub fn fill_rect_alpha(&mut self, x: i32, y: i32, w: i32, h: i32, argb: u32) {
        let a = (argb >> 24) & 0xff;
        if a == 0 {
            return;
        }
        let Some((ux, uy, uw, uh)) = Rect::new(x, y, w, h).clamp_u32(self.width, self.height)
        else {
            return;
        };
        if a == 255 {
            self.fill_rect(ux, uy, uw, uh, argb);
            return;
        }
        let stride = self.width as usize;
        for row in uy as usize..(uy + uh) as usize {
            let base = row * stride;
            for col in ux as usize..(ux + uw) as usize {
                self.pixels[base + col] = alpha_blend(self.pixels[base + col], argb, a);
            }
        }
    }

    pub fn fill_rounded_rect(&mut self, rect: Rect, radius: u32, argb: u32) {
        let Some((ux, uy, uw, uh)) = rect.clamp_u32(self.width, self.height) else {
            return;
        };
        let a_base = (argb >> 24) & 0xff;
        if a_base == 0 {
            return;
        }
        let r = (radius as i32).min(rect.w / 2).min(rect.h / 2).max(0);
        if r <= 1 {
            self.fill_rect_alpha(ux as i32, uy as i32, uw as i32, uh as i32, argb);
            return;
        }

        let rf = r as f32;
        let x_left = rect.x + r;
        let x_right = rect.x + rect.w - 1 - r;
        let y_top = rect.y + r;
        let y_bot = rect.y + rect.h - 1 - r;

        // Partition into 3 disjoint interior/strip rectangles + 4 r×r AA corner boxes
        // so semi-transparent colors never double-blend.
        let mid_w = x_right - x_left + 1;
        self.fill_rect_alpha(rect.x, y_top, rect.w, y_bot - y_top + 1, argb);
        if mid_w > 0 {
            self.fill_rect_alpha(x_left, rect.y, mid_w, y_top - rect.y, argb);
            self.fill_rect_alpha(
                x_left,
                y_bot + 1,
                mid_w,
                (rect.y + rect.h) - (y_bot + 1),
                argb,
            );
        }

        let cx_start = ux as i32;
        let cy_start = uy as i32;
        let cx_end = (ux + uw) as i32;
        let cy_end = (uy + uh) as i32;
        let corners = [
            (rect.x, x_left, rect.y, y_top),
            (x_right + 1, rect.x + rect.w, rect.y, y_top),
            (rect.x, x_left, y_bot + 1, rect.y + rect.h),
            (x_right + 1, rect.x + rect.w, y_bot + 1, rect.y + rect.h),
        ];
        for (bx0, bx1, by0, by1) in corners {
            let rx0 = bx0.max(cx_start);
            let rx1 = bx1.min(cx_end);
            let ry0 = by0.max(cy_start);
            let ry1 = by1.min(cy_end);
            for py in ry0..ry1 {
                let dy = if py < y_top {
                    (y_top - py) as f32
                } else {
                    (py - y_bot) as f32
                };
                for px in rx0..rx1 {
                    let dx = if px < x_left {
                        (x_left - px) as f32
                    } else {
                        (px - x_right) as f32
                    };
                    let dist = (dx * dx + dy * dy).sqrt();
                    let cov = (rf + 0.5 - dist).clamp(0.0, 1.0);
                    if cov > 0.0 {
                        let eff_a = ((a_base as f32) * cov).round() as u32;
                        if eff_a > 0 {
                            let px_col = (eff_a << 24) | (argb & 0x00ff_ffff);
                            self.blend_pixel(px, py, px_col);
                        }
                    }
                }
            }
        }
    }

    pub fn stroke_rounded_rect(&mut self, rect: Rect, radius: u32, thickness: u32, argb: u32) {
        if rect.is_empty() || thickness == 0 || ((argb >> 24) & 0xff) == 0 {
            return;
        }
        let t = thickness as i32;
        if t * 2 >= rect.w || t * 2 >= rect.h {
            self.fill_rounded_rect(rect, radius, argb);
            return;
        }
        let Some((ux, uy, uw, uh)) = rect.clamp_u32(self.width, self.height) else {
            return;
        };
        let r = (radius as i32).min(rect.w / 2).min(rect.h / 2).max(0);
        let a_base = (argb >> 24) & 0xff;
        let r_inner = (r - t).max(0) as f32;
        let r_outer = r as f32;

        let ix0 = rect.x + t;
        let iy0 = rect.y + t;
        let ix1 = rect.x + rect.w - t;
        let iy1 = rect.y + rect.h - t;

        let cx_left = rect.x + r;
        let cx_right = rect.x + rect.w - 1 - r;
        let cy_top = rect.y + r;
        let cy_bot = rect.y + rect.h - 1 - r;

        let cx_start = ux as i32;
        let cy_start = uy as i32;
        let cx_end = (ux + uw) as i32;
        let cy_end = (uy + uh) as i32;

        if t <= r {
            let h_mid = cx_right - cx_left + 1;
            let v_mid = cy_bot - cy_top + 1;
            if h_mid > 0 {
                self.fill_rect_alpha(cx_left, rect.y, h_mid, t, argb);
                self.fill_rect_alpha(cx_left, iy1, h_mid, t, argb);
            }
            if v_mid > 0 {
                self.fill_rect_alpha(rect.x, cy_top, t, v_mid, argb);
                self.fill_rect_alpha(ix1, cy_top, t, v_mid, argb);
            }
            let corners = [
                (rect.x, cx_left, rect.y, cy_top),
                (cx_right + 1, rect.x + rect.w, rect.y, cy_top),
                (rect.x, cx_left, cy_bot + 1, rect.y + rect.h),
                (cx_right + 1, rect.x + rect.w, cy_bot + 1, rect.y + rect.h),
            ];
            for (bx0, bx1, by0, by1) in corners {
                let rx0 = bx0.max(cx_start);
                let rx1 = bx1.min(cx_end);
                let ry0 = by0.max(cy_start);
                let ry1 = by1.min(cy_end);
                for py in ry0..ry1 {
                    let dy = if py < cy_top {
                        (cy_top - py) as f32
                    } else {
                        (py - cy_bot) as f32
                    };
                    for px in rx0..rx1 {
                        let dx = if px < cx_left {
                            (cx_left - px) as f32
                        } else {
                            (px - cx_right) as f32
                        };
                        let dist = (dx * dx + dy * dy).sqrt();
                        let outer_cov = (r_outer + 0.5 - dist).clamp(0.0, 1.0);
                        let inner_cov = if r_inner > 0.0 {
                            (dist - (r_inner - 0.5)).clamp(0.0, 1.0)
                        } else if px >= ix0 && px < ix1 && py >= iy0 && py < iy1 {
                            0.0
                        } else {
                            1.0
                        };
                        let cov = outer_cov.min(inner_cov);
                        if cov > 0.0 {
                            let eff_a = ((a_base as f32) * cov).round() as u32;
                            if eff_a > 0 {
                                self.blend_pixel(px, py, (eff_a << 24) | (argb & 0x00ff_ffff));
                            }
                        }
                    }
                }
            }
            return;
        }

        // General path when border thickness exceeds corner radius: skip empty interior [ix0..ix1) on rows [iy0..iy1).
        let x0 = cx_start.max(rect.x);
        let x1 = cx_end.min(rect.x + rect.w);
        let y0 = cy_start.max(rect.y);
        let y1 = cy_end.min(rect.y + rect.h);
        for py in y0..y1 {
            let dy = if py < cy_top {
                (cy_top - py) as f32
            } else if py > cy_bot {
                (py - cy_bot) as f32
            } else {
                0.0
            };
            let spans = if py >= iy0 && py < iy1 {
                [(x0, ix0.min(x1)), (ix1.max(x0), x1)]
            } else {
                [(x0, x1), (0, 0)]
            };
            for (sx0, sx1) in spans {
                for px in sx0..sx1 {
                    let dx = if px < cx_left {
                        (cx_left - px) as f32
                    } else if px > cx_right {
                        (px - cx_right) as f32
                    } else {
                        0.0
                    };
                    let cov = if dx > 0.0 && dy > 0.0 {
                        let dist = (dx * dx + dy * dy).sqrt();
                        (r_outer + 0.5 - dist).clamp(0.0, 1.0)
                    } else {
                        1.0
                    };
                    if cov > 0.0 {
                        let eff_a = ((a_base as f32) * cov).round() as u32;
                        if eff_a > 0 {
                            self.blend_pixel(px, py, (eff_a << 24) | (argb & 0x00ff_ffff));
                        }
                    }
                }
            }
        }
    }

    pub fn draw_hline(&mut self, x: i32, y: i32, len: i32, argb: u32) {
        if len > 0 {
            self.fill_rect_alpha(x, y, len, 1, argb);
        }
    }

    pub fn draw_vline(&mut self, x: i32, y: i32, len: i32, argb: u32) {
        if len > 0 {
            self.fill_rect_alpha(x, y, 1, len, argb);
        }
    }

    pub fn draw_line(&mut self, x0: i32, y0: i32, x1: i32, y1: i32, thickness: u32, argb: u32) {
        let t = thickness.max(1) as i32;
        let dx = (x1 - x0).abs();
        let dy = -(y1 - y0).abs();
        let sx = if x0 < x1 { 1 } else { -1 };
        let sy = if y0 < y1 { 1 } else { -1 };
        let mut err = dx + dy;
        let mut cx = x0;
        let mut cy = y0;
        let half = t / 2;

        loop {
            if t == 1 {
                self.blend_pixel(cx, cy, argb);
            } else {
                self.fill_rect_alpha(cx - half, cy - half, t, t, argb);
            }
            if cx == x1 && cy == y1 {
                break;
            }
            let e2 = 2 * err;
            if e2 >= dy {
                if cx == x1 {
                    break;
                }
                err += dy;
                cx += sx;
            }
            if e2 <= dx {
                if cy == y1 {
                    break;
                }
                err += dx;
                cy += sy;
            }
        }
    }

    pub fn draw_circle_filled(&mut self, cx: i32, cy: i32, radius: i32, argb: u32) {
        if radius <= 0 {
            return;
        }
        let a_base = (argb >> 24) & 0xff;
        if a_base == 0 {
            return;
        }
        let rf = radius as f32;
        let x0 = (cx - radius - 1).max(0);
        let y0 = (cy - radius - 1).max(0);
        let x1 = (cx + radius + 1).min(self.width as i32 - 1);
        let y1 = (cy + radius + 1).min(self.height as i32 - 1);

        for py in y0..=y1 {
            let dy = (py - cy) as f32;
            for px in x0..=x1 {
                let dx = (px - cx) as f32;
                let dist = (dx * dx + dy * dy).sqrt();
                let cov = (rf + 0.5 - dist).clamp(0.0, 1.0);
                if cov > 0.0 {
                    let eff_a = ((a_base as f32) * cov).round() as u32;
                    if eff_a > 0 {
                        self.blend_pixel(px, py, (eff_a << 24) | (argb & 0x00ff_ffff));
                    }
                }
            }
        }
    }

    /// Draw a smooth circular ring arc centered at `(cx, cy)`.
    /// Angles start at 12 o'clock (`0.0°`) and increase clockwise.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_ring_arc(
        &mut self,
        cx: i32,
        cy: i32,
        r_outer: f32,
        r_inner: f32,
        start_deg: f32,
        sweep_deg: f32,
        argb: u32,
    ) {
        let a_base = (argb >> 24) & 0xff;
        if a_base == 0 || r_outer <= r_inner || sweep_deg <= 0.0 {
            return;
        }
        let full_circle = sweep_deg >= 359.99;
        let start_norm = start_deg.rem_euclid(360.0);
        let sweep_clamped = sweep_deg.clamp(0.0, 360.0);

        let bound = r_outer.ceil() as i32 + 1;
        let x0 = (cx - bound).max(0);
        let y0 = (cy - bound).max(0);
        let x1 = (cx + bound).min(self.width as i32 - 1);
        let y1 = (cy + bound).min(self.height as i32 - 1);
        let r_in_min = (r_inner - 0.75).max(0.0);
        let r_in_min_sq = r_in_min * r_in_min;
        let r_out_max = r_outer + 0.75;
        let r_out_max_sq = r_out_max * r_out_max;

        for py in y0..=y1 {
            let dy = (py - cy) as f32;
            for px in x0..=x1 {
                let dx = (px - cx) as f32;
                let dist2 = dx * dx + dy * dy;
                if dist2 < r_in_min_sq || dist2 > r_out_max_sq {
                    continue;
                }
                let r = dist2.sqrt();
                if r < r_inner - 0.75 || r > r_outer + 0.75 {
                    continue;
                }
                let radial_cov = ((r_outer + 0.5 - r).min(r - (r_inner - 0.5))).clamp(0.0, 1.0);
                if radial_cov <= 0.0 {
                    continue;
                }
                if !full_circle {
                    // Angle clockwise from 12 o'clock (0° = negative Y)
                    let deg = dx.atan2(-dy).to_degrees().rem_euclid(360.0);
                    let rel = (deg - start_norm).rem_euclid(360.0);
                    if rel > sweep_clamped {
                        continue;
                    }
                }
                let eff_a = ((a_base as f32) * radial_cov).round() as u32;
                if eff_a > 0 {
                    self.blend_pixel(px, py, (eff_a << 24) | (argb & 0x00ff_ffff));
                }
            }
        }
    }

    pub fn draw_progress_bar(
        &mut self,
        rect: Rect,
        radius: u32,
        frac: f32,
        bg_argb: u32,
        fill_argb: u32,
    ) {
        self.fill_rounded_rect(rect, radius, bg_argb);
        let f = if frac.is_finite() {
            frac.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let fill_w = ((rect.w as f32) * f).round() as i32;
        if fill_w > 0 {
            self.fill_rounded_rect(Rect::new(rect.x, rect.y, fill_w, rect.h), radius, fill_argb);
        }
    }

    /// Alpha-blend an ARGB foreground `src` onto `self` centered at `(cx, cy)`.
    pub fn blend_centered(&mut self, src: &Canvas, cx: i32, cy: i32) {
        let start_x = cx - (src.width as i32) / 2;
        let start_y = cy - (src.height as i32) / 2;
        for sy in 0..src.height as i32 {
            let dy = start_y + sy;
            if dy < 0 || dy >= self.height as i32 {
                continue;
            }
            for sx in 0..src.width as i32 {
                let dx = start_x + sx;
                if dx < 0 || dx >= self.width as i32 {
                    continue;
                }
                let sp = src.pixels[(sy as usize) * (src.width as usize) + (sx as usize)];
                let a = (sp >> 24) & 0xff;
                if a == 0 {
                    continue;
                }
                let dst_idx = (dy as usize) * (self.width as usize) + (dx as usize);
                if a == 255 {
                    self.pixels[dst_idx] = sp;
                } else {
                    self.pixels[dst_idx] = alpha_blend(self.pixels[dst_idx], sp, a);
                }
            }
        }
    }

    /// Scale and alpha-blend `src` into `dst_rect` using bilinear sampling.
    pub fn blit_rgba_scaled(&mut self, dst_rect: Rect, src: &Canvas) {
        if src.width == 0 || src.height == 0 || dst_rect.is_empty() {
            return;
        }
        let Some((ux, uy, uw, uh)) = dst_rect.clamp_u32(self.width, self.height) else {
            return;
        };
        let sw = src.width as usize;
        let sh = src.height as usize;

        for py in uy as i32..(uy + uh) as i32 {
            let v = ((py - dst_rect.y) as f32 + 0.5) * (sh as f32) / (dst_rect.h as f32) - 0.5;
            let v_clamped = v.clamp(0.0, (sh - 1) as f32);
            let y0 = v_clamped.floor() as usize;
            let y1 = (y0 + 1).min(sh - 1);
            let fy = v_clamped - (y0 as f32);

            for px in ux as i32..(ux + uw) as i32 {
                let u =
                    ((px - dst_rect.x) as f32 + 0.5) * (sw as f32) / (dst_rect.w as f32) - 0.5;
                let u_clamped = u.clamp(0.0, (sw - 1) as f32);
                let x0 = u_clamped.floor() as usize;
                let x1 = (x0 + 1).min(sw - 1);
                let fx = u_clamped - (x0 as f32);

                let c00 = src.pixels[y0 * sw + x0];
                let c10 = src.pixels[y0 * sw + x1];
                let c01 = src.pixels[y1 * sw + x0];
                let c11 = src.pixels[y1 * sw + x1];
                let sampled = bilerp_argb(c00, c10, c01, c11, fx, fy);
                self.blend_pixel(px, py, sampled);
            }
        }
    }

    pub fn measure_text(text: &str, scale: u32) -> (u32, u32) {
        Self::measure_text_sized(text, FontSize::from_scale(scale.max(1)))
    }

    pub fn measure_text_sized(text: &str, size: FontSize) -> (u32, u32) {
        if text.is_empty() {
            return (0, 0);
        }
        let face = size.face();
        let fallback = face.glyph('?');
        let mut w = 0u32;
        for ch in text.chars() {
            if let Some(g) = face.glyph(ch).or(fallback) {
                w += u32::from(g.advance);
            }
        }
        (w, u32::from(face.line_height))
    }

    pub fn draw_text(&mut self, x: i32, y: i32, scale: u32, argb: u32, text: &str) {
        self.draw_text_sized(x, y, FontSize::from_scale(scale.max(1)), argb, text);
    }

    pub fn draw_text_sized(&mut self, x: i32, y: i32, size: FontSize, argb: u32, text: &str) {
        let a_base = (argb >> 24) & 0xff;
        if a_base == 0 || text.is_empty() {
            return;
        }
        let face = size.face();
        let fallback = face.glyph('?');
        let baseline_y = y + i32::from(face.ascent);
        let stride = self.width as usize;
        let cw = self.width as i32;
        let ch_lim = self.height as i32;
        let mut pen_x = x;

        for ch in text.chars() {
            let Some(g) = face.glyph(ch).or(fallback) else {
                continue;
            };
            let gw = i32::from(g.width);
            let gh = i32::from(g.height);
            if gw > 0 && gh > 0 {
                let gx0 = pen_x + i32::from(g.x_off);
                let gy0 = baseline_y + i32::from(g.y_off);
                let gx1 = gx0 + gw;
                let gy1 = gy0 + gh;
                if gx1 > 0 && gy1 > 0 && gx0 < cw && gy0 < ch_lim {
                    let off = g.offset as usize;
                    let row_start = (0 - gy0).max(0);
                    let row_end = (ch_lim - gy0).min(gh);
                    let col_start = (0 - gx0).max(0);
                    let col_end = (cw - gx0).min(gw);
                    for r in row_start..row_end {
                        let py = (gy0 + r) as usize;
                        let dst_row = py * stride;
                        let src_row_pix = (r as usize) * (gw as usize);
                        for c in col_start..col_end {
                            let pidx = src_row_pix + (c as usize);
                            let byte = ATLAS_DATA[off + (pidx >> 1)];
                            let cov = if (pidx & 1) == 0 { byte >> 4 } else { byte & 0x0f };
                            if cov == 0 {
                                continue;
                            }
                            let eff_a = if cov == 15 {
                                a_base
                            } else {
                                (a_base * u32::from(cov) * 17 + 127) / 255
                            };
                            if eff_a == 0 {
                                continue;
                            }
                            let idx = dst_row + ((gx0 + c) as usize);
                            if eff_a == 255 {
                                self.pixels[idx] = argb;
                            } else {
                                self.pixels[idx] = alpha_blend(self.pixels[idx], argb, eff_a);
                            }
                        }
                    }
                }
            }
            pen_x += i32::from(g.advance);
        }
    }

    pub fn draw_text_ellipsis(
        &mut self,
        rect: Rect,
        scale: u32,
        argb: u32,
        align: TextAlign,
        text: &str,
    ) {
        self.draw_text_ellipsis_sized(rect, FontSize::from_scale(scale.max(1)), argb, align, text);
    }

    pub fn draw_text_ellipsis_sized(
        &mut self,
        rect: Rect,
        size: FontSize,
        argb: u32,
        align: TextAlign,
        text: &str,
    ) {
        let padded = Rect::new(rect.x + 2, rect.y, (rect.w - 4).max(0), rect.h);
        self.draw_text_clipped_sized(padded, size, argb, align, text);
    }

    /// Aspect-preserving bilinear scale and center of `src` inside `dst`.
    pub fn blit_fit(&mut self, src: &Canvas, dst: Rect) {
        if src.width == 0 || src.height == 0 || dst.w <= 0 || dst.h <= 0 {
            return;
        }
        let scale = (dst.w as f32 / src.width as f32).min(dst.h as f32 / src.height as f32);
        let fit_w = ((src.width as f32 * scale).round() as i32)
            .max(1)
            .min(dst.w);
        let fit_h = ((src.height as f32 * scale).round() as i32)
            .max(1)
            .min(dst.h);
        let dx = dst.x + (dst.w - fit_w) / 2;
        let dy = dst.y + (dst.h - fit_h) / 2;
        self.blit_rgba_scaled(Rect::new(dx, dy, fit_w, fit_h), src);
    }

    /// Compute the minimal bounding rectangle of pixels differing between `self` and `prev`.
    pub fn diff_bounds(&self, prev: &Canvas) -> Option<Rect> {
        if self.width != prev.width || self.height != prev.height {
            return Some(Rect::new(0, 0, self.width as i32, self.height as i32));
        }
        let w = self.width as usize;
        let h = self.height as usize;
        let mut min_x = w;
        let mut max_x = 0usize;
        let mut min_y = h;
        let mut max_y = 0usize;
        for y in 0..h {
            let row_off = y * w;
            let row_a = &self.pixels[row_off..row_off + w];
            let row_b = &prev.pixels[row_off..row_off + w];
            if row_a == row_b {
                continue;
            }
            if y < min_y {
                min_y = y;
            }
            max_y = y;
            for x in 0..w {
                if row_a[x] != row_b[x] {
                    if x < min_x {
                        min_x = x;
                    }
                    if x > max_x {
                        max_x = x;
                    }
                }
            }
        }
        if min_y > max_y || min_x > max_x {
            None
        } else {
            Some(Rect::new(
                min_x as i32,
                min_y as i32,
                (max_x - min_x + 1) as i32,
                (max_y - min_y + 1) as i32,
            ))
        }
    }

    pub fn draw_text_clipped(
        &mut self,
        rect: Rect,
        scale: u32,
        argb: u32,
        align: TextAlign,
        text: &str,
    ) {
        self.draw_text_clipped_sized(rect, FontSize::from_scale(scale.max(1)), argb, align, text);
    }

    pub fn draw_text_clipped_sized(
        &mut self,
        rect: Rect,
        size: FontSize,
        argb: u32,
        align: TextAlign,
        text: &str,
    ) {
        if rect.is_empty() || text.is_empty() {
            return;
        }
        let max_w = rect.w.max(0) as u32;
        if max_w == 0 {
            return;
        }
        let line_h = i32::from(size.face().line_height);
        let (full_w, _) = Self::measure_text_sized(text, size);
        let display: String = if full_w <= max_w {
            text.to_string()
        } else {
            let (ell_w, _) = Self::measure_text_sized("...", size);
            if ell_w > max_w {
                let mut dots = String::new();
                for _ in 0..3 {
                    dots.push('.');
                    if Self::measure_text_sized(&dots, size).0 > max_w {
                        dots.pop();
                        break;
                    }
                }
                dots
            } else {
                let budget = max_w - ell_w;
                let mut prefix = String::new();
                for ch in text.chars() {
                    prefix.push(ch);
                    if Self::measure_text_sized(&prefix, size).0 > budget {
                        prefix.pop();
                        break;
                    }
                }
                prefix.push_str("...");
                prefix
            }
        };
        if display.is_empty() {
            return;
        }
        let (tw, _) = Self::measure_text_sized(&display, size);
        let x = match align {
            TextAlign::Left => rect.x,
            TextAlign::Center => rect.x + (rect.w - tw as i32) / 2,
            TextAlign::Right => rect.x + rect.w - tw as i32,
        };
        let y = rect.y + (rect.h - line_h) / 2;
        self.draw_text_sized(x, y, size, argb, &display);
    }

    pub fn draw_text_wrapped(
        &mut self,
        rect: Rect,
        scale: u32,
        argb: u32,
        align: TextAlign,
        max_lines: usize,
        text: &str,
    ) {
        self.draw_text_wrapped_sized(
            rect,
            FontSize::from_scale(scale.max(1)),
            argb,
            align,
            max_lines,
            text,
        );
    }

    pub fn draw_text_wrapped_sized(
        &mut self,
        rect: Rect,
        size: FontSize,
        argb: u32,
        align: TextAlign,
        max_lines: usize,
        text: &str,
    ) {
        if rect.is_empty() || max_lines == 0 {
            return;
        }
        let lh = i32::from(size.face().line_height);
        let line_step = lh + 2;
        let inner_w = (rect.w - 4).max(0) as u32;
        if inner_w < 8 {
            return;
        }
        let max_fit_lines = ((rect.h + 2) / line_step).max(1) as usize;
        let limit = max_lines.min(max_fit_lines);

        let mut lines: Vec<String> = Vec::new();
        let mut truncated = false;
        'outer: for para in text.split('\n') {
            if para.trim().is_empty() {
                if lines.len() >= limit {
                    truncated = true;
                    break;
                }
                lines.push(String::new());
                continue;
            }
            let mut cur = String::new();
            for word in para.split_whitespace() {
                let candidate = if cur.is_empty() {
                    word.to_string()
                } else {
                    format!("{cur} {word}")
                };
                if Self::measure_text_sized(&candidate, size).0 <= inner_w {
                    cur = candidate;
                    continue;
                }
                if !cur.is_empty() {
                    if lines.len() >= limit {
                        truncated = true;
                        break 'outer;
                    }
                    lines.push(std::mem::take(&mut cur));
                }
                if Self::measure_text_sized(word, size).0 <= inner_w {
                    cur.push_str(word);
                } else {
                    let mut chunk = String::new();
                    for ch in word.chars() {
                        chunk.push(ch);
                        if Self::measure_text_sized(&chunk, size).0 > inner_w {
                            chunk.pop();
                            if chunk.is_empty() {
                                chunk.push(ch);
                            } else {
                                if lines.len() >= limit {
                                    truncated = true;
                                    break 'outer;
                                }
                                lines.push(std::mem::take(&mut chunk));
                                chunk.push(ch);
                            }
                        }
                    }
                    cur = chunk;
                }
            }
            if !cur.is_empty() {
                if lines.len() >= limit {
                    truncated = true;
                    break;
                }
                lines.push(cur);
            }
        }

        if lines.is_empty() {
            return;
        }
        if truncated {
            if let Some(last) = lines.last_mut() {
                let (ell_w, _) = Self::measure_text_sized("...", size);
                let budget = inner_w.saturating_sub(ell_w);
                while !last.is_empty() && Self::measure_text_sized(last, size).0 > budget {
                    last.pop();
                }
                last.push_str("...");
            }
        }

        let total_h = (lines.len() as i32 - 1) * line_step + lh;
        let start_y = rect.y + ((rect.h - total_h) / 2).max(0);
        for (li, line) in lines.iter().enumerate() {
            let (tw, _) = Self::measure_text_sized(line, size);
            let x = match align {
                TextAlign::Left => rect.x + 2,
                TextAlign::Center => rect.x + (rect.w - tw as i32) / 2,
                TextAlign::Right => rect.x + rect.w - 2 - tw as i32,
            };
            let y = start_y + (li as i32) * line_step;
            self.draw_text_sized(x, y, size, argb, line);
        }
    }

    /// Draw horizontally centered anti-aliased text with optional pill background.
    pub fn draw_text_centered(
        &mut self,
        center_y: u32,
        scale: u32,
        fg_argb: u32,
        bg_argb: Option<u32>,
        text: &str,
    ) {
        self.draw_text_centered_sized(
            center_y,
            FontSize::from_scale(scale.max(1)),
            fg_argb,
            bg_argb,
            text,
        );
    }

    pub fn draw_text_centered_sized(
        &mut self,
        center_y: u32,
        size: FontSize,
        fg_argb: u32,
        bg_argb: Option<u32>,
        text: &str,
    ) {
        if text.is_empty() {
            return;
        }
        let (text_w, line_h) = Self::measure_text_sized(text, size);
        let start_x = self.width.saturating_sub(text_w) / 2;
        let start_y = center_y.saturating_sub(line_h / 2);

        if let Some(bg) = bg_argb {
            let pad_x = 12;
            let pad_y = 5;
            let rx = start_x.saturating_sub(pad_x);
            let ry = start_y.saturating_sub(pad_y);
            let rw = text_w + pad_x * 2;
            let rh = line_h + pad_y * 2;
            self.fill_rounded_rect(Rect::new(rx as i32, ry as i32, rw as i32, rh as i32), 8, bg);
        }

        self.draw_text_sized(start_x as i32, start_y as i32, size, fg_argb, text);
    }

    /// Encode this logical `Canvas` as an 8-bit RGBA PNG byte buffer.
    pub fn encode_png(&self) -> Result<Vec<u8>, String> {
        let mut rgba = Vec::with_capacity(self.pixels.len() * 4);
        for &px in &self.pixels {
            let a = ((px >> 24) & 0xff) as u8;
            let r = ((px >> 16) & 0xff) as u8;
            let g = ((px >> 8) & 0xff) as u8;
            let b = (px & 0xff) as u8;
            rgba.extend_from_slice(&[r, g, b, a]);
        }
        let mut out = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut out, self.width, self.height);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            let mut writer = enc.write_header().map_err(|e| e.to_string())?;
            writer.write_image_data(&rgba).map_err(|e| e.to_string())?;
        }
        Ok(out)
    }

    pub fn save_png(&self, path: impl AsRef<Path>) -> io::Result<()> {
        let bytes = self
            .encode_png()
            .map_err(|e| io::Error::new(ErrorKind::Other, e))?;
        if let Some(parent) = path.as_ref().parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        let f = File::create(path)?;
        let mut bw = BufWriter::new(f);
        io::Write::write_all(&mut bw, &bytes)?;
        io::Write::flush(&mut bw)
    }
}

#[inline]
fn alpha_blend(dst: u32, src: u32, a: u32) -> u32 {
    let inv = 255 - a;
    let r = ((((src >> 16) & 0xff) * a + ((dst >> 16) & 0xff) * inv) / 255) & 0xff;
    let g = ((((src >> 8) & 0xff) * a + ((dst >> 8) & 0xff) * inv) / 255) & 0xff;
    let b = (((src & 0xff) * a + (dst & 0xff) * inv) / 255) & 0xff;
    0xff00_0000 | (r << 16) | (g << 8) | b
}

#[inline]
fn bilerp_argb(c00: u32, c10: u32, c01: u32, c11: u32, fx: f32, fy: f32) -> u32 {
    let w00 = (1.0 - fx) * (1.0 - fy);
    let w10 = fx * (1.0 - fy);
    let w01 = (1.0 - fx) * fy;
    let w11 = fx * fy;
    let ch = |shift: u32| -> u32 {
        let v = (((c00 >> shift) & 0xff) as f32) * w00
            + (((c10 >> shift) & 0xff) as f32) * w10
            + (((c01 >> shift) & 0xff) as f32) * w01
            + (((c11 >> shift) & 0xff) as f32) * w11;
        (v.round() as u32).min(255)
    };
    (ch(24) << 24) | (ch(16) << 16) | (ch(8) << 8) | ch(0)
}

/// Reconstruct a logical [`Canvas`] from physical framebuffer pixels captured under `rotation`.
pub fn unblit_pixels_rotated(
    phys: &[u32],
    phys_w: usize,
    phys_h: usize,
    phys_stride_px: usize,
    rotation: Rotation,
) -> Canvas {
    let (lw, lh) = rotation.logical_dimensions(phys_w as u32, phys_h as u32);
    let lw_us = lw as usize;
    let lh_us = lh as usize;
    let mut out = Canvas::new_filled(lw, lh, 0xff00_0000);
    for ly in 0..lh_us {
        for lx in 0..lw_us {
            let (px, py) = match rotation {
                Rotation::Deg0 => (lx, ly),
                Rotation::Deg90 => (ly, lw_us.saturating_sub(1).saturating_sub(lx)),
                Rotation::Deg180 => (
                    lw_us.saturating_sub(1).saturating_sub(lx),
                    lh_us.saturating_sub(1).saturating_sub(ly),
                ),
                Rotation::Deg270 => (lh_us.saturating_sub(1).saturating_sub(ly), lx),
            };
            if px < phys_w && py < phys_h {
                let s_idx = py * phys_stride_px + px;
                if s_idx < phys.len() {
                    out.pixels[ly * lw_us + lx] = phys[s_idx];
                }
            }
        }
    }
    out
}

/// Blit logical `src` (`src_w × src_h`) into physical framebuffer `dst` (`dst_w × dst_h`,
/// stride `dst_stride_px` u32 pixels) using exact LVGL rotation coordinates.
#[allow(clippy::too_many_arguments)]
pub fn blit_pixels_rotated(
    src: &[u32],
    src_w: usize,
    src_h: usize,
    dst: &mut [u32],
    dst_w: usize,
    dst_h: usize,
    dst_stride_px: usize,
    rotation: u16,
    dirty_rect: Option<(u32, u32, u32, u32)>,
) {
    let (rx, ry, rw, rh) = match dirty_rect {
        Some((x, y, w, h)) => {
            let x0 = (x as usize).min(src_w);
            let y0 = (y as usize).min(src_h);
            let x1 = (x as usize).saturating_add(w as usize).min(src_w);
            let y1 = (y as usize).saturating_add(h as usize).min(src_h);
            (x0, y0, x1.saturating_sub(x0), y1.saturating_sub(y0))
        }
        None => (0, 0, src_w, src_h),
    };
    if rw == 0 || rh == 0 {
        return;
    }

    match rotation % 360 {
        0 => {
            let max_x = (rx + rw).min(dst_w);
            let max_y = (ry + rh).min(dst_h);
            for y in ry..max_y {
                let s_off = y * src_w;
                let d_off = y * dst_stride_px;
                let len = max_x - rx;
                if d_off + max_x <= dst.len() && s_off + max_x <= src.len() {
                    dst[d_off + rx..d_off + rx + len]
                        .copy_from_slice(&src[s_off + rx..s_off + rx + len]);
                }
            }
        }
        90 => {
            for y in ry..(ry + rh) {
                let dx = y;
                if dx >= dst_w {
                    continue;
                }
                for x in rx..(rx + rw) {
                    let dy = src_w.saturating_sub(1).saturating_sub(x);
                    if dy >= dst_h {
                        continue;
                    }
                    let d_idx = dy * dst_stride_px + dx;
                    let s_idx = y * src_w + x;
                    if d_idx < dst.len() && s_idx < src.len() {
                        dst[d_idx] = src[s_idx];
                    }
                }
            }
        }
        180 => {
            for y in ry..(ry + rh) {
                let dy = src_h.saturating_sub(1).saturating_sub(y);
                if dy >= dst_h {
                    continue;
                }
                for x in rx..(rx + rw) {
                    let dx = src_w.saturating_sub(1).saturating_sub(x);
                    if dx >= dst_w {
                        continue;
                    }
                    let d_idx = dy * dst_stride_px + dx;
                    let s_idx = y * src_w + x;
                    if d_idx < dst.len() && s_idx < src.len() {
                        dst[d_idx] = src[s_idx];
                    }
                }
            }
        }
        270 => {
            // Exact match for LVGL `rotate270_argb8888`:
            // dst_x = src_h - 1 - y, dst_y = x
            for x in rx..(rx + rw) {
                let dy = x;
                if dy >= dst_h {
                    continue;
                }
                let d_row = dy * dst_stride_px;
                for y in ry..(ry + rh) {
                    let dx = src_h.saturating_sub(1).saturating_sub(y);
                    if dx >= dst_w {
                        continue;
                    }
                    let d_idx = d_row + dx;
                    let s_idx = y * src_w + x;
                    if d_idx < dst.len() && s_idx < src.len() {
                        dst[d_idx] = src[s_idx];
                    }
                }
            }
        }
        _ => {}
    }
}

/// Decode a PNG image (RGB/RGBA/Grayscale/GrayscaleAlpha/Indexed) into ARGB8888 [`Canvas`].
pub fn decode_png_rgba(data: &[u8]) -> Result<Canvas, String> {
    let mut dec = png::Decoder::new(BufReader::new(data));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = dec.read_info().map_err(|e| format!("png header: {e}"))?;
    let mut buf = vec![0u8; reader.output_buffer_size()];
    let info = reader
        .next_frame(&mut buf)
        .map_err(|e| format!("png frame: {e}"))?;
    let raw = &buf[..info.buffer_size()];
    let count = (info.width as usize) * (info.height as usize);
    let mut pixels = Vec::with_capacity(count);
    match info.color_type {
        png::ColorType::Rgba => {
            for px in raw.chunks_exact(4) {
                pixels.push(
                    ((px[3] as u32) << 24)
                        | ((px[0] as u32) << 16)
                        | ((px[1] as u32) << 8)
                        | (px[2] as u32),
                );
            }
        }
        png::ColorType::Rgb => {
            for px in raw.chunks_exact(3) {
                pixels.push(
                    0xff00_0000 | ((px[0] as u32) << 16) | ((px[1] as u32) << 8) | (px[2] as u32),
                );
            }
        }
        png::ColorType::GrayscaleAlpha => {
            for px in raw.chunks_exact(2) {
                let g = px[0] as u32;
                pixels.push(((px[1] as u32) << 24) | (g << 16) | (g << 8) | g);
            }
        }
        png::ColorType::Grayscale => {
            for &gv in raw {
                let g = gv as u32;
                pixels.push(0xff00_0000 | (g << 16) | (g << 8) | g);
            }
        }
        other => return Err(format!("unsupported expanded PNG color type: {other:?}")),
    }
    Ok(Canvas {
        width: info.width,
        height: info.height,
        pixels,
    })
}

/// Decode a baseline/progressive JPEG image into opaque ARGB8888 [`Canvas`].
pub fn decode_jpeg_rgba(data: &[u8]) -> Result<Canvas, String> {
    let mut dec = JpegDecoder::new(data);
    let raw = dec.decode().map_err(|e| format!("jpeg decode: {e}"))?;
    let info = dec
        .info()
        .ok_or_else(|| "missing JPEG image metadata".to_string())?;
    let w = info.width as u32;
    let h = info.height as u32;
    let expected = (w as usize) * (h as usize);
    let mut pixels = Vec::with_capacity(expected);
    if raw.len() == expected * 3 {
        for px in raw.chunks_exact(3) {
            pixels.push(
                0xff00_0000 | ((px[0] as u32) << 16) | ((px[1] as u32) << 8) | (px[2] as u32),
            );
        }
    } else if raw.len() == expected {
        for &gv in &raw {
            let g = gv as u32;
            pixels.push(0xff00_0000 | (g << 16) | (g << 8) | g);
        }
    } else if raw.len() == expected * 4 {
        for px in raw.chunks_exact(4) {
            pixels.push(
                ((px[3] as u32) << 24)
                    | ((px[0] as u32) << 16)
                    | ((px[1] as u32) << 8)
                    | (px[2] as u32),
            );
        }
    } else {
        return Err(format!(
            "unexpected JPEG pixel buffer size {} for {}x{}",
            raw.len(),
            w,
            h
        ));
    }
    Ok(Canvas {
        width: w,
        height: h,
        pixels,
    })
}

/// Decode an LVGL v9 `.bin` image (`ARGB8888` or `XRGB8888`, uncompressed or LZ4-compressed).
pub fn decode_lvgl_v9_bin(data: &[u8]) -> Result<Canvas, String> {
    if data.len() < 12 {
        return Err("LVGL .bin too short for header".to_string());
    }
    if data[0] != LV_IMAGE_HEADER_MAGIC {
        return Err(format!("unexpected LVGL magic: 0x{:02x}", data[0]));
    }
    let cf = data[1];
    if cf != LV_COLOR_FORMAT_ARGB8888 && cf != LV_COLOR_FORMAT_XRGB8888 {
        return Err(format!("unsupported LVGL color format: 0x{cf:02x}"));
    }
    let flags = u16::from_le_bytes([data[2], data[3]]);
    let w = u16::from_le_bytes([data[4], data[5]]) as u32;
    let h = u16::from_le_bytes([data[6], data[7]]) as u32;
    let stride = u16::from_le_bytes([data[8], data[9]]) as usize;
    if w == 0 || h == 0 || stride < (w as usize) * 4 {
        return Err("invalid LVGL image dimensions/stride".to_string());
    }

    let expected_raw = stride * (h as usize);
    let raw_bytes: std::borrow::Cow<'_, [u8]> = if (flags & LV_IMAGE_FLAGS_COMPRESSED) != 0 {
        if data.len() < 24 {
            return Err("LVGL compressed .bin truncated".to_string());
        }
        let method = u32::from_le_bytes([data[12], data[13], data[14], data[15]]);
        let comp_size = u32::from_le_bytes([data[16], data[17], data[18], data[19]]) as usize;
        let decomp_size = u32::from_le_bytes([data[20], data[21], data[22], data[23]]) as usize;
        if decomp_size != expected_raw || data.len() < 24 + comp_size {
            return Err("invalid LVGL compressed payload size".to_string());
        }
        let payload = &data[24..24 + comp_size];
        match method {
            LV_IMAGE_COMPRESS_NONE => std::borrow::Cow::Borrowed(payload),
            LV_IMAGE_COMPRESS_LZ4 => {
                let out = lz4_decompress_block(payload, decomp_size)?;
                std::borrow::Cow::Owned(out)
            }
            other => return Err(format!("unsupported LVGL compression method: {other}")),
        }
    } else {
        let payload = &data[12..];
        if payload.len() < expected_raw {
            return Err("LVGL raw payload truncated".to_string());
        }
        std::borrow::Cow::Borrowed(&payload[..expected_raw])
    };

    let mut pixels = Vec::with_capacity((w as usize) * (h as usize));
    let force_opaque = cf == LV_COLOR_FORMAT_XRGB8888;
    for y in 0..h as usize {
        let row = &raw_bytes[y * stride..y * stride + (w as usize) * 4];
        for px in row.chunks_exact(4) {
            let a = if force_opaque { 0xff } else { px[3] };
            let word = ((a as u32) << 24)
                | ((px[2] as u32) << 16)
                | ((px[1] as u32) << 8)
                | (px[0] as u32);
            pixels.push(word);
        }
    }

    Ok(Canvas {
        width: w,
        height: h,
        pixels,
    })
}

/// Pure-Rust raw LZ4 block decompressor (matching `lv_image_compress_t::LZ4`).
pub fn lz4_decompress_block(src: &[u8], expected_len: usize) -> Result<Vec<u8>, String> {
    let mut dst = Vec::with_capacity(expected_len);
    let mut ip = 0usize;

    while ip < src.len() {
        let token = src[ip];
        ip += 1;

        let mut lit_len = (token >> 4) as usize;
        if lit_len == 15 {
            loop {
                if ip >= src.len() {
                    return Err("LZ4 truncated literal length".to_string());
                }
                let b = src[ip];
                ip += 1;
                lit_len += b as usize;
                if b != 255 {
                    break;
                }
            }
        }

        if ip + lit_len > src.len() || dst.len() + lit_len > expected_len {
            return Err("LZ4 literal out of bounds".to_string());
        }
        dst.extend_from_slice(&src[ip..ip + lit_len]);
        ip += lit_len;

        if ip >= src.len() {
            break;
        }
        if ip + 2 > src.len() {
            return Err("LZ4 truncated match offset".to_string());
        }
        let offset = u16::from_le_bytes([src[ip], src[ip + 1]]) as usize;
        ip += 2;
        if offset == 0 || offset > dst.len() {
            return Err("LZ4 invalid match offset".to_string());
        }

        let mut match_len = (token & 0x0f) as usize + 4;
        if (token & 0x0f) == 15 {
            loop {
                if ip >= src.len() {
                    return Err("LZ4 truncated match length".to_string());
                }
                let b = src[ip];
                ip += 1;
                match_len += b as usize;
                if b != 255 {
                    break;
                }
            }
        }

        if dst.len() + match_len > expected_len {
            return Err("LZ4 match exceeds output capacity".to_string());
        }
        for _ in 0..match_len {
            let b = dst[dst.len() - offset];
            dst.push(b);
        }
    }

    if dst.len() != expected_len {
        return Err(format!(
            "LZ4 output size mismatch: got {}, expected {expected_len}",
            dst.len()
        ));
    }
    Ok(dst)
}

/// Compact 8×16 bitmap font for printable ASCII `0x20..=0x7E` (rows top-to-bottom, MSB left).
pub fn glyph_8x16(ch: u8) -> [u8; 16] {
    match ch {
        b' ' => [0; 16],
        b'!' => [0, 0, 0x18, 0x3c, 0x3c, 0x3c, 0x18, 0x18, 0x18, 0, 0x18, 0x18, 0, 0, 0, 0],
        b'"' => [0, 0, 0x66, 0x66, 0x66, 0x24, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        b'#' => [0, 0, 0x6c, 0x6c, 0xfe, 0x6c, 0x6c, 0x6c, 0xfe, 0x6c, 0x6c, 0, 0, 0, 0, 0],
        b'$' => [0, 0x18, 0x18, 0x7c, 0xc6, 0xc0, 0x7c, 0x06, 0x06, 0xc6, 0x7c, 0x18, 0x18, 0, 0, 0],
        b'%' => [0, 0, 0x62, 0x64, 0x08, 0x10, 0x20, 0x4c, 0x8c, 0, 0, 0, 0, 0, 0, 0],
        b'&' => [0, 0, 0x38, 0x6c, 0x6c, 0x38, 0x76, 0xdc, 0xcc, 0xcc, 0xcc, 0x76, 0, 0, 0, 0],
        b'\'' => [0, 0, 0x18, 0x18, 0x18, 0x30, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        b'(' => [0, 0, 0x0c, 0x18, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x18, 0x0c, 0, 0, 0, 0],
        b')' => [0, 0, 0x30, 0x18, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x18, 0x30, 0, 0, 0, 0],
        b'*' => [0, 0, 0, 0x66, 0x3c, 0xff, 0x3c, 0x66, 0, 0, 0, 0, 0, 0, 0, 0],
        b'+' => [0, 0, 0, 0x18, 0x18, 0x18, 0x7e, 0x18, 0x18, 0x18, 0, 0, 0, 0, 0, 0],
        b',' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x18, 0x30, 0, 0],
        b'-' => [0, 0, 0, 0, 0, 0, 0, 0x7e, 0, 0, 0, 0, 0, 0, 0, 0],
        b'.' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x18, 0, 0, 0],
        b'/' => [0, 0, 0x06, 0x0c, 0x0c, 0x18, 0x18, 0x30, 0x30, 0x60, 0x60, 0xc0, 0, 0, 0, 0],
        b'0' => [0, 0, 0x7c, 0xc6, 0xce, 0xd6, 0xd6, 0xe6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'1' => [0, 0, 0x18, 0x38, 0x78, 0x18, 0x18, 0x18, 0x18, 0x18, 0x7e, 0, 0, 0, 0, 0],
        b'2' => [0, 0, 0x7c, 0xc6, 0x06, 0x0c, 0x18, 0x30, 0x60, 0xc6, 0xfe, 0, 0, 0, 0, 0],
        b'3' => [0, 0, 0x7c, 0xc6, 0x06, 0x06, 0x3c, 0x06, 0x06, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'4' => [0, 0, 0x0c, 0x1c, 0x3c, 0x6c, 0xcc, 0xfe, 0x0c, 0x0c, 0x1e, 0, 0, 0, 0, 0],
        b'5' => [0, 0, 0xfe, 0xc0, 0xc0, 0xfc, 0x06, 0x06, 0x06, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'6' => [0, 0, 0x38, 0x60, 0xc0, 0xc0, 0xfc, 0xc6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'7' => [0, 0, 0xfe, 0xc6, 0x06, 0x0c, 0x18, 0x30, 0x30, 0x30, 0x30, 0, 0, 0, 0, 0],
        b'8' => [0, 0, 0x7c, 0xc6, 0xc6, 0xc6, 0x7c, 0xc6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'9' => [0, 0, 0x7c, 0xc6, 0xc6, 0xc6, 0x7e, 0x06, 0x06, 0x0c, 0x78, 0, 0, 0, 0, 0],
        b':' => [0, 0, 0, 0, 0, 0x18, 0x18, 0, 0, 0, 0x18, 0x18, 0, 0, 0, 0],
        b';' => [0, 0, 0, 0, 0, 0x18, 0x18, 0, 0, 0, 0x18, 0x18, 0x30, 0, 0, 0],
        b'<' => [0, 0, 0, 0x06, 0x0c, 0x18, 0x30, 0x60, 0x30, 0x18, 0x0c, 0x06, 0, 0, 0, 0],
        b'=' => [0, 0, 0, 0, 0, 0x7e, 0, 0, 0x7e, 0, 0, 0, 0, 0, 0, 0],
        b'>' => [0, 0, 0, 0x60, 0x30, 0x18, 0x0c, 0x06, 0x0c, 0x18, 0x30, 0x60, 0, 0, 0, 0],
        b'?' => [0, 0, 0x7c, 0xc6, 0xc6, 0x0c, 0x18, 0x18, 0x18, 0, 0x18, 0x18, 0, 0, 0, 0],
        b'@' => [0, 0, 0x7c, 0xc6, 0xde, 0xde, 0xde, 0xdc, 0xc0, 0xc2, 0x7c, 0, 0, 0, 0, 0],
        b'A' => [0, 0, 0x38, 0x6c, 0xc6, 0xc6, 0xfe, 0xc6, 0xc6, 0xc6, 0xc6, 0, 0, 0, 0, 0],
        b'B' => [0, 0, 0xfc, 0x66, 0x66, 0x66, 0x7c, 0x66, 0x66, 0x66, 0xfc, 0, 0, 0, 0, 0],
        b'C' => [0, 0, 0x3c, 0x66, 0xc2, 0xc0, 0xc0, 0xc0, 0xc2, 0x66, 0x3c, 0, 0, 0, 0, 0],
        b'D' => [0, 0, 0xf8, 0x6c, 0x66, 0x66, 0x66, 0x66, 0x66, 0x6c, 0xf8, 0, 0, 0, 0, 0],
        b'E' => [0, 0, 0xfe, 0x62, 0x60, 0x64, 0x7c, 0x64, 0x60, 0x62, 0xfe, 0, 0, 0, 0, 0],
        b'F' => [0, 0, 0xfe, 0x62, 0x60, 0x64, 0x7c, 0x64, 0x60, 0x60, 0xf0, 0, 0, 0, 0, 0],
        b'G' => [0, 0, 0x3c, 0x66, 0xc2, 0xc0, 0xc0, 0xde, 0xc6, 0x66, 0x3a, 0, 0, 0, 0, 0],
        b'H' => [0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0xfe, 0xc6, 0xc6, 0xc6, 0xc6, 0, 0, 0, 0, 0],
        b'I' => [0, 0, 0x3c, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0, 0, 0, 0, 0],
        b'J' => [0, 0, 0x1e, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0xcc, 0xcc, 0x78, 0, 0, 0, 0, 0],
        b'K' => [0, 0, 0xe6, 0x66, 0x6c, 0x78, 0x70, 0x78, 0x6c, 0x66, 0xe6, 0, 0, 0, 0, 0],
        b'L' => [0, 0, 0xf0, 0x60, 0x60, 0x60, 0x60, 0x60, 0x62, 0x66, 0xfe, 0, 0, 0, 0, 0],
        b'M' => [0, 0, 0xc6, 0xee, 0xfe, 0xfe, 0xd6, 0xc6, 0xc6, 0xc6, 0xc6, 0, 0, 0, 0, 0],
        b'N' => [0, 0, 0xc6, 0xe6, 0xf6, 0xfe, 0xde, 0xce, 0xc6, 0xc6, 0xc6, 0, 0, 0, 0, 0],
        b'O' => [0, 0, 0x7c, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'P' => [0, 0, 0xfc, 0x66, 0x66, 0x66, 0x7c, 0x60, 0x60, 0x60, 0xf0, 0, 0, 0, 0, 0],
        b'Q' => [0, 0, 0x7c, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xd6, 0xde, 0x7c, 0x0e, 0, 0, 0, 0],
        b'R' => [0, 0, 0xfc, 0x66, 0x66, 0x66, 0x7c, 0x6c, 0x66, 0x66, 0xe6, 0, 0, 0, 0, 0],
        b'S' => [0, 0, 0x7c, 0xc6, 0xc6, 0x60, 0x38, 0x0c, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'T' => [0, 0, 0x7e, 0x5a, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0, 0, 0, 0, 0],
        b'U' => [0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'V' => [0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0xc6, 0x6c, 0x38, 0x10, 0, 0, 0, 0, 0],
        b'W' => [0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0xd6, 0xd6, 0xfe, 0xee, 0xc6, 0, 0, 0, 0, 0],
        b'X' => [0, 0, 0xc6, 0xc6, 0x6c, 0x38, 0x38, 0x38, 0x6c, 0xc6, 0xc6, 0, 0, 0, 0, 0],
        b'Y' => [0, 0, 0x66, 0x66, 0x66, 0x66, 0x3c, 0x18, 0x18, 0x18, 0x3c, 0, 0, 0, 0, 0],
        b'Z' => [0, 0, 0xfe, 0xc6, 0x8c, 0x18, 0x30, 0x60, 0xc2, 0xc6, 0xfe, 0, 0, 0, 0, 0],
        b'[' => [0, 0, 0x3c, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x3c, 0, 0, 0, 0, 0],
        b'\\' => [0, 0, 0xc0, 0x60, 0x60, 0x30, 0x30, 0x18, 0x18, 0x0c, 0x0c, 0x06, 0, 0, 0, 0],
        b']' => [0, 0, 0x3c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x3c, 0, 0, 0, 0, 0],
        b'^' => [0, 0x10, 0x38, 0x6c, 0xc6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        b'_' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0, 0],
        b'`' => [0, 0x30, 0x18, 0x0c, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        b'a' => [0, 0, 0, 0, 0, 0x78, 0x0c, 0x7c, 0xcc, 0xcc, 0x76, 0, 0, 0, 0, 0],
        b'b' => [0, 0, 0xe0, 0x60, 0x60, 0x7c, 0x66, 0x66, 0x66, 0x66, 0xdc, 0, 0, 0, 0, 0],
        b'c' => [0, 0, 0, 0, 0, 0x7c, 0xc6, 0xc0, 0xc0, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'd' => [0, 0, 0x1c, 0x0c, 0x0c, 0x7c, 0xcc, 0xcc, 0xcc, 0xcc, 0x76, 0, 0, 0, 0, 0],
        b'e' => [0, 0, 0, 0, 0, 0x7c, 0xc6, 0xfe, 0xc0, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'f' => [0, 0, 0x38, 0x6c, 0x60, 0xf8, 0x60, 0x60, 0x60, 0x60, 0xf0, 0, 0, 0, 0, 0],
        b'g' => [0, 0, 0, 0, 0, 0x76, 0xcc, 0xcc, 0xcc, 0x7c, 0x0c, 0xcc, 0x78, 0, 0, 0],
        b'h' => [0, 0, 0xe0, 0x60, 0x60, 0x6c, 0x76, 0x66, 0x66, 0x66, 0xe6, 0, 0, 0, 0, 0],
        b'i' => [0, 0, 0x18, 0x18, 0, 0x38, 0x18, 0x18, 0x18, 0x18, 0x3c, 0, 0, 0, 0, 0],
        b'j' => [0, 0, 0x0c, 0x0c, 0, 0x1c, 0x0c, 0x0c, 0x0c, 0x0c, 0xcc, 0xcc, 0x78, 0, 0, 0],
        b'k' => [0, 0, 0xe0, 0x60, 0x60, 0x66, 0x6c, 0x78, 0x6c, 0x66, 0xe6, 0, 0, 0, 0, 0],
        b'l' => [0, 0, 0x38, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3c, 0, 0, 0, 0, 0],
        b'm' => [0, 0, 0, 0, 0, 0xec, 0xfe, 0xd6, 0xd6, 0xd6, 0xc6, 0, 0, 0, 0, 0],
        b'n' => [0, 0, 0, 0, 0, 0xdc, 0x66, 0x66, 0x66, 0x66, 0x66, 0, 0, 0, 0, 0],
        b'o' => [0, 0, 0, 0, 0, 0x7c, 0xc6, 0xc6, 0xc6, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b'p' => [0, 0, 0, 0, 0, 0xdc, 0x66, 0x66, 0x66, 0x7c, 0x60, 0x60, 0xf0, 0, 0, 0],
        b'q' => [0, 0, 0, 0, 0, 0x76, 0xcc, 0xcc, 0xcc, 0x7c, 0x0c, 0x0c, 0x1e, 0, 0, 0],
        b'r' => [0, 0, 0, 0, 0, 0xdc, 0x76, 0x66, 0x60, 0x60, 0xf0, 0, 0, 0, 0, 0],
        b's' => [0, 0, 0, 0, 0, 0x7c, 0xc6, 0x70, 0x1c, 0xc6, 0x7c, 0, 0, 0, 0, 0],
        b't' => [0, 0, 0x10, 0x30, 0x30, 0xfc, 0x30, 0x30, 0x30, 0x36, 0x1c, 0, 0, 0, 0, 0],
        b'u' => [0, 0, 0, 0, 0, 0xcc, 0xcc, 0xcc, 0xcc, 0xcc, 0x76, 0, 0, 0, 0, 0],
        b'v' => [0, 0, 0, 0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0x6c, 0x38, 0, 0, 0, 0, 0],
        b'w' => [0, 0, 0, 0, 0, 0xc6, 0xc6, 0xd6, 0xd6, 0xfe, 0x6c, 0, 0, 0, 0, 0],
        b'x' => [0, 0, 0, 0, 0, 0xc6, 0x6c, 0x38, 0x38, 0x6c, 0xc6, 0, 0, 0, 0, 0],
        b'y' => [0, 0, 0, 0, 0, 0xc6, 0xc6, 0xc6, 0xc6, 0x7e, 0x06, 0x0c, 0x78, 0, 0, 0],
        b'z' => [0, 0, 0, 0, 0, 0xfe, 0x8c, 0x18, 0x30, 0x62, 0xfe, 0, 0, 0, 0, 0],
        b'{' => [0, 0, 0x1c, 0x30, 0x30, 0x30, 0x60, 0x30, 0x30, 0x30, 0x1c, 0, 0, 0, 0, 0],
        b'|' => [0, 0, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0, 0, 0, 0],
        b'}' => [0, 0, 0x70, 0x18, 0x18, 0x18, 0x0c, 0x18, 0x18, 0x18, 0x70, 0, 0, 0, 0, 0],
        b'~' => [0, 0, 0x76, 0xdc, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
        _ => [0, 0, 0x7e, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x7e, 0, 0, 0, 0, 0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_rect_and_dirty_tracker_work() {
        assert_eq!(Rotation::from_degrees(0), Some(Rotation::Deg0));
        assert_eq!(Rotation::from_degrees(90), Some(Rotation::Deg90));
        assert_eq!(Rotation::from_degrees(180), Some(Rotation::Deg180));
        assert_eq!(Rotation::from_degrees(270), Some(Rotation::Deg270));
        assert_eq!(Rotation::from_degrees(45), None);
        assert_eq!(Rotation::from_degrees_or_270(45), Rotation::Deg270);
        assert_eq!(Rotation::Deg270.logical_dimensions(480, 800), (800, 480));
        assert_eq!(Rotation::Deg0.logical_dimensions(480, 800), (480, 800));

        let mut dt = DirtyTracker::default();
        assert!(!dt.is_dirty());
        dt.mark(Rect::new(0, 0, 0, 10));
        assert!(!dt.is_dirty());
        dt.mark(Rect::new(10, 20, 30, 40));
        dt.mark(Rect::new(25, 5, 50, 20));
        assert_eq!(dt.take(), Some(Rect::new(10, 5, 65, 55)));
        assert!(!dt.is_dirty());
        dt.mark_full(800, 480);
        dt.clear();
        assert!(!dt.is_dirty());

        let r = Rect::new(10, 10, 20, 30);
        assert!(r.contains(10, 10));
        assert!(!r.contains(30, 10));
        assert_eq!(
            r.intersect(Rect::new(15, 25, 40, 40)),
            Rect::new(15, 25, 15, 15)
        );
    }

    #[test]
    fn rotate_all_angles_and_sim_display() {
        // Logical 4x2 -> physical 2x4 (270°)
        let src = vec![
            1, 2, 3, 4, // y = 0
            5, 6, 7, 8, // y = 1
        ];
        let mut dst270 = vec![0u32; 8];
        blit_pixels_rotated(&src, 4, 2, &mut dst270, 2, 4, 2, 270, None);
        assert_eq!(dst270, vec![5, 1, 6, 2, 7, 3, 8, 4]);

        let mut dst90 = vec![0u32; 8];
        blit_pixels_rotated(&src, 4, 2, &mut dst90, 2, 4, 2, 90, None);
        assert_eq!(dst90, vec![4, 8, 3, 7, 2, 6, 1, 5]);

        let mut dst180 = vec![0u32; 8];
        blit_pixels_rotated(&src, 4, 2, &mut dst180, 4, 2, 4, 180, None);
        assert_eq!(dst180, vec![8, 7, 6, 5, 4, 3, 2, 1]);

        let mut dst0 = vec![0u32; 8];
        blit_pixels_rotated(&src, 4, 2, &mut dst0, 4, 2, 4, 0, None);
        assert_eq!(dst0, src);

        let mut sim = SimDisplay::new(32, 16, Rotation::Deg270);
        assert_eq!(sim.logical_size(), (32, 16));
        assert_eq!(sim.phys_size(), (16, 32));
        let h0 = sim.frame_hash();
        let mut c = Canvas::new_filled(32, 16, 0xff10_2030);
        c.fill_rounded_rect(Rect::new(4, 2, 20, 10), 4, 0xff3b_82f6);
        sim.present_full(&c).unwrap();
        assert_eq!(sim.present_count, 1);
        assert_ne!(sim.frame_hash(), h0);
    }

    #[test]
    fn dirty_rect_270_only_updates_strip() {
        let mut canvas = Canvas::new_filled(8, 4, 0xff00_0000);
        canvas.fill_rect(2, 2, 4, 2, 0xffff_ffff);
        let mut dst = vec![0x1111_1111u32; 4 * 8];
        blit_pixels_rotated(&canvas.pixels, 8, 4, &mut dst, 4, 8, 4, 270, Some((2, 2, 4, 2)));
        assert!(dst[0..8].iter().all(|&p| p == 0x1111_1111));
        assert!(dst[24..32].iter().all(|&p| p == 0x1111_1111));
        assert_eq!(dst[2 * 4], 0xffff_ffff);
        assert_eq!(dst[2 * 4 + 1], 0xffff_ffff);
        assert_eq!(dst[2 * 4 + 2], 0x1111_1111);
    }

    #[test]
    fn drawing_primitives_text_and_png_roundtrip() {
        let mut c = Canvas::new_filled(120, 80, 0xff11_1318);
        c.fill_rounded_rect(Rect::new(8, 8, 104, 64), 8, 0xff1e_2430);
        c.stroke_rounded_rect(Rect::new(8, 8, 104, 64), 8, 2, 0xff3b_82f6);
        c.draw_progress_bar(Rect::new(16, 52, 88, 10), 4, 0.5, 0xff2b_303b, 0xff22_c55e);
        c.draw_ring_arc(90, 32, 16.0, 11.0, 0.0, 270.0, 0xfff5_9e0b);
        c.draw_circle_filled(24, 26, 6, 0xffef_4444);
        c.draw_line(14, 42, 70, 42, 2, 0xffff_ffff);
        c.draw_text_clipped(
            Rect::new(16, 14, 60, 20),
            1,
            0xffe4_e4e7,
            TextAlign::Left,
            "220°C PRINTING LONG NAME",
        );

        let png_bytes = c.encode_png().unwrap();
        assert_eq!(&png_bytes[..8], b"\x89PNG\r\n\x1a\n");
        let decoded = decode_png_rgba(&png_bytes).unwrap();
        assert_eq!(decoded, c);

        // Scaled blit preserves non-zero painted image
        let mut dst = Canvas::new_filled(60, 40, 0xff00_0000);
        dst.blit_rgba_scaled(Rect::new(0, 0, 60, 40), &decoded);
        assert_ne!(dst.get_pixel(10, 10), Some(0xff00_0000));
    }

    #[test]
    fn lvgl_v9_lz4_decode_roundtrip() {
        let raw = [0x11u8, 0x22, 0x33, 0xff, 0x44, 0x55, 0x66, 0x80];
        let mut blob = Vec::new();
        blob.extend_from_slice(&[LV_IMAGE_HEADER_MAGIC, LV_COLOR_FORMAT_ARGB8888]);
        blob.extend_from_slice(&LV_IMAGE_FLAGS_COMPRESSED.to_le_bytes());
        blob.extend_from_slice(&2u16.to_le_bytes());
        blob.extend_from_slice(&1u16.to_le_bytes());
        blob.extend_from_slice(&8u16.to_le_bytes());
        blob.extend_from_slice(&0u16.to_le_bytes());
        blob.extend_from_slice(&LV_IMAGE_COMPRESS_LZ4.to_le_bytes());
        blob.extend_from_slice(&((1 + raw.len()) as u32).to_le_bytes());
        blob.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        blob.push(0x80);
        blob.extend_from_slice(&raw);

        let canvas = decode_lvgl_v9_bin(&blob).unwrap();
        assert_eq!(canvas.width, 2);
        assert_eq!(canvas.height, 1);
        assert_eq!(canvas.pixels, vec![0xff33_2211, 0x8066_5544]);

        // Uncompressed XRGB8888 forces alpha=0xff; invalid headers/LZ4 rejected cleanly
        let mut raw_xrgb = vec![LV_IMAGE_HEADER_MAGIC, LV_COLOR_FORMAT_XRGB8888, 0, 0];
        raw_xrgb.extend_from_slice(&1u16.to_le_bytes());
        raw_xrgb.extend_from_slice(&1u16.to_le_bytes());
        raw_xrgb.extend_from_slice(&4u16.to_le_bytes());
        raw_xrgb.extend_from_slice(&0u16.to_le_bytes());
        raw_xrgb.extend_from_slice(&[0x10, 0x20, 0x30, 0x00]);
        let xrgb_c = decode_lvgl_v9_bin(&raw_xrgb).unwrap();
        assert_eq!(xrgb_c.pixels, vec![0xff30_2010]);
        assert!(decode_lvgl_v9_bin(&[0; 4]).is_err());
        assert!(decode_lvgl_v9_bin(&[0x01; 12]).is_err());
        assert!(lz4_decompress_block(&[0xf0], 4).is_err());
        assert!(lz4_decompress_block(&[0x20, 1, 2, 0, 0], 8).is_err());
    }

    #[test]
    fn jpeg_png_variants_glyphs_centered_text_and_fb_probe() {
        // Minimal valid 4x4 3-component RGB JPEG & Grayscale JPEG fixtures
        let mut rgb_jpg: Vec<u8> = Vec::with_capacity(160);
        // SOI
        rgb_jpg.extend_from_slice(&[0xff, 0xd8]);
        // DQT (table 0, 64 bytes)
        rgb_jpg.extend_from_slice(&[0xff, 0xdb, 0x00, 0x43, 0x00]);
        rgb_jpg.extend_from_slice(&[0x10; 64]);
        // SOF0 (Baseline DCT, 8-bit, 4x4, 3 components Y/Cb/Cr 1x1)
        rgb_jpg.extend_from_slice(&[
            0xff, 0xc0, 0x00, 0x11, 0x08, 0x00, 0x04, 0x00, 0x04, 0x03, 0x01, 0x11, 0x00, 0x02,
            0x11, 0x00, 0x03, 0x11, 0x00,
        ]);
        // DHT DC 0 (symbol 0 -> 0b00)
        rgb_jpg.extend_from_slice(&[
            0xff, 0xc4, 0x00, 0x1f, 0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
            0x07, 0x08, 0x09, 0x0a, 0x0b,
        ]);
        // DHT AC 0 (EOB 0x00 -> 0b0)
        rgb_jpg.extend_from_slice(&[
            0xff, 0xc4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        ]);
        // SOS (3 components all using table 0) + 9 bits zero scan (0x00, 0x7f) + EOI
        rgb_jpg.extend_from_slice(&[
            0xff, 0xda, 0x00, 0x0c, 0x03, 0x01, 0x00, 0x02, 0x00, 0x03, 0x00, 0x00, 0x3f, 0x00,
            0x00, 0x7f, 0xff, 0xd9,
        ]);
        let jc = decode_jpeg_rgba(&rgb_jpg).unwrap();
        assert_eq!((jc.width, jc.height), (4, 4));
        assert_ne!(jc.pixels[0], 0);

        let gray_jpg: Vec<u8> = vec![
            255, 216, 255, 224, 0, 16, 74, 70, 73, 70, 0, 1, 1, 0, 0, 1, 0, 1, 0, 0, 255, 219, 0,
            67, 0, 3, 2, 2, 3, 2, 2, 3, 3, 3, 3, 4, 3, 3, 4, 5, 8, 5, 5, 4, 4, 5, 10, 7, 7, 6, 8,
            12, 10, 12, 12, 11, 10, 11, 11, 13, 14, 18, 16, 13, 14, 17, 14, 11, 11, 16, 22, 16, 17,
            19, 20, 21, 21, 21, 12, 15, 23, 24, 22, 20, 24, 18, 20, 21, 20, 255, 192, 0, 11, 8, 0,
            4, 0, 4, 1, 1, 17, 0, 255, 196, 0, 31, 0, 0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0,
            0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 255, 196, 0, 181, 16, 0, 2, 1, 3, 3, 2, 4, 3,
            5, 5, 4, 4, 0, 0, 1, 125, 1, 2, 3, 0, 4, 17, 5, 18, 33, 49, 65, 6, 19, 81, 97, 7, 34,
            113, 20, 50, 129, 145, 161, 8, 35, 66, 177, 193, 21, 82, 209, 240, 36, 51, 98, 114,
            130, 9, 10, 22, 23, 24, 25, 26, 37, 38, 39, 40, 41, 42, 52, 53, 54, 55, 56, 57, 58, 67,
            68, 69, 70, 71, 72, 73, 74, 83, 84, 85, 86, 87, 88, 89, 90, 99, 100, 101, 102, 103,
            104, 105, 106, 115, 116, 117, 118, 119, 120, 121, 122, 131, 132, 133, 134, 135, 136,
            137, 138, 146, 147, 148, 149, 150, 151, 152, 153, 154, 162, 163, 164, 165, 166, 167,
            168, 169, 170, 178, 179, 180, 181, 182, 183, 184, 185, 186, 194, 195, 196, 197, 198,
            199, 200, 201, 202, 210, 211, 212, 213, 214, 215, 216, 217, 218, 225, 226, 227, 228,
            229, 230, 231, 232, 233, 234, 241, 242, 243, 244, 245, 246, 247, 248, 249, 250, 255,
            218, 0, 8, 1, 1, 0, 0, 63, 0, 43, 255, 217,
        ];
        assert_eq!(decode_jpeg_rgba(&gray_jpg).unwrap().width, 4);
        assert!(decode_jpeg_rgba(b"not-jpeg").is_err());

        // PNG RGB / Grayscale / GrayscaleAlpha decode coverage
        let encode_custom = |ct: png::ColorType, px: &[u8]| -> Vec<u8> {
            let mut out = Vec::new();
            let mut enc = png::Encoder::new(&mut out, 2, 1);
            enc.set_color(ct);
            enc.set_depth(png::BitDepth::Eight);
            enc.write_header().unwrap().write_image_data(px).unwrap();
            out
        };
        assert_eq!(
            decode_png_rgba(&encode_custom(png::ColorType::Rgb, &[1, 2, 3, 4, 5, 6]))
                .unwrap()
                .pixels,
            vec![0xff01_0203, 0xff04_0506]
        );
        assert_eq!(
            decode_png_rgba(&encode_custom(png::ColorType::Grayscale, &[10, 200]))
                .unwrap()
                .pixels,
            vec![0xff0a_0a0a, 0xffc8_c8c8]
        );
        assert_eq!(
            decode_png_rgba(&encode_custom(
                png::ColorType::GrayscaleAlpha,
                &[10, 0x80, 200, 0xff]
            ))
            .unwrap()
            .pixels,
            vec![0x800a_0a0a, 0xffc8_c8c8]
        );
        assert!(decode_png_rgba(b"bad").is_err());

        // Printable ASCII glyphs, centered pill text, right align, and SimDisplay angles
        let mut c = Canvas::new_filled(900, 60, 0xff00_0000);
        let all_ascii: String = (0x20u8..=0x7fu8).map(|b| b as char).collect();
        c.draw_text(0, 0, 1, 0xffff_ffff, &all_ascii);
        c.draw_text_centered(30, 1, 0xffe4_e4e7, Some(0xff20_2020), "Hello°");
        c.draw_text_clipped(
            Rect::new(0, 40, 80, 18),
            1,
            0xffff_ffff,
            TextAlign::Right,
            "OK",
        );
        let mut ov = Canvas::new_filled(8, 8, 0x80ff_0000);
        ov.set_pixel(0, 0, 0xffff_ffff);
        c.blend_centered(&ov, 80, 30);

        for rot in [Rotation::Deg0, Rotation::Deg90, Rotation::Deg180] {
            let mut s = SimDisplay::new(160, 60, rot);
            s.present_rect(&c, Rect::new(10, 10, 40, 20)).unwrap();
            assert_eq!(s.present_count, 1);
            assert!(s.blitted_pixels > 0);
        }
        assert!(FbDevice::probe("/nonexistent/dev/fb99").is_err());

        // Extended LZ4 tokens and malformed stream errors
        let mut ext_lit = vec![0xf0, 1];
        ext_lit.resize(18, b'a');
        assert_eq!(lz4_decompress_block(&ext_lit, 16).unwrap(), vec![b'a'; 16]);
        assert!(lz4_decompress_block(&[0xf0], 20).is_err());
        assert!(lz4_decompress_block(&[0x10, b'a'], 2).is_err());
        assert!(lz4_decompress_block(&[0x10, b'a', 2, 0], 5).is_err());
        assert!(lz4_decompress_block(&[0x1f, b'a', 1, 0], 10).is_err());
        assert!(lz4_decompress_block(&[0x10, b'a', 1, 0], 4).is_err());
        assert!(lz4_decompress_block(&[0x10, b'a', 1, 0], 6).is_err());
    }

    #[test]
    fn unblit_diff_bounds_ellipsis_and_blit_fit_work() {
        // Roundtrip blit_pixels_rotated -> unblit_pixels_rotated across all 4 angles
        let mut src = Canvas::new_filled(32, 20, 0xff10_2030);
        src.fill_rect(3, 4, 8, 6, 0xffff_aa00);
        src.set_pixel(31, 19, 0xff00_ffaa);
        for rot in [
            Rotation::Deg0,
            Rotation::Deg90,
            Rotation::Deg180,
            Rotation::Deg270,
        ] {
            let mut sim = SimDisplay::new(32, 20, rot);
            sim.present_full(&src).unwrap();
            let (pw, ph) = sim.phys_size();
            let recovered = unblit_pixels_rotated(sim.phys_pixels(), pw, ph, pw, rot);
            assert_eq!(recovered, src, "rotation {rot:?} mismatch");
        }

        // diff_bounds returns None when identical and tight box when mutated
        let mut next = src.clone();
        assert_eq!(next.diff_bounds(&src), None);
        next.fill_rect(10, 7, 5, 4, 0xff11_2233);
        assert_eq!(next.diff_bounds(&src), Some(Rect::new(10, 7, 5, 4)));

        // draw_text_ellipsis & blit_fit
        next.draw_text_ellipsis(
            Rect::new(0, 0, 32, 16),
            1,
            0xffff_ffff,
            TextAlign::Left,
            "VERY_LONG_FILENAME",
        );
        let tiny = Canvas::new_filled(10, 4, 0xff44_88cc);
        next.blit_fit(&tiny, Rect::new(2, 2, 20, 16));
        assert_eq!(next.get_pixel(12, 10), Some(0xff44_88cc));
        assert!(FbDevice::capture_canvas("/nonexistent/dev/fb0", Rotation::Deg270).is_err());
    }

    #[test]
    fn rounded_rect_fast_paths_text_and_ring_arc_match_contract() {
        // Opaque and semi-transparent fill/stroke with t <= r, t > r, t*2 >= min_dim, and clipping
        let mut c = Canvas::new_filled(64, 48, 0xff00_0000);
        c.fill_rounded_rect(Rect::new(4, 4, 30, 20), 6, 0x8020_4080);
        // Interior pixel blends uniformly without double-blending at strip/corner seams
        assert_eq!(c.get_pixel(18, 14), c.get_pixel(18, 5));
        assert_eq!(c.get_pixel(18, 14), c.get_pixel(6, 14));
        // Corners outside arc radius stay background
        assert_eq!(c.get_pixel(4, 4), Some(0xff00_0000));

        // Stroke t <= r
        c.stroke_rounded_rect(Rect::new(4, 26, 28, 18), 6, 2, 0xffff_ff00);
        assert_eq!(c.get_pixel(16, 26), Some(0xffff_ff00));
        assert_eq!(c.get_pixel(16, 43), Some(0xffff_ff00));
        assert_eq!(c.get_pixel(4, 35), Some(0xffff_ff00));
        assert_eq!(c.get_pixel(16, 35), Some(0xff00_0000));

        // Stroke t > r (skips empty interior cleanly) and t*2 >= size fallback
        c.stroke_rounded_rect(Rect::new(36, 4, 24, 18), 2, 4, 0xff00_ff00);
        assert_eq!(c.get_pixel(48, 5), Some(0xff00_ff00));
        assert_eq!(c.get_pixel(48, 13), Some(0xff00_0000));
        c.stroke_rounded_rect(Rect::new(36, 24, 8, 8), 2, 4, 0xffaa_bbcc);
        assert_eq!(c.get_pixel(40, 28), Some(0xffaa_bbcc));

        // Draw text fast-paths (scale 1 & 2 opaque unclipped + clipped + alpha < 255) & partial ring arc
        c.draw_text(2, 2, 1, 0xffff_ffff, "A");
        c.draw_text(14, 2, 2, 0xffff_ffff, "B");
        c.draw_text(-4, 2, 1, 0xffff_ffff, "XY");
        c.draw_text(40, 2, 1, 0x80ff_ffff, "C");
        c.draw_ring_arc(50, 36, 10.0, 6.0, 0.0, 90.0, 0xff38_bdf8);
        assert_ne!(c.get_pixel(58, 36), Some(0xff00_0000)); // 3 o'clock is inside 0..90deg sweep
        assert_eq!(c.get_pixel(42, 36), Some(0xff00_0000)); // 9 o'clock is outside 0..90deg sweep

        // Word-wrapped text across multiple lines + hard-split long token + empty guard
        let mut wrap_c = Canvas::new_filled(180, 72, 0xff00_0000);
        wrap_c.draw_text_wrapped(
            Rect::new(4, 4, 172, 64),
            1,
            0xffff_ffff,
            TextAlign::Left,
            3,
            "Push the filament in from the rear spool holder until it stops at the extruder, then run LOAD_FILAMENT again",
        );
        let lit_pixels = wrap_c.pixels.iter().filter(|&&p| p != 0xff00_0000).count();
        assert!(lit_pixels > 50);
        wrap_c.draw_text_wrapped(
            Rect::new(4, 4, 172, 64),
            1,
            0xffff_ffff,
            TextAlign::Center,
            2,
            "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA BBBB",
        );
        wrap_c.draw_text_wrapped(Rect::new(4, 4, 172, 64), 1, 0xffff_ffff, TextAlign::Left, 2, "");
        wrap_c.draw_text_wrapped(Rect::new(0, 0, 0, 0), 1, 0xffff_ffff, TextAlign::Left, 2, "x");

        // Anti-aliased Inter 4.1 font atlas invariants:
        // tabular numerals at every optical size, proportional letter widths, degree & fallback lookup
        for sz in [FontSize::Sm, FontSize::Md, FontSize::Lg, FontSize::Xl] {
            let w_ones = Canvas::measure_text_sized("1111", sz).0;
            let w_eights = Canvas::measure_text_sized("8888", sz).0;
            assert_eq!(w_ones, w_eights, "tabular digits must share advance for {sz:?}");
            assert!(
                Canvas::measure_text_sized("iii", sz).0 < Canvas::measure_text_sized("WWW", sz).0
            );
            assert!(sz.face().glyph('°').is_some());
            assert!(sz.face().glyph('·').is_some());
            assert!(sz.face().glyph('\u{1F600}').is_none());
        }
        assert_eq!(Canvas::measure_text_sized("", FontSize::Md), (0, 0));
        assert!(glyph_8x16(b'A').iter().any(|&r| r != 0));
        assert_ne!(
            Canvas::new_filled(40, 24, 0xff00_0000).pixels,
            {
                let mut tmp_c = Canvas::new_filled(40, 24, 0xff00_0000);
                tmp_c.draw_text_sized(2, 2, FontSize::Sm, 0xffff_ffff, "18.0°C ±");
                tmp_c.pixels
            }
        );
    }
}
