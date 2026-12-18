//! Pure-Rust Linux framebuffer (`/dev/fb0`), 270° rotated ARGB8888 blitter,
//! LVGL v9 `.bin` (LZ4) image decoder, and compact 8×16 ASCII bitmap font.
//!
//! Designed as a clean, UI-agnostic display foundation for `k2splash` now and
//! future pure-Rust `k2screen` (Path C) later.

use std::fs::{File, OpenOptions};
use std::io;
use std::os::fd::AsRawFd;
use std::path::Path;
use std::ptr;

const FBIOGET_VSCREENINFO: libc::c_ulong = 0x4600;
const FBIOGET_FSCREENINFO: libc::c_ulong = 0x4602;

const LV_IMAGE_HEADER_MAGIC: u8 = 0x19;
const LV_COLOR_FORMAT_ARGB8888: u8 = 0x10;
const LV_COLOR_FORMAT_XRGB8888: u8 = 0x11;
const LV_IMAGE_FLAGS_COMPRESSED: u16 = 0x0008;
const LV_IMAGE_COMPRESS_NONE: u32 = 0;
const LV_IMAGE_COMPRESS_LZ4: u32 = 2;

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

/// Physical framebuffer metadata.
#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
pub struct FbInfo {
    pub xres: u32,
    pub yres: u32,
    pub line_length: u32,
    pub bits_per_pixel: u32,
    pub smem_len: usize,
}

/// Memory-mapped Linux `/dev/fb0` handle with RAII cleanup.
pub struct FbDevice {
    _file: File,
    info: FbInfo,
    map_ptr: *mut u8,
    map_len: usize,
}

impl FbDevice {
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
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
                io::ErrorKind::InvalidData,
                "invalid framebuffer geometry",
            ));
        }

        let map_ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                map_len,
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
            info: FbInfo {
                xres: vinfo.xres,
                yres: vinfo.yres,
                line_length: finfo.line_length,
                bits_per_pixel: vinfo.bits_per_pixel,
                smem_len: map_len,
            },
            map_ptr: map_ptr.cast::<u8>(),
            map_len,
        })
    }

    #[allow(dead_code)]
    pub fn info(&self) -> FbInfo {
        self.info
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

impl Drop for FbDevice {
    fn drop(&mut self) {
        if !self.map_ptr.is_null() && self.map_len > 0 {
            unsafe {
                libc::munmap(self.map_ptr.cast::<libc::c_void>(), self.map_len);
            }
        }
    }
}

/// Software ARGB8888 pixel buffer in logical display orientation.
#[derive(Clone, Debug)]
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

    /// Draw centered 8×16 bitmap text with integer scaling (`scale >= 1`) and optional rounded pill background.
    pub fn draw_text_centered(
        &mut self,
        center_y: u32,
        scale: u32,
        fg_argb: u32,
        bg_argb: Option<u32>,
        text: &str,
    ) {
        let scale = scale.max(1);
        let char_w = 8 * scale;
        let char_h = 16 * scale;
        let glyphs: Vec<u8> = text
            .bytes()
            .map(|b| if (0x20..=0x7e).contains(&b) { b } else { b'?' })
            .collect();
        if glyphs.is_empty() {
            return;
        }
        let text_w = (glyphs.len() as u32) * char_w;
        let start_x = self.width.saturating_sub(text_w) / 2;
        let start_y = center_y.saturating_sub(char_h / 2);

        if let Some(bg) = bg_argb {
            let pad_x = 12 * scale;
            let pad_y = 4 * scale;
            let rx = start_x.saturating_sub(pad_x);
            let ry = start_y.saturating_sub(pad_y);
            let rw = text_w + pad_x * 2;
            let rh = char_h + pad_y * 2;
            self.fill_rect(rx, ry, rw, rh, bg);
        }

        for (ci, ch) in glyphs.iter().enumerate() {
            let gx = start_x + (ci as u32) * char_w;
            let bitmap = glyph_8x16(*ch);
            for (row, &bits) in bitmap.iter().enumerate() {
                for col in 0..8u32 {
                    if (bits & (0x80 >> col)) != 0 {
                        self.fill_rect(
                            gx + col * scale,
                            start_y + (row as u32) * scale,
                            scale,
                            scale,
                            fg_argb,
                        );
                    }
                }
            }
        }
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
fn glyph_8x16(ch: u8) -> [u8; 16] {
    match ch {
        b' ' => [0; 16],
        b'.' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x18, 0, 0, 0],
        b',' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x18, 0x18, 0x30, 0, 0],
        b':' => [0, 0, 0, 0, 0, 0x18, 0x18, 0, 0, 0, 0x18, 0x18, 0, 0, 0, 0],
        b'-' => [0, 0, 0, 0, 0, 0, 0, 0x7e, 0, 0, 0, 0, 0, 0, 0, 0],
        b'_' => [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xff, 0, 0],
        b'/' => [0, 0, 0x06, 0x0c, 0x0c, 0x18, 0x18, 0x30, 0x30, 0x60, 0x60, 0xc0, 0, 0, 0, 0],
        b'&' => [0, 0, 0x38, 0x6c, 0x6c, 0x38, 0x76, 0xdc, 0xcc, 0xcc, 0xcc, 0x76, 0, 0, 0, 0],
        b'!' => [0, 0, 0x18, 0x3c, 0x3c, 0x3c, 0x18, 0x18, 0x18, 0, 0x18, 0x18, 0, 0, 0, 0],
        b'(' => [0, 0, 0x0c, 0x18, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x18, 0x0c, 0, 0, 0, 0],
        b')' => [0, 0, 0x30, 0x18, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x0c, 0x18, 0x30, 0, 0, 0, 0],
        b'%' => [0, 0, 0x62, 0x64, 0x08, 0x10, 0x20, 0x4c, 0x8c, 0, 0, 0, 0, 0, 0, 0],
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
        _ => [0, 0, 0x7e, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x81, 0x7e, 0, 0, 0, 0, 0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotate270_matches_lvgl_mapping() {
        // Logical 4x2 -> physical 2x4
        let src = vec![
            1, 2, 3, 4, // y = 0
            5, 6, 7, 8, // y = 1
        ];
        let mut dst = vec![0u32; 8];
        blit_pixels_rotated(&src, 4, 2, &mut dst, 2, 4, 2, 270, None);
        // For x=0: (dx = 1-y) -> y=1 at dx=0 (5), y=0 at dx=1 (1)
        assert_eq!(dst, vec![5, 1, 6, 2, 7, 3, 8, 4]);
    }

    #[test]
    fn lvgl_v9_lz4_decode_roundtrip() {
        // Construct a 2x1 ARGB8888 compressed LVGL v9 image:
        // raw = [B,G,R,A, B,G,R,A] = [0x11,0x22,0x33,0xff, 0x44,0x55,0x66,0x80]
        // LZ4 literal token 0x80 (8 literals, 0 match) + 8 bytes
        let raw = [0x11u8, 0x22, 0x33, 0xff, 0x44, 0x55, 0x66, 0x80];
        let mut blob = Vec::new();
        blob.extend_from_slice(&[LV_IMAGE_HEADER_MAGIC, LV_COLOR_FORMAT_ARGB8888]);
        blob.extend_from_slice(&LV_IMAGE_FLAGS_COMPRESSED.to_le_bytes());
        blob.extend_from_slice(&2u16.to_le_bytes()); // w=2
        blob.extend_from_slice(&1u16.to_le_bytes()); // h=1
        blob.extend_from_slice(&8u16.to_le_bytes()); // stride=8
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
    }

    #[test]
    fn dirty_rect_270_only_updates_strip() {
        let mut canvas = Canvas::new_filled(8, 4, 0xff00_0000);
        canvas.fill_rect(2, 2, 4, 2, 0xffff_ffff);
        let mut dst = vec![0x1111_1111u32; 4 * 8];
        blit_pixels_rotated(&canvas.pixels, 8, 4, &mut dst, 4, 8, 4, 270, Some((2, 2, 4, 2)));
        // Rows dy < 2 or dy >= 6 must be untouched
        assert!(dst[0..8].iter().all(|&p| p == 0x1111_1111));
        assert!(dst[24..32].iter().all(|&p| p == 0x1111_1111));
        // Inside strip at x=2 (dy=2), y=2 (dx=1) and y=3 (dx=0) should be white
        assert_eq!(dst[2 * 4], 0xffff_ffff);
        assert_eq!(dst[2 * 4 + 1], 0xffff_ffff);
        assert_eq!(dst[2 * 4 + 2], 0x1111_1111);
    }
}
