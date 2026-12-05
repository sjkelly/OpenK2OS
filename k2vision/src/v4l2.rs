#![allow(non_camel_case_types)]

use std::ffi::CString;
use std::io;
use std::mem::{self, MaybeUninit};
use std::ptr;

const V4L2_BUF_TYPE_VIDEO_CAPTURE: u32 = 1;
const V4L2_MEMORY_MMAP: u32 = 1;
const V4L2_FIELD_NONE: u32 = 1;
const V4L2_PIX_FMT_MJPEG: u32 = u32::from_le_bytes(*b"MJPG");

// Standard V4L2 user/camera control IDs
pub const V4L2_CID_BRIGHTNESS: u32 = 0x0098_0900;
pub const V4L2_CID_CONTRAST: u32 = 0x0098_0901;
pub const V4L2_CID_GAIN: u32 = 0x0098_0913;
pub const V4L2_CID_EXPOSURE_AUTO: u32 = 0x009a_0901;
pub const V4L2_CID_EXPOSURE_ABSOLUTE: u32 = 0x009a_0902;
pub const V4L2_EXPOSURE_MANUAL: i32 = 1;
pub const V4L2_EXPOSURE_APERTURE_PRIORITY: i32 = 3;

const IOC_NRBITS: u32 = 8;
const IOC_TYPEBITS: u32 = 8;
const IOC_SIZEBITS: u32 = 14;
const IOC_NRSHIFT: u32 = 0;
const IOC_TYPESHIFT: u32 = IOC_NRSHIFT + IOC_NRBITS;
const IOC_SIZESHIFT: u32 = IOC_TYPESHIFT + IOC_TYPEBITS;
const IOC_DIRSHIFT: u32 = IOC_SIZESHIFT + IOC_SIZEBITS;
const IOC_WRITE: u32 = 1;
const IOC_READ: u32 = 2;

const fn ioc(dir: u32, ty: u8, nr: u8, size: usize) -> libc::c_ulong {
    (((dir) << IOC_DIRSHIFT)
        | ((ty as u32) << IOC_TYPESHIFT)
        | ((nr as u32) << IOC_NRSHIFT)
        | ((size as u32) << IOC_SIZESHIFT)) as libc::c_ulong
}

const fn iow<T>(ty: u8, nr: u8) -> libc::c_ulong {
    ioc(IOC_WRITE, ty, nr, mem::size_of::<T>())
}

const fn iowr<T>(ty: u8, nr: u8) -> libc::c_ulong {
    ioc(IOC_READ | IOC_WRITE, ty, nr, mem::size_of::<T>())
}

// Kernel ABI timeval for Linux 5.4 V4L2 ioctls: always two c_long fields
// (32-bit on ARM32 even under musl 1.2 time64, 64-bit on x86_64/aarch64).
#[repr(C)]
#[derive(Copy, Clone)]
struct KernelTimeval {
    tv_sec: libc::c_long,
    tv_usec: libc::c_long,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct V4l2PixFormat {
    width: u32,
    height: u32,
    pixelformat: u32,
    field: u32,
    bytesperline: u32,
    sizeimage: u32,
    colorspace: u32,
    priv_: u32,
    flags: u32,
    ycbcr_enc: u32,
    quantization: u32,
    xfer_func: u32,
}

#[repr(C)]
union V4l2FormatUnion {
    pix: V4l2PixFormat,
    _align_ptr: usize,
    raw_data: [u8; 200],
}

#[repr(C)]
struct V4l2Format {
    typ: u32,
    fmt: V4l2FormatUnion,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct V4l2Fract {
    numerator: u32,
    denominator: u32,
}

#[repr(C)]
#[derive(Copy, Clone)]
struct V4l2CaptureParm {
    capability: u32,
    capturemode: u32,
    timeperframe: V4l2Fract,
    extendedmode: u32,
    readbuffers: u32,
    reserved: [u32; 4],
}

#[repr(C)]
union V4l2StreamParmUnion {
    capture: V4l2CaptureParm,
    raw_data: [u8; 200],
}

#[repr(C)]
struct V4l2StreamParm {
    typ: u32,
    parm: V4l2StreamParmUnion,
}

#[repr(C)]
struct V4l2RequestBuffers {
    count: u32,
    typ: u32,
    memory: u32,
    capabilities: u32,
    reserved: [u32; 1],
}

#[repr(C)]
#[derive(Copy, Clone)]
struct V4l2Timecode {
    typ: u32,
    flags: u32,
    frames: u8,
    seconds: u8,
    minutes: u8,
    hours: u8,
    userbits: [u8; 4],
}

#[repr(C)]
struct V4l2Buffer {
    index: u32,
    typ: u32,
    bytesused: u32,
    flags: u32,
    field: u32,
    timestamp: KernelTimeval,
    timecode: V4l2Timecode,
    sequence: u32,
    memory: u32,
    m_offset: usize,
    length: u32,
    reserved2: u32,
    request_fd_or_reserved: i32,
}

#[repr(C)]
struct V4l2Control {
    id: u32,
    value: i32,
}

// Compile-time ABI guards matching Linux 5.4 <linux/videodev2.h> on 32-bit and 64-bit.
#[cfg(target_pointer_width = "64")]
const _: () = {
    assert!(mem::size_of::<V4l2Format>() == 208);
    assert!(mem::size_of::<V4l2StreamParm>() == 204);
    assert!(mem::size_of::<V4l2RequestBuffers>() == 20);
    assert!(mem::size_of::<V4l2Buffer>() == 88);
    assert!(mem::size_of::<V4l2Control>() == 8);
};

#[cfg(target_pointer_width = "32")]
const _: () = {
    assert!(mem::size_of::<V4l2Format>() == 204);
    assert!(mem::size_of::<V4l2StreamParm>() == 204);
    assert!(mem::size_of::<V4l2RequestBuffers>() == 20);
    assert!(mem::size_of::<V4l2Buffer>() == 68);
    assert!(mem::size_of::<V4l2Control>() == 8);
};

const VIDIOC_S_FMT: libc::c_ulong = iowr::<V4l2Format>(b'V', 5);
const VIDIOC_REQBUFS: libc::c_ulong = iowr::<V4l2RequestBuffers>(b'V', 8);
const VIDIOC_QUERYBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 9);
const VIDIOC_QBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 15);
const VIDIOC_DQBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 17);
const VIDIOC_STREAMON: libc::c_ulong = iow::<i32>(b'V', 18);
const VIDIOC_STREAMOFF: libc::c_ulong = iow::<i32>(b'V', 19);
const VIDIOC_S_PARM: libc::c_ulong = iowr::<V4l2StreamParm>(b'V', 22);
const VIDIOC_S_CTRL: libc::c_ulong = iowr::<V4l2Control>(b'V', 28);

fn xioctl<T>(fd: libc::c_int, req: libc::c_ulong, arg: *mut T) -> io::Result<()> {
    loop {
        #[cfg(target_env = "musl")]
        let rc = unsafe { libc::ioctl(fd, req as libc::c_int, arg) };
        #[cfg(not(target_env = "musl"))]
        let rc = unsafe { libc::ioctl(fd, req, arg) };
        if rc == 0 {
            return Ok(());
        }
        let err = io::Error::last_os_error();
        if err.raw_os_error() == Some(libc::EINTR) {
            continue;
        }
        return Err(err);
    }
}

struct MmapBuf {
    ptr: *mut libc::c_void,
    len: usize,
}

impl Drop for MmapBuf {
    fn drop(&mut self) {
        if !self.ptr.is_null() && self.ptr != libc::MAP_FAILED {
            unsafe {
                libc::munmap(self.ptr, self.len);
            }
        }
    }
}

#[derive(Debug, Clone)]
pub struct CaptureOptions {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
    pub warmup_frames: u32,
    pub timeout_ms: i32,
    pub exposure: Option<i32>,
    pub brightness: Option<i32>,
    pub contrast: Option<i32>,
    pub gain: Option<i32>,
}

impl Default for CaptureOptions {
    fn default() -> Self {
        Self {
            width: 1600,
            height: 1200,
            fps: 5,
            warmup_frames: 5,
            timeout_ms: 4000,
            exposure: None,
            brightness: None,
            contrast: None,
            gain: None,
        }
    }
}

pub struct CapturedFrame {
    pub width: u32,
    pub height: u32,
    pub mjpeg: Vec<u8>,
}

pub struct MjpegCamera {
    fd: libc::c_int,
    width: u32,
    height: u32,
    bufs: Vec<MmapBuf>,
    streaming: bool,
}

impl MjpegCamera {
    pub fn open(device: &str, opts: &CaptureOptions) -> io::Result<Self> {
        let c_dev = CString::new(device)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid device path"))?;
        let fd = unsafe { libc::open(c_dev.as_ptr(), libc::O_RDWR | libc::O_NONBLOCK) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut cam = Self {
            fd,
            width: opts.width,
            height: opts.height,
            bufs: Vec::new(),
            streaming: false,
        };

        // Optional manual controls (best-effort; some UVC cameras reject individual controls).
        if let Some(exp) = opts.exposure {
            let _ = cam.set_ctrl(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
            let _ = cam.set_ctrl(V4L2_CID_EXPOSURE_ABSOLUTE, exp);
        } else {
            let _ = cam.set_ctrl(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_APERTURE_PRIORITY);
        }
        if let Some(b) = opts.brightness {
            let _ = cam.set_ctrl(V4L2_CID_BRIGHTNESS, b);
        }
        if let Some(c) = opts.contrast {
            let _ = cam.set_ctrl(V4L2_CID_CONTRAST, c);
        }
        if let Some(g) = opts.gain {
            let _ = cam.set_ctrl(V4L2_CID_GAIN, g);
        }

        // Negotiate MJPG format
        let mut fmt: V4l2Format = unsafe { mem::zeroed() };
        fmt.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix = V4l2PixFormat {
            width: opts.width,
            height: opts.height,
            pixelformat: V4L2_PIX_FMT_MJPEG,
            field: V4L2_FIELD_NONE,
            bytesperline: 0,
            sizeimage: 0,
            colorspace: 0,
            priv_: 0,
            flags: 0,
            ycbcr_enc: 0,
            quantization: 0,
            xfer_func: 0,
        };
        xioctl(fd, VIDIOC_S_FMT, &mut fmt)?;
        let pix = unsafe { fmt.fmt.pix };
        if pix.pixelformat != V4L2_PIX_FMT_MJPEG {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                format!(
                    "device {} did not accept MJPG pixel format (got 0x{:08x})",
                    device, pix.pixelformat
                ),
            ));
        }
        cam.width = pix.width;
        cam.height = pix.height;

        // Frame rate (best-effort)
        if opts.fps > 0 {
            let mut parm: V4l2StreamParm = unsafe { mem::zeroed() };
            parm.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            parm.parm.capture.timeperframe = V4l2Fract {
                numerator: 1,
                denominator: opts.fps,
            };
            let _ = xioctl(fd, VIDIOC_S_PARM, &mut parm);
        }

        // Request 4 mmap buffers
        let mut req: V4l2RequestBuffers = unsafe { mem::zeroed() };
        req.count = 4;
        req.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        xioctl(fd, VIDIOC_REQBUFS, &mut req)?;
        if req.count == 0 {
            return Err(io::Error::new(
                io::ErrorKind::Other,
                "V4L2 allocated 0 capture buffers",
            ));
        }

        for idx in 0..req.count {
            let mut buf: V4l2Buffer = unsafe { mem::zeroed() };
            buf.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = idx;
            xioctl(fd, VIDIOC_QUERYBUF, &mut buf)?;
            let ptr = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    buf.length as usize,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    fd,
                    buf.m_offset as libc::off_t,
                )
            };
            if ptr == libc::MAP_FAILED {
                return Err(io::Error::last_os_error());
            }
            cam.bufs.push(MmapBuf {
                ptr,
                len: buf.length as usize,
            });
            xioctl(fd, VIDIOC_QBUF, &mut buf)?;
        }

        let mut btype = V4L2_BUF_TYPE_VIDEO_CAPTURE as i32;
        xioctl(fd, VIDIOC_STREAMON, &mut btype)?;
        cam.streaming = true;
        Ok(cam)
    }

    fn set_ctrl(&self, id: u32, value: i32) -> io::Result<()> {
        let mut ctrl = V4l2Control { id, value };
        xioctl(self.fd, VIDIOC_S_CTRL, &mut ctrl)
    }

    fn poll_readable(&self, timeout_ms: i32) -> io::Result<()> {
        let mut pfd = libc::pollfd {
            fd: self.fd,
            events: libc::POLLIN,
            revents: 0,
        };
        loop {
            let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
            if rc > 0 {
                return Ok(());
            }
            if rc == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "timed out waiting for V4L2 MJPEG frame",
                ));
            }
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            return Err(err);
        }
    }

    /// Capture one MJPEG frame after discarding `warmup_frames` frames for AE settling.
    pub fn grab_mjpeg(&mut self, warmup_frames: u32, timeout_ms: i32) -> io::Result<CapturedFrame> {
        let total = warmup_frames + 1;
        let mut out = Vec::new();
        for i in 0..total {
            self.poll_readable(timeout_ms)?;
            let mut buf: V4l2Buffer = unsafe { MaybeUninit::zeroed().assume_init() };
            buf.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            xioctl(self.fd, VIDIOC_DQBUF, &mut buf)?;
            let idx = buf.index as usize;
            let used = (buf.bytesused as usize).min(self.bufs[idx].len);
            if i + 1 == total {
                let slice =
                    unsafe { std::slice::from_raw_parts(self.bufs[idx].ptr as *const u8, used) };
                out.extend_from_slice(slice);
            }
            xioctl(self.fd, VIDIOC_QBUF, &mut buf)?;
        }
        if out.len() < 4 || out[0] != 0xFF || out[1] != 0xD8 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                format!("captured frame is not a valid JPEG (len={})", out.len()),
            ));
        }
        Ok(CapturedFrame {
            width: self.width,
            height: self.height,
            mjpeg: out,
        })
    }
}

impl Drop for MjpegCamera {
    fn drop(&mut self) {
        if self.streaming {
            let mut btype = V4L2_BUF_TYPE_VIDEO_CAPTURE as i32;
            let _ = xioctl(self.fd, VIDIOC_STREAMOFF, &mut btype);
            self.streaming = false;
        }
        self.bufs.clear();
        if self.fd >= 0 {
            unsafe {
                libc::close(self.fd);
            }
            self.fd = -1;
        }
    }
}
