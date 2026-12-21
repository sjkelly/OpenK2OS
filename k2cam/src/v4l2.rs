#![allow(non_camel_case_types)]

use std::ffi::CString;
use std::io;
use std::mem::{self, MaybeUninit};
use std::ptr;

const V4L2_BUF_TYPE_VIDEO_CAPTURE: u32 = 1;
const V4L2_MEMORY_MMAP: u32 = 1;
const V4L2_FIELD_NONE: u32 = 1;
const V4L2_PIX_FMT_H264: u32 = u32::from_le_bytes(*b"H264");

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
    // Matches v4l2_window pointer alignment (4 bytes on ARM32, 8 bytes on 64-bit).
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
    // Matches union { __u32 offset; unsigned long userptr; struct v4l2_plane *planes; __s32 fd; }
    m_offset: usize,
    length: u32,
    reserved2: u32,
    request_fd_or_reserved: i32,
}

// Compile-time ABI guards against Linux 5.4 <linux/videodev2.h> on both 32-bit and 64-bit.
#[cfg(target_pointer_width = "64")]
const _: () = {
    assert!(mem::size_of::<V4l2Format>() == 208);
    assert!(mem::size_of::<V4l2StreamParm>() == 204);
    assert!(mem::size_of::<V4l2RequestBuffers>() == 20);
    assert!(mem::size_of::<V4l2Buffer>() == 88);
};

#[cfg(target_pointer_width = "32")]
const _: () = {
    assert!(mem::size_of::<V4l2Format>() == 204);
    assert!(mem::size_of::<V4l2StreamParm>() == 204);
    assert!(mem::size_of::<V4l2RequestBuffers>() == 20);
    assert!(mem::size_of::<V4l2Buffer>() == 68);
};

const VIDIOC_S_FMT: libc::c_ulong = iowr::<V4l2Format>(b'V', 5);
const VIDIOC_REQBUFS: libc::c_ulong = iowr::<V4l2RequestBuffers>(b'V', 8);
const VIDIOC_QUERYBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 9);
const VIDIOC_QBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 15);
const VIDIOC_DQBUF: libc::c_ulong = iowr::<V4l2Buffer>(b'V', 17);
const VIDIOC_STREAMON: libc::c_ulong = iow::<i32>(b'V', 18);
const VIDIOC_STREAMOFF: libc::c_ulong = iow::<i32>(b'V', 19);
const VIDIOC_S_PARM: libc::c_ulong = iowr::<V4l2StreamParm>(b'V', 22);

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

pub struct V4l2H264Capture {
    fd: libc::c_int,
    buffers: Vec<MmapBuf>,
    streaming: bool,
    pub actual_width: u32,
    pub actual_height: u32,
    pub actual_fps: u32,
}

impl V4l2H264Capture {
    pub fn open(device: &str, width: u32, height: u32, fps: u32) -> io::Result<Self> {
        let cpath = CString::new(device)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid device path"))?;
        let fd = unsafe { libc::open(cpath.as_ptr(), libc::O_RDWR | libc::O_NONBLOCK) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        let mut cap = Self {
            fd,
            buffers: Vec::new(),
            streaming: false,
            actual_width: width,
            actual_height: height,
            actual_fps: fps,
        };

        // 1. Negotiate hardware H.264 format
        let mut fmt: V4l2Format = unsafe { MaybeUninit::zeroed().assume_init() };
        fmt.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix = V4l2PixFormat {
            width,
            height,
            pixelformat: V4L2_PIX_FMT_H264,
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
        xioctl(cap.fd, VIDIOC_S_FMT, &mut fmt)?;
        let pix = unsafe { fmt.fmt.pix };
        if pix.pixelformat != V4L2_PIX_FMT_H264 {
            return Err(io::Error::new(
                io::ErrorKind::Unsupported,
                format!("camera did not accept H264 format (got 0x{:08x})", pix.pixelformat),
            ));
        }
        cap.actual_width = pix.width;
        cap.actual_height = pix.height;

        // 2. Request frame rate (best-effort; some UVC drivers clamp to nearest supported interval)
        let mut parm: V4l2StreamParm = unsafe { MaybeUninit::zeroed().assume_init() };
        parm.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe = V4l2Fract {
            numerator: 1,
            denominator: fps.max(1),
        };
        if xioctl(cap.fd, VIDIOC_S_PARM, &mut parm).is_ok() {
            let tpf = unsafe { parm.parm.capture.timeperframe };
            if tpf.numerator > 0 && tpf.denominator > 0 {
                cap.actual_fps = (tpf.denominator / tpf.numerator).max(1);
            }
        }

        // 3. Request 4 MMAP kernel buffers
        let mut req: V4l2RequestBuffers = unsafe { MaybeUninit::zeroed().assume_init() };
        req.count = 4;
        req.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        xioctl(cap.fd, VIDIOC_REQBUFS, &mut req)?;
        if req.count < 2 {
            return Err(io::Error::new(
                io::ErrorKind::OutOfMemory,
                "v4l2 allocated fewer than 2 buffers",
            ));
        }

        // 4. Query, mmap, and queue each buffer
        for idx in 0..req.count {
            let mut buf: V4l2Buffer = unsafe { MaybeUninit::zeroed().assume_init() };
            buf.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = idx;
            xioctl(cap.fd, VIDIOC_QUERYBUF, &mut buf)?;

            let ptr = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    buf.length as usize,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    cap.fd,
                    buf.m_offset as libc::off_t,
                )
            };
            if ptr == libc::MAP_FAILED {
                return Err(io::Error::last_os_error());
            }
            cap.buffers.push(MmapBuf {
                ptr,
                len: buf.length as usize,
            });
            xioctl(cap.fd, VIDIOC_QBUF, &mut buf)?;
        }

        // 5. Start streaming
        let mut typ = V4L2_BUF_TYPE_VIDEO_CAPTURE as i32;
        xioctl(cap.fd, VIDIOC_STREAMON, &mut typ)?;
        cap.streaming = true;
        Ok(cap)
    }

    /// Wait up to `timeout_ms` for the next H.264 access unit.
    /// Returns `Ok(None)` on poll timeout so caller can check stop/idle state.
    pub fn next_frame(&mut self, timeout_ms: i32) -> io::Result<Option<Vec<u8>>> {
        let mut pfd = libc::pollfd {
            fd: self.fd,
            events: libc::POLLIN,
            revents: 0,
        };
        let rc = unsafe { libc::poll(&mut pfd, 1, timeout_ms) };
        if rc == 0 {
            return Ok(None);
        }
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.raw_os_error() == Some(libc::EINTR) {
                return Ok(None);
            }
            return Err(err);
        }

        let mut buf: V4l2Buffer = unsafe { MaybeUninit::zeroed().assume_init() };
        buf.typ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        match xioctl(self.fd, VIDIOC_DQBUF, &mut buf) {
            Ok(()) => {}
            Err(e) if e.raw_os_error() == Some(libc::EAGAIN) => return Ok(None),
            Err(e) => return Err(e),
        }

        let idx = buf.index as usize;
        let used = (buf.bytesused as usize).min(self.buffers[idx].len);
        let data = if used > 0 {
            let slice =
                unsafe { std::slice::from_raw_parts(self.buffers[idx].ptr as *const u8, used) };
            Some(slice.to_vec())
        } else {
            None
        };

        xioctl(self.fd, VIDIOC_QBUF, &mut buf)?;
        Ok(data)
    }
}

impl Drop for V4l2H264Capture {
    fn drop(&mut self) {
        if self.streaming {
            let mut typ = V4L2_BUF_TYPE_VIDEO_CAPTURE as i32;
            let _ = xioctl(self.fd, VIDIOC_STREAMOFF, &mut typ);
            self.streaming = false;
        }
        for b in &self.buffers {
            unsafe {
                libc::munmap(b.ptr, b.len);
            }
        }
        self.buffers.clear();
        unsafe {
            libc::close(self.fd);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ioctl_numbers_match_linux_videodev2() {
        #[cfg(target_pointer_width = "64")]
        {
            assert_eq!(VIDIOC_S_FMT, 0xc0d05605);
            assert_eq!(VIDIOC_S_PARM, 0xc0cc5616);
            assert_eq!(VIDIOC_REQBUFS, 0xc0145608);
            assert_eq!(VIDIOC_QUERYBUF, 0xc0585609);
            assert_eq!(VIDIOC_QBUF, 0xc058560f);
            assert_eq!(VIDIOC_DQBUF, 0xc0585611);
            assert_eq!(VIDIOC_STREAMON, 0x40045612);
            assert_eq!(VIDIOC_STREAMOFF, 0x40045613);
        }
        #[cfg(target_pointer_width = "32")]
        {
            assert_eq!(VIDIOC_S_FMT, 0xc0cc5605);
            assert_eq!(VIDIOC_S_PARM, 0xc0cc5616);
            assert_eq!(VIDIOC_REQBUFS, 0xc0145608);
            assert_eq!(VIDIOC_QUERYBUF, 0xc0445609);
            assert_eq!(VIDIOC_QBUF, 0xc044560f);
            assert_eq!(VIDIOC_DQBUF, 0xc0445611);
            assert_eq!(VIDIOC_STREAMON, 0x40045612);
            assert_eq!(VIDIOC_STREAMOFF, 0x40045613);
        }
    }

    #[test]
    fn open_rejects_invalid_and_non_v4l2_paths() {
        assert_eq!(
            V4l2H264Capture::open("/dev/video\0bad", 640, 480, 15).err().unwrap().kind(),
            io::ErrorKind::InvalidInput
        );
        assert!(V4l2H264Capture::open("/dev/nonexistent_k2cam_v4l2", 640, 480, 15).is_err());
        assert!(V4l2H264Capture::open("/dev/null", 640, 480, 15).is_err());
    }
}
