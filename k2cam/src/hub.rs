use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Condvar, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crate::config::Config;
use crate::h264::{inspect_access_unit, prepare_frame};
use crate::v4l2::V4l2H264Capture;

const REOPEN_COOLDOWN: Duration = Duration::from_millis(1500);
const FRAME_QUEUE_CAP: usize = 4;

#[derive(Clone)]
pub struct Frame {
    pub data: Arc<[u8]>,
    pub captured_at: Instant,
    pub pts_90khz: u64,
    pub is_keyframe: bool,
}

struct Subscriber {
    id: u64,
    tx: SyncSender<Frame>,
    cancel: Arc<AtomicBool>,
}

struct HubState {
    subs: Vec<Subscriber>,
    snap_waiters: Vec<SyncSender<Arc<[u8]>>>,
    last_keyframe: Option<Frame>,
    last_active: Option<Instant>,
    shutdown: bool,
}

pub struct CameraHub {
    cfg: Config,
    state: Mutex<HubState>,
    wake: Condvar,
    next_id: AtomicU64,
}

pub struct Subscription {
    pub id: u64,
    pub rx: Receiver<Frame>,
    pub cancel: Arc<AtomicBool>,
    hub: Arc<CameraHub>,
}

impl Drop for Subscription {
    fn drop(&mut self) {
        self.hub.unsubscribe(self.id);
    }
}

impl CameraHub {
    pub fn new(cfg: Config) -> Arc<Self> {
        Arc::new(Self {
            cfg,
            state: Mutex::new(HubState {
                subs: Vec::new(),
                snap_waiters: Vec::new(),
                last_keyframe: None,
                last_active: None,
                shutdown: false,
            }),
            wake: Condvar::new(),
            next_id: AtomicU64::new(1),
        })
    }

    /// Subscribe a new viewer. If at `max_viewers`, cancels and evicts the oldest
    /// viewer so Mainsail page switches (dashboard -> fullscreen) never fail.
    pub fn subscribe(self: &Arc<Self>) -> Subscription {
        let id = self.next_id.fetch_add(1, Ordering::Relaxed);
        let (tx, rx) = mpsc::sync_channel(FRAME_QUEUE_CAP);
        let cancel = Arc::new(AtomicBool::new(false));
        {
            let mut st = self.state.lock().unwrap();
            while st.subs.len() >= self.cfg.max_viewers {
                let oldest = st.subs.remove(0);
                oldest.cancel.store(true, Ordering::SeqCst);
            }
            st.subs.push(Subscriber {
                id,
                tx,
                cancel: Arc::clone(&cancel),
            });
            st.last_active = Some(Instant::now());
            self.wake.notify_all();
        }
        Subscription {
            id,
            rx,
            cancel,
            hub: Arc::clone(self),
        }
    }

    pub fn unsubscribe(&self, id: u64) {
        let mut st = self.state.lock().unwrap();
        let before = st.subs.len();
        st.subs.retain(|s| s.id != id);
        if before > 0 && st.subs.is_empty() {
            st.last_active = Some(Instant::now());
            self.wake.notify_all();
        }
    }

    pub fn cancel_session(&self, id: u64) -> bool {
        let st = self.state.lock().unwrap();
        if let Some(sub) = st.subs.iter().find(|s| s.id == id) {
            sub.cancel.store(true, Ordering::SeqCst);
            true
        } else {
            false
        }
    }

    pub fn has_session(&self, id: u64) -> bool {
        let st = self.state.lock().unwrap();
        st.subs.iter().any(|s| s.id == id)
    }

    /// Capture a single self-contained Annex-B H.264 IDR keyframe (SPS + PPS + IDR)
    /// without evicting or disturbing any active WebRTC viewer.
    pub fn snapshot_keyframe(&self, timeout: Duration) -> Option<Arc<[u8]>> {
        let rx = {
            let mut st = self.state.lock().unwrap();
            if st.shutdown {
                return None;
            }
            if let Some(ref kf) = st.last_keyframe {
                if kf.captured_at.elapsed() <= Duration::from_millis(500) {
                    return Some(Arc::clone(&kf.data));
                }
            }
            let (tx, rx) = mpsc::sync_channel(1);
            st.snap_waiters.push(tx);
            st.last_active = Some(Instant::now());
            self.wake.notify_all();
            rx
        };
        rx.recv_timeout(timeout).ok()
    }

    pub fn shutdown(&self) {
        let mut st = self.state.lock().unwrap();
        st.shutdown = true;
        for sub in &st.subs {
            sub.cancel.store(true, Ordering::SeqCst);
        }
        st.subs.clear();
        st.snap_waiters.clear();
        self.wake.notify_all();
    }

    fn should_capture(&self, st: &HubState, now: Instant) -> bool {
        if st.shutdown {
            return false;
        }
        if !st.subs.is_empty() || !st.snap_waiters.is_empty() {
            return true;
        }
        if self.cfg.idle_timeout_secs == 0 {
            return false;
        }
        match st.last_active {
            Some(t) => now.saturating_duration_since(t) < Duration::from_secs(self.cfg.idle_timeout_secs),
            None => false,
        }
    }

    pub(crate) fn broadcast(&self, frame: Frame) {
        let mut st = self.state.lock().unwrap();
        if frame.is_keyframe {
            st.last_keyframe = Some(frame.clone());
            for tx in st.snap_waiters.drain(..) {
                let _ = tx.try_send(Arc::clone(&frame.data));
            }
        }
        st.subs.retain(|sub| match sub.tx.try_send(frame.clone()) {
            Ok(()) | Err(TrySendError::Full(_)) => true,
            Err(TrySendError::Disconnected(_)) => false,
        });
        if !st.subs.is_empty() {
            st.last_active = Some(Instant::now());
        }
    }

    pub fn spawn_capture(self: &Arc<Self>) -> thread::JoinHandle<()> {
        let hub = Arc::clone(self);
        thread::spawn(move || hub.capture_loop())
    }

    fn capture_loop(&self) {
        let mut last_close: Option<Instant> = None;

        loop {
            // 1. Sleep with zero open V4L2 fd (0 USB IRQs/s) until a viewer or snapshot request arrives.
            {
                let mut st = self.state.lock().unwrap();
                while !st.shutdown && st.subs.is_empty() && st.snap_waiters.is_empty() {
                    st = self.wake.wait(st).unwrap();
                }
                if st.shutdown {
                    return;
                }
            }

            // 2. Respect USB camera reopen cooldown so uvcvideo never wedges.
            if let Some(closed_at) = last_close {
                let elapsed = closed_at.elapsed();
                if elapsed < REOPEN_COOLDOWN {
                    thread::sleep(REOPEN_COOLDOWN - elapsed);
                }
            }

            // Re-check demand after cooldown.
            {
                let st = self.state.lock().unwrap();
                if !self.should_capture(&st, Instant::now()) {
                    continue;
                }
            }

            // 3. Open V4L2 H.264 stream.
            let mut cap = match V4l2H264Capture::open(
                &self.cfg.device,
                self.cfg.width,
                self.cfg.height,
                self.cfg.fps,
            ) {
                Ok(c) => {
                    eprintln!(
                        "k2cam: opened {} H264 {}x{} @ {}fps",
                        self.cfg.device, c.actual_width, c.actual_height, c.actual_fps
                    );
                    c
                }
                Err(e) => {
                    eprintln!("k2cam: failed to open {}: {e}; retrying in 2s", self.cfg.device);
                    thread::sleep(Duration::from_secs(2));
                    continue;
                }
            };

            let stream_start = Instant::now();
            let mut cached_sps: Option<Vec<u8>> = None;
            let mut cached_pps: Option<Vec<u8>> = None;

            loop {
                let active = {
                    let st = self.state.lock().unwrap();
                    self.should_capture(&st, Instant::now())
                };
                if !active {
                    eprintln!(
                        "k2cam: idle for {}s with 0 viewers, closing camera",
                        self.cfg.idle_timeout_secs
                    );
                    break;
                }

                match cap.next_frame(200) {
                    Ok(Some(raw)) => {
                        let now = Instant::now();
                        let info = inspect_access_unit(&raw);
                        if let Some(sps) = &info.sps {
                            cached_sps = Some(sps.clone());
                        }
                        if let Some(pps) = &info.pps {
                            cached_pps = Some(pps.clone());
                        }
                        let data = prepare_frame(
                            &raw,
                            &info,
                            cached_sps.as_deref(),
                            cached_pps.as_deref(),
                        );
                        let elapsed = now.saturating_duration_since(stream_start);
                        let pts_90khz =
                            ((elapsed.as_nanos() * 90_000) / 1_000_000_000) as u64;
                        self.broadcast(Frame {
                            data,
                            captured_at: now,
                            pts_90khz,
                            is_keyframe: info.has_idr,
                        });
                    }
                    Ok(None) => {}
                    Err(e) => {
                        eprintln!("k2cam: capture error on {}: {e}; reopening", self.cfg.device);
                        break;
                    }
                }
            }

            drop(cap);
            last_close = Some(Instant::now());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn evicts_oldest_viewer_past_cap_and_tracks_idle() {
        let cfg = Config {
            max_viewers: 2,
            idle_timeout_secs: 10,
            ..Config::default()
        };
        let hub = CameraHub::new(cfg);

        let s1 = hub.subscribe();
        let s2 = hub.subscribe();
        assert!(!s1.cancel.load(Ordering::SeqCst));
        assert!(!s2.cancel.load(Ordering::SeqCst));

        // Third viewer evicts s1
        let s3 = hub.subscribe();
        assert!(s1.cancel.load(Ordering::SeqCst));
        assert!(!s2.cancel.load(Ordering::SeqCst));
        assert!(!s3.cancel.load(Ordering::SeqCst));
        assert!(hub.has_session(s2.id));
        assert!(hub.has_session(s3.id));
        assert!(!hub.has_session(s1.id));

        drop(s1);
        drop(s2);
        drop(s3);
        let st = hub.state.lock().unwrap();
        assert!(st.subs.is_empty());
        assert!(hub.should_capture(&st, Instant::now()));
        assert!(!hub.should_capture(&st, Instant::now() + Duration::from_secs(11)));
    }

    #[test]
    fn snapshot_keyframe_cancel_broadcast_and_shutdown_paths() {
        let cfg = Config {
            max_viewers: 2,
            idle_timeout_secs: 0,
            ..Config::default()
        };
        let hub = CameraHub::new(cfg);
        assert!(!hub.cancel_session(999));

        // idle_timeout_secs == 0 and no waiters/subs -> should_capture is false
        {
            let st = hub.state.lock().unwrap();
            assert!(!hub.should_capture(&st, Instant::now()));
        }

        // Timeout waiting for keyframe when none is broadcast
        assert!(hub.snapshot_keyframe(Duration::from_millis(20)).is_none());

        // Non-keyframe does not satisfy snapshot waiters
        let hub_bg = Arc::clone(&hub);
        let t = thread::spawn(move || {
            thread::sleep(Duration::from_millis(15));
            hub_bg.broadcast(Frame {
                data: Arc::from(&[0x00, 0x00, 0x00, 0x01, 0x41][..]),
                captured_at: Instant::now(),
                pts_90khz: 100,
                is_keyframe: false,
            });
            thread::sleep(Duration::from_millis(15));
            hub_bg.broadcast(Frame {
                data: Arc::from(&[0x00, 0x00, 0x00, 0x01, 0x65][..]),
                captured_at: Instant::now(),
                pts_90khz: 200,
                is_keyframe: true,
            });
        });
        let kf = hub.snapshot_keyframe(Duration::from_secs(1)).unwrap();
        assert_eq!(&kf[..], &[0x00, 0x00, 0x00, 0x01, 0x65]);
        t.join().unwrap();

        // Cached recent keyframe returns immediately
        let cached = hub.snapshot_keyframe(Duration::from_millis(1)).unwrap();
        assert_eq!(&cached[..], &kf[..]);

        // Cancel active session + fill queue to hit TrySendError::Full
        let sub_full = hub.subscribe();
        assert!(hub.cancel_session(sub_full.id));
        assert!(sub_full.cancel.load(Ordering::SeqCst));
        for pts in 0..(FRAME_QUEUE_CAP + 2) {
            hub.broadcast(Frame {
                data: Arc::from(&[1u8][..]),
                captured_at: Instant::now(),
                pts_90khz: pts as u64,
                is_keyframe: false,
            });
        }
        assert!(hub.has_session(sub_full.id));

        // Disconnected receiver is pruned on broadcast
        let (tx, rx) = mpsc::sync_channel(1);
        drop(rx);
        hub.state.lock().unwrap().subs.push(Subscriber {
            id: 777,
            tx,
            cancel: Arc::new(AtomicBool::new(false)),
        });
        hub.broadcast(Frame {
            data: Arc::from(&[2u8][..]),
            captured_at: Instant::now(),
            pts_90khz: 99,
            is_keyframe: false,
        });
        assert!(!hub.has_session(777));

        // spawn_capture sleeps cleanly and exits on shutdown
        let cap_thread = hub.spawn_capture();
        thread::sleep(Duration::from_millis(20));
        hub.shutdown();
        cap_thread.join().unwrap();
        assert!(hub.snapshot_keyframe(Duration::from_millis(10)).is_none());
        assert!(!hub.should_capture(&hub.state.lock().unwrap(), Instant::now()));
    }

    #[test]
    fn should_capture_handles_none_last_active_and_waiters() {
        let hub = CameraHub::new(Config {
            idle_timeout_secs: 10,
            ..Config::default()
        });
        let mut st = hub.state.lock().unwrap();
        assert!(!hub.should_capture(&st, Instant::now()));
        let (tx, _rx) = mpsc::sync_channel(1);
        st.snap_waiters.push(tx);
        assert!(hub.should_capture(&st, Instant::now()));
    }
}
