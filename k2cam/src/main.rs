mod config;
mod h264;
mod hub;
mod rtc;
mod v4l2;
mod whep;

use std::env;
use std::net::TcpListener;
use std::process;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use str0m::crypto::from_feature_flags;

use crate::config::Config;
use crate::hub::CameraHub;

static STOP_SIGNAL: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_SIGNAL.store(true, Ordering::SeqCst);
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let cfg = match Config::from_args(&args) {
        Ok(c) => c,
        Err(msg) => {
            eprintln!("{msg}");
            process::exit(2);
        }
    };

    from_feature_flags().install_process_default();

    // Pre-generate the shared self-signed DTLS certificate in the background at startup
    // so the first browser WHEP POST responds in milliseconds with zero keygen stall.
    std::thread::spawn(|| {
        let _ = rtc::shared_dtls_cert();
    });

    unsafe {
        libc::signal(libc::SIGTERM, handle_signal as *const () as libc::sighandler_t);
        libc::signal(libc::SIGINT, handle_signal as *const () as libc::sighandler_t);
    }

    let listener = match TcpListener::bind(&cfg.listen) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("k2cam: failed to bind {}: {e}", cfg.listen);
            process::exit(1);
        }
    };

    eprintln!(
        "k2cam: listening on {} (device {}, H264 {}x{} @ {}fps, max_viewers {}, idle {}s)",
        cfg.listen,
        cfg.device,
        cfg.width,
        cfg.height,
        cfg.fps,
        cfg.max_viewers,
        cfg.idle_timeout_secs
    );

    let hub = CameraHub::new(cfg);
    let capture_thread = hub.spawn_capture();

    whep::serve(listener, Arc::clone(&hub), || {
        STOP_SIGNAL.load(Ordering::Relaxed)
    });
    eprintln!("k2cam: shutting down");
    hub.shutdown();
    let _ = capture_thread.join();
}
