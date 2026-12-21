mod config;
mod h264;
mod hub;
mod rtc;
mod v4l2;
mod whep;

use std::net::TcpListener;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use str0m::crypto::from_feature_flags;

use crate::config::Config;
use crate::hub::CameraHub;

static STOP_SIGNAL: AtomicBool = AtomicBool::new(false);

extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_SIGNAL.store(true, Ordering::SeqCst);
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

pub fn cli_main_args(args: Vec<String>) -> i32 {
    if args.len() == 2 && (args[1] == "--version" || args[1] == "-V") {
        println!("k2cam {}", env!("CARGO_PKG_VERSION"));
        return 0;
    }

    let cfg = match Config::from_args(&args) {
        Ok(c) => c,
        Err(msg) => {
            eprintln!("{msg}");
            return 2;
        }
    };

    STOP_SIGNAL.store(false, Ordering::SeqCst);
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
            return 1;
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
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cli_main_args_version_bad_args_and_bind_error() {
        let s = |v: &[&str]| v.iter().map(|x| (*x).to_string()).collect::<Vec<_>>();
        assert_eq!(cli_main_args(s(&["k2cam", "--version"])), 0);
        assert_eq!(cli_main_args(s(&["k2cam", "-V"])), 0);
        assert_eq!(cli_main_args(s(&["k2cam", "--bogus"])), 2);

        let occupied = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = occupied.local_addr().unwrap().to_string();
        assert_eq!(cli_main_args(s(&["k2cam", "--listen", &addr])), 1);
        handle_signal(libc::SIGTERM);
        assert!(STOP_SIGNAL.load(Ordering::SeqCst));
        STOP_SIGNAL.store(false, Ordering::SeqCst);
    }
}
