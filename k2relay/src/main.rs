mod config;
mod link;
mod runner;
mod serial;

#[cfg(test)]
mod tests;

use std::env;
use std::os::unix::io::RawFd;
use std::process;
use std::sync::atomic::{AtomicBool, AtomicI32, Ordering};
use std::sync::Arc;
use std::time::Duration;

use crate::config::{Config, ParseOutcome};
use crate::link::{format_hhmmss, log_line, stderr_log_sink, Link, LinkStats};
use crate::runner::{RelayRunner, StopSignal};
use crate::serial::{drain_fds, open_gadget, open_raw};

static STOP_FLAG: AtomicBool = AtomicBool::new(false);
static STOP_PIPE_WR: AtomicI32 = AtomicI32::new(-1);

extern "C" fn handle_signal(_sig: libc::c_int) {
    STOP_FLAG.store(true, Ordering::SeqCst);
    let fd = STOP_PIPE_WR.load(Ordering::Acquire);
    if fd >= 0 {
        let byte: u8 = 1;
        unsafe {
            let _ = libc::write(fd, &byte as *const u8 as *const libc::c_void, 1);
        }
    }
}

fn install_signal_handlers() {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = handle_signal as *const () as libc::sighandler_t;
        libc::sigemptyset(&mut sa.sa_mask);
        sa.sa_flags = 0;
        libc::sigaction(libc::SIGTERM, &sa, std::ptr::null_mut());
        libc::sigaction(libc::SIGINT, &sa, std::ptr::null_mut());
    }
}

fn close_fds(fds: &[RawFd]) {
    for &fd in fds {
        if fd >= 0 {
            unsafe {
                libc::close(fd);
            }
        }
    }
}

fn run(cfg: Config) -> Result<(), String> {
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_IGN);
    }

    let mut opened_pairs: Vec<(RawFd, RawFd)> = Vec::with_capacity(cfg.pairs.len());
    let mut all_fds: Vec<RawFd> = Vec::with_capacity(cfg.pairs.len() * 2);

    for pair in &cfg.pairs {
        let gfd = open_raw(&pair.gadget, None).map_err(|e| {
            close_fds(&all_fds);
            format!("k2relay: failed to open gadget {}: {e}", pair.gadget)
        })?;
        all_fds.push(gfd);

        let ufd = open_raw(&pair.uart, Some(cfg.baud)).map_err(|e| {
            close_fds(&all_fds);
            format!(
                "k2relay: failed to open UART {} at {} baud: {e}",
                pair.uart, cfg.baud
            )
        })?;
        all_fds.push(ufd);

        opened_pairs.push((gfd, ufd));
    }

    let stale = drain_fds(&all_fds, Duration::from_millis(cfg.drain_ms));

    let log = stderr_log_sink();
    let pairs_desc: Vec<String> = cfg
        .pairs
        .iter()
        .map(|p| format!("{}<->{}", p.gadget, p.uart))
        .collect();
    let mut stale_desc = Vec::with_capacity(all_fds.len());
    for (idx, pair) in cfg.pairs.iter().enumerate() {
        stale_desc.push(format!("{}={}", pair.gadget, stale[idx * 2]));
        stale_desc.push(format!("{}={}", pair.uart, stale[idx * 2 + 1]));
    }
    log_line(
        &log,
        &format!(
            "relay up: {}; baud {}; discarded stale bytes {}\n",
            pairs_desc.join(", "),
            cfg.baud,
            stale_desc.join(" ")
        ),
    );

    let stop_bool = Arc::new(AtomicBool::new(false));
    let stop = Arc::new(
        StopSignal::with_external(Arc::clone(&stop_bool), Some(&STOP_FLAG)).map_err(|e| {
            close_fds(&all_fds);
            format!("k2relay: failed to create stop pipe: {e}")
        })?,
    );

    STOP_PIPE_WR.store(stop.write_fd(), Ordering::Release);
    install_signal_handlers();

    // If a signal arrived right as handlers were installed, propagate immediately.
    if STOP_FLAG.load(Ordering::SeqCst) {
        stop.trigger();
    }

    let write_timeout = Duration::from_millis(cfg.write_timeout_ms);
    let reopen_interval = Duration::from_millis(cfg.reopen_ms);

    let mut links = Vec::with_capacity(cfg.pairs.len());
    for (pair, (gfd, ufd)) in cfg.pairs.iter().zip(opened_pairs.into_iter()) {
        let stats = Arc::new(LinkStats::new(&pair.gadget, &pair.uart));
        links.push(Link::new(
            Some(gfd),
            ufd,
            stats,
            write_timeout,
            reopen_interval,
            open_gadget,
            Arc::clone(&log),
        ));
    }

    let runner = RelayRunner::spawn(links, Arc::clone(&stop), Arc::clone(&log))
        .map_err(|e| format!("k2relay: failed to spawn worker threads: {e}"))?;

    runner.wait_and_report(Duration::from_secs(cfg.stats_interval_secs));

    let final_report = runner.report();
    runner.shutdown();

    STOP_PIPE_WR.store(-1, Ordering::Release);
    let ts = format_hhmmss();
    let ts_str = std::str::from_utf8(&ts).unwrap_or("00:00:00");
    log_line(
        &log,
        &format!("{ts_str} k2relay: shutting down ({final_report})\n"),
    );

    Ok(())
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let cfg = match Config::from_args(&args) {
        Ok(ParseOutcome::Run(c)) => c,
        Ok(ParseOutcome::Help(msg)) => {
            println!("{msg}");
            process::exit(0);
        }
        Ok(ParseOutcome::Version(msg)) => {
            println!("{msg}");
            process::exit(0);
        }
        Err(msg) => {
            eprintln!("k2relay: {msg}");
            process::exit(2);
        }
    };

    if let Err(msg) = run(cfg) {
        eprintln!("{msg}");
        process::exit(1);
    }
}
