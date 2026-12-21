//! Primary and Secondary Multi-MCU Clock Synchronization (`klippy/clocksync.py` port).
//!
//! All MCU tick timestamps use `u64` / `i64` arithmetic so 32-bit ARMv7
//! (`armv7-unknown-linux-musleabihf`) never truncates 64-bit extended clocks.

use std::sync::{Arc, RwLock};

pub const RTT_AGE: f64 = 0.000_010 / (60.0 * 60.0);
pub const DECAY: f64 = 1.0 / 30.0;
pub const TRANSMIT_EXTRA: f64 = 0.001;
pub const CLOCK_POLL_INTERVAL: f64 = 0.9839;
pub const INITIAL_CLOCK_SAMPLES: usize = 8;

/// Clock estimate parameters fed directly into
/// `k2chelper::serialqueue_set_clock_est(sq, est_freq, conv_time, conv_clock)`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClockEstimateUpdate {
    pub est_freq: f64,
    pub conv_time: f64,
    pub conv_clock: u64,
}

/// Primary MCU clock synchronization (`ClockSync` in `klippy/clocksync.py`).
#[derive(Debug, Clone)]
pub struct ClockSync {
    pub mcu_freq: f64,
    pub last_clock: u64,
    /// `(sample_time, clock_avg, est_freq)`
    pub clock_est: (f64, f64, f64),
    pub min_half_rtt: f64,
    pub min_rtt_time: f64,
    pub time_avg: f64,
    pub time_variance: f64,
    pub clock_avg: f64,
    pub clock_covariance: f64,
    pub prediction_variance: f64,
    pub last_prediction_time: f64,
    pub queries_pending: u32,
    pub initialized: bool,
}

impl Default for ClockSync {
    fn default() -> Self {
        Self::new()
    }
}

impl ClockSync {
    pub fn new() -> Self {
        Self {
            mcu_freq: 1.0,
            last_clock: 0,
            clock_est: (0.0, 0.0, 0.0),
            min_half_rtt: 999_999_999.9,
            min_rtt_time: 0.0,
            time_avg: 0.0,
            time_variance: 0.0,
            clock_avg: 0.0,
            clock_covariance: 0.0,
            prediction_variance: 0.0,
            last_prediction_time: 0.0,
            queries_pending: 0,
            initialized: false,
        }
    }

    /// Initialize clock state from `get_uptime` -> `uptime high=%u clock=%u`.
    pub fn initialize_from_uptime(
        &mut self,
        mcu_freq: f64,
        high: u32,
        clock: u32,
        sent_time: f64,
    ) -> ClockEstimateUpdate {
        let freq = if mcu_freq > 0.0 { mcu_freq } else { 1.0 };
        self.mcu_freq = freq;
        self.last_clock = ((high as u64) << 32) | (clock as u64);
        self.clock_avg = self.last_clock as f64;
        self.time_avg = sent_time;
        self.clock_est = (self.time_avg, self.clock_avg, freq);
        self.prediction_variance = (0.001 * freq) * (0.001 * freq);
        self.min_half_rtt = 999_999_999.9;
        self.min_rtt_time = 0.0;
        self.time_variance = 0.0;
        self.clock_covariance = 0.0;
        self.last_prediction_time = 0.0;
        self.queries_pending = 0;
        self.initialized = true;
        ClockEstimateUpdate {
            est_freq: freq,
            conv_time: self.time_avg + TRANSMIT_EXTRA,
            conv_clock: self.last_clock,
        }
    }

    /// Initialize clock state for `/dev/null` or debug file-output mode (`connect_file`).
    pub fn initialize_file(&mut self, mcu_freq: f64, now_monotonic: f64, pace: bool) -> ClockEstimateUpdate {
        let freq = if mcu_freq > 0.0 { mcu_freq } else { 1.0 };
        self.mcu_freq = freq;
        self.last_clock = 0;
        self.clock_est = (now_monotonic, 0.0, freq);
        self.time_avg = now_monotonic;
        self.clock_avg = 0.0;
        self.queries_pending = 0;
        self.initialized = true;
        let sq_freq = if pace { freq } else { 1.0e12 };
        ClockEstimateUpdate {
            est_freq: sq_freq,
            conv_time: now_monotonic,
            conv_clock: 0,
        }
    }

    /// Reset `last_prediction_time` during the 8 initial bootstrap `get_clock` queries
    /// (`clocksync.py:43`: `self.last_prediction_time = -9999.`).
    #[inline]
    pub fn prepare_bootstrap_sample(&mut self) {
        self.last_prediction_time = -9999.0;
    }

    /// Record that a `get_clock` query has been dispatched on the wire.
    #[inline]
    pub fn note_query_sent(&mut self) {
        self.queries_pending = self.queries_pending.saturating_add(1);
    }

    /// Process an incoming `clock clock=%u` response (`_handle_clock` in `klippy/clocksync.py`).
    ///
    /// Returns `Some(ClockEstimateUpdate)` when the linear regression updated and
    /// `serialqueue_set_clock_est` should be updated, or `None` if `sent_time == 0.0`
    /// or the sample was rejected as a transient latency outlier.
    pub fn handle_clock(
        &mut self,
        clock32: u32,
        sent_time: f64,
        receive_time: f64,
    ) -> Option<ClockEstimateUpdate> {
        self.queries_pending = 0;

        // Extend 32-bit MCU clock monotonically to 64-bit (`(params['clock'] - last_clock) & 0xffffffff`),
        // accounting for any full `2^32` wrap (`~35.79s` @ `120 MHz`) if host polling was delayed.
        let last_clock = self.last_clock;
        let mut clock = last_clock.wrapping_add((clock32.wrapping_sub(last_clock as u32)) as u64);
        if sent_time > 0.0 && self.clock_est.0 > 0.0 && self.mcu_freq > 1.0 {
            let dt = sent_time - self.clock_est.0;
            if dt > 20.0 {
                let expected = self.clock_est.1 + dt * self.mcu_freq;
                while (clock as f64) + 2_147_483_648.0 < expected {
                    clock = clock.wrapping_add(1u64 << 32);
                }
            }
        }
        self.last_clock = clock;

        if sent_time <= 0.0 {
            return None;
        }
        let half_rtt = 0.5 * (receive_time - sent_time).max(0.0);
        let aged_rtt = (sent_time - self.min_rtt_time) * RTT_AGE;
        if half_rtt < self.min_half_rtt + aged_rtt {
            self.min_half_rtt = half_rtt;
            self.min_rtt_time = sent_time;
        }

        // Filter out samples that are extreme outliers
        let exp_clock = (sent_time - self.time_avg) * self.clock_est.2 + self.clock_avg;
        let clock_f = clock as f64;
        let clock_diff = clock_f - exp_clock;
        let clock_diff2 = clock_diff * clock_diff;
        let min_outlier_thresh2 = (0.000_500 * self.mcu_freq) * (0.000_500 * self.mcu_freq);
        if clock_diff2 > 25.0 * self.prediction_variance && clock_diff2 > min_outlier_thresh2 {
            if clock_f > exp_clock && sent_time < self.last_prediction_time + 10.0 {
                return None;
            }
            self.prediction_variance = (0.001 * self.mcu_freq) * (0.001 * self.mcu_freq);
        } else {
            self.last_prediction_time = sent_time;
            self.prediction_variance =
                (1.0 - DECAY) * (self.prediction_variance + clock_diff2 * DECAY);
        }

        // Add clock and sent_time to exponential-decay linear regression
        let diff_sent_time = sent_time - self.time_avg;
        self.time_avg += DECAY * diff_sent_time;
        self.time_variance =
            (1.0 - DECAY) * (self.time_variance + diff_sent_time * diff_sent_time * DECAY);

        let diff_clock = clock_f - self.clock_avg;
        self.clock_avg += DECAY * diff_clock;
        self.clock_covariance =
            (1.0 - DECAY) * (self.clock_covariance + diff_sent_time * diff_clock * DECAY);

        let raw_freq = if self.time_variance > 1.0e-18 {
            self.clock_covariance / self.time_variance
        } else {
            self.mcu_freq
        };
        let min_freq = (0.5 * self.mcu_freq).max(1.0);
        let max_freq = (1.5 * self.mcu_freq).max(min_freq);
        let new_freq = if raw_freq.is_finite() {
            raw_freq.clamp(min_freq, max_freq)
        } else {
            self.mcu_freq.max(1.0)
        };
        let pred_stddev = self.prediction_variance.max(0.0).sqrt();
        let conv_time = self.time_avg + TRANSMIT_EXTRA;
        let conv_clock = (self.clock_avg - 3.0 * pred_stddev).max(0.0) as u64;
        self.clock_est = (self.time_avg + self.min_half_rtt, self.clock_avg, new_freq);

        Some(ClockEstimateUpdate {
            est_freq: new_freq,
            conv_time,
            conv_clock,
        })
    }

    #[inline]
    pub fn print_time_to_clock(&self, print_time: f64) -> u64 {
        (print_time * self.mcu_freq).max(0.0) as u64
    }

    #[inline]
    pub fn clock_to_print_time(&self, clock: u64) -> f64 {
        (clock as f64) / self.mcu_freq
    }

    #[inline]
    pub fn seconds_to_clock(&self, time: f64) -> u64 {
        (time * self.mcu_freq).max(0.0) as u64
    }

    #[inline]
    pub fn get_clock(&self, eventtime: f64) -> u64 {
        let (sample_time, clock, freq) = self.clock_est;
        (clock + (eventtime - sample_time) * freq).max(0.0) as u64
    }

    #[inline]
    pub fn estimate_clock_systime(&self, reqclock: u64) -> f64 {
        let (sample_time, clock, freq) = self.clock_est;
        if freq <= 0.0 {
            return sample_time;
        }
        ((reqclock as f64) - clock) / freq + sample_time
    }

    #[inline]
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.clock_to_print_time(self.get_clock(eventtime))
    }

    /// Convert a 32-bit MCU clock reading (which may be slightly behind OR ahead of `last_clock`)
    /// into a signed-nearest 64-bit extended MCU clock (`clocksync.py:clock32_to_clock64`).
    #[inline]
    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        let last_clock = self.last_clock;
        let diff32 = clock32.wrapping_sub(last_clock as u32) as i32;
        (last_clock as i64).wrapping_add(diff32 as i64).max(0) as u64
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.queries_pending <= 4
    }

    #[inline]
    pub fn calibrate_clock(&self, _print_time: f64, _eventtime: f64) -> (f64, f64) {
        (0.0, self.mcu_freq)
    }

    pub fn dump_debug(&self) -> String {
        let (sample_time, clock, freq) = self.clock_est;
        format!(
            "clocksync state: mcu_freq={} last_clock={} clock_est=({:.3} {} {:.3}) min_half_rtt={:.6} min_rtt_time={:.3} time_avg={:.3}({:.3}) clock_avg={:.3}({:.3}) pred_variance={:.3}",
            self.mcu_freq as i64,
            self.last_clock,
            sample_time,
            clock as i64,
            freq,
            self.min_half_rtt,
            self.min_rtt_time,
            self.time_avg,
            self.time_variance,
            self.clock_avg,
            self.clock_covariance,
            self.prediction_variance,
        )
    }

    pub fn stats(&self, _eventtime: f64) -> String {
        format!("freq={}", self.clock_est.2 as i64)
    }
}

/// Secondary MCU clock synchronization (`SecondarySync` in `klippy/clocksync.py`),
/// aligning a secondary MCU (`nozzle_mcu`, `leveling_mcu`) to the primary MCU's `print_time`.
#[derive(Debug, Clone)]
pub struct SecondarySync {
    pub inner: ClockSync,
    pub main_sync: Arc<RwLock<ClockSync>>,
    /// `(adjusted_offset, adjusted_freq)` fed into `k2chelper::steppersync_set_time`
    pub clock_adj: (f64, f64),
    pub last_sync_time: f64,
}

impl SecondarySync {
    pub fn new(main_sync: Arc<RwLock<ClockSync>>) -> Self {
        Self {
            inner: ClockSync::new(),
            main_sync,
            clock_adj: (0.0, 1.0),
            last_sync_time: 0.0,
        }
    }

    /// Initialize `clock_adj` after both primary and secondary `ClockSync` have completed
    /// their initial `get_uptime` + 8× `get_clock` bootstrap (`SecondarySync.connect`).
    pub fn finish_connect(&mut self, curtime: f64) -> (f64, f64) {
        let freq = self.inner.mcu_freq;
        self.clock_adj = (0.0, freq);
        let main_print_time = {
            let main = self.main_sync.read().unwrap();
            main.estimated_print_time(curtime)
        };
        let local_print_time = self.inner.estimated_print_time(curtime);
        self.clock_adj = (main_print_time - local_print_time, freq);
        self.calibrate_clock(0.0, curtime)
    }

    pub fn initialize_file(
        &mut self,
        mcu_freq: f64,
        now_monotonic: f64,
        pace: bool,
    ) -> ClockEstimateUpdate {
        let upd = self.inner.initialize_file(mcu_freq, now_monotonic, pace);
        self.clock_adj = (0.0, self.inner.mcu_freq);
        upd
    }

    #[inline]
    pub fn print_time_to_clock(&self, print_time: f64) -> u64 {
        let (adjusted_offset, adjusted_freq) = self.clock_adj;
        ((print_time - adjusted_offset) * adjusted_freq).max(0.0) as u64
    }

    #[inline]
    pub fn clock_to_print_time(&self, clock: u64) -> f64 {
        let (adjusted_offset, adjusted_freq) = self.clock_adj;
        (clock as f64) / adjusted_freq + adjusted_offset
    }

    #[inline]
    pub fn seconds_to_clock(&self, time: f64) -> u64 {
        self.inner.seconds_to_clock(time)
    }

    #[inline]
    pub fn get_clock(&self, eventtime: f64) -> u64 {
        self.inner.get_clock(eventtime)
    }

    #[inline]
    pub fn estimate_clock_systime(&self, reqclock: u64) -> f64 {
        self.inner.estimate_clock_systime(reqclock)
    }

    #[inline]
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.clock_to_print_time(self.get_clock(eventtime))
    }

    #[inline]
    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        self.inner.clock32_to_clock64(clock32)
    }

    #[inline]
    pub fn is_active(&self) -> bool {
        self.inner.is_active()
    }

    /// Reconcile oscillator drift between primary MCU and this secondary MCU so
    /// their `print_time` converges smoothly at `sync2_print_time` (`SecondarySync.calibrate_clock`).
    pub fn calibrate_clock(&mut self, print_time: f64, eventtime: f64) -> (f64, f64) {
        let (ser_time, ser_clock, ser_freq, main_mcu_freq) = {
            let main = self.main_sync.read().unwrap();
            let (st, sc, sf) = main.clock_est;
            (st, sc, sf, main.mcu_freq)
        };
        if ser_freq <= 0.0 || main_mcu_freq <= 0.0 {
            return self.clock_adj;
        }
        let est_main_clock = (eventtime - ser_time) * ser_freq + ser_clock;
        let est_print_time = est_main_clock / main_mcu_freq;

        let sync1_print_time = print_time.max(est_print_time);
        let sync2_print_time = (sync1_print_time + 4.0)
            .max(self.last_sync_time)
            .max(print_time + 2.5 * (print_time - est_print_time));

        let sync2_main_clock = sync2_print_time * main_mcu_freq;
        let sync2_sys_time = ser_time + (sync2_main_clock - ser_clock) / ser_freq;

        let sync1_clock = self.print_time_to_clock(sync1_print_time) as f64;
        let sync2_clock = self.get_clock(sync2_sys_time) as f64;
        let dt = sync2_print_time - sync1_print_time;
        if dt <= 1.0e-9 {
            return self.clock_adj;
        }
        let adjusted_freq = (sync2_clock - sync1_clock) / dt;
        if adjusted_freq <= 0.0 {
            return self.clock_adj;
        }
        let adjusted_offset = sync1_print_time - sync1_clock / adjusted_freq;
        self.clock_adj = (adjusted_offset, adjusted_freq);
        self.last_sync_time = sync2_print_time;
        self.clock_adj
    }

    pub fn dump_debug(&self) -> String {
        let (adj_off, adj_freq) = self.clock_adj;
        format!(
            "{} clock_adj=({:.3} {:.3})",
            self.inner.dump_debug(),
            adj_off,
            adj_freq
        )
    }

    pub fn stats(&self, eventtime: f64) -> String {
        format!(
            "{} adj={}",
            self.inner.stats(eventtime),
            self.clock_adj.1 as i64
        )
    }
}

/// Unified primary-or-secondary clock synchronizer stored on each `Mcu`.
#[derive(Debug, Clone)]
pub enum McuClockSync {
    Primary(Arc<RwLock<ClockSync>>),
    Secondary(Arc<RwLock<SecondarySync>>),
}

impl McuClockSync {
    pub fn new_primary() -> Self {
        Self::Primary(Arc::new(RwLock::new(ClockSync::new())))
    }

    pub fn new_secondary(primary: Arc<RwLock<ClockSync>>) -> Self {
        Self::Secondary(Arc::new(RwLock::new(SecondarySync::new(primary))))
    }

    pub fn mcu_freq(&self) -> f64 {
        match self {
            Self::Primary(p) => p.read().unwrap().mcu_freq,
            Self::Secondary(s) => s.read().unwrap().inner.mcu_freq,
        }
    }

    pub fn print_time_to_clock(&self, print_time: f64) -> u64 {
        match self {
            Self::Primary(p) => p.read().unwrap().print_time_to_clock(print_time),
            Self::Secondary(s) => s.read().unwrap().print_time_to_clock(print_time),
        }
    }

    pub fn clock_to_print_time(&self, clock: u64) -> f64 {
        match self {
            Self::Primary(p) => p.read().unwrap().clock_to_print_time(clock),
            Self::Secondary(s) => s.read().unwrap().clock_to_print_time(clock),
        }
    }

    pub fn seconds_to_clock(&self, secs: f64) -> u64 {
        match self {
            Self::Primary(p) => p.read().unwrap().seconds_to_clock(secs),
            Self::Secondary(s) => s.read().unwrap().seconds_to_clock(secs),
        }
    }

    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        match self {
            Self::Primary(p) => p.read().unwrap().estimated_print_time(eventtime),
            Self::Secondary(s) => s.read().unwrap().estimated_print_time(eventtime),
        }
    }

    pub fn get_clock(&self, eventtime: f64) -> u64 {
        match self {
            Self::Primary(p) => p.read().unwrap().get_clock(eventtime),
            Self::Secondary(s) => s.read().unwrap().get_clock(eventtime),
        }
    }

    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        match self {
            Self::Primary(p) => p.read().unwrap().clock32_to_clock64(clock32),
            Self::Secondary(s) => s.read().unwrap().clock32_to_clock64(clock32),
        }
    }

    pub fn is_active(&self) -> bool {
        match self {
            Self::Primary(p) => p.read().unwrap().is_active(),
            Self::Secondary(s) => s.read().unwrap().is_active(),
        }
    }

    pub fn calibrate_clock(&self, print_time: f64, eventtime: f64) -> (f64, f64) {
        match self {
            Self::Primary(p) => p.read().unwrap().calibrate_clock(print_time, eventtime),
            Self::Secondary(s) => s.write().unwrap().calibrate_clock(print_time, eventtime),
        }
    }

    pub fn note_query_sent(&self) {
        match self {
            Self::Primary(p) => p.write().unwrap().note_query_sent(),
            Self::Secondary(s) => s.write().unwrap().inner.note_query_sent(),
        }
    }

    pub fn handle_clock(
        &self,
        clock32: u32,
        sent_time: f64,
        receive_time: f64,
    ) -> Option<ClockEstimateUpdate> {
        match self {
            Self::Primary(p) => p.write().unwrap().handle_clock(clock32, sent_time, receive_time),
            Self::Secondary(s) => {
                s.write()
                    .unwrap()
                    .inner
                    .handle_clock(clock32, sent_time, receive_time)
            }
        }
    }

    pub fn stats(&self, eventtime: f64) -> String {
        match self {
            Self::Primary(p) => p.read().unwrap().stats(eventtime),
            Self::Secondary(s) => s.read().unwrap().stats(eventtime),
        }
    }

    pub fn dump_debug(&self) -> String {
        match self {
            Self::Primary(p) => p.read().unwrap().dump_debug(),
            Self::Secondary(s) => s.read().unwrap().dump_debug(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_primary_clocksync_wraparound_outlier_and_secondary_sync() {
        let freq = 120_000_000.0; // Real K2 GD32F303 120 MHz clock!
        let true_freq = 120_001_800.0; // +15 ppm crystal offset

        let main = Arc::new(RwLock::new(ClockSync::new()));
        let t0 = 100.0;
        // Start just below 2^32 wraparound boundary
        let init_clock: u64 = 0xffff_0000;
        {
            let mut m = main.write().unwrap();
            let upd = m.initialize_from_uptime(freq, 0, init_clock as u32, t0);
            assert_eq!(upd.conv_clock, init_clock);
        }

        // Feed 25 clock samples spaced by 0.05s crossing 2^32 into high=1
        // (`init_clock` was sampled at `t0 + half_rtt`, so sample `i` at `st + half_rtt` advances by `(st - t0) * true_freq`)
        for i in 1..=25 {
            let st = t0 + (i as f64) * 0.050;
            let rt = st + 0.000_600; // 600 us RTT
            let true_clk = init_clock + (((st - t0) * true_freq) as u64);
            let mut m = main.write().unwrap();
            if i <= 8 {
                m.prepare_bootstrap_sample();
            }
            let upd = m.handle_clock(true_clk as u32, st, rt);
            assert!(upd.is_some());
        }

        {
            let mut m = main.write().unwrap();
            assert!(m.last_clock > 0x1_0000_0000, "must cross 32-bit wrap");
            assert!(
                (m.clock_est.2 - true_freq).abs() < 25_000.0,
                "estimated freq {} should track {}",
                m.clock_est.2,
                true_freq
            );

            // Inject an extreme +50ms outlier clock jump at st_bad = t0 + 1.30 (+0.050s after sample 25 + 0.050s spike) -> must be rejected (None)
            let st_bad = t0 + 1.30;
            let outlier_clk = m.last_clock + (0.100 * true_freq) as u64;
            let rejected = m.handle_clock(outlier_clk as u32, st_bad, st_bad + 0.055);
            assert!(rejected.is_none(), "extreme outlier must be filtered");

            // Check signed clock32_to_clock64 behind & ahead of last_clock
            let behind = m.last_clock - 5000;
            let ahead = m.last_clock + 5000;
            assert_eq!(m.clock32_to_clock64(behind as u32), behind);
            assert_eq!(m.clock32_to_clock64(ahead as u32), ahead);

            // Check is_active timeout threshold (<= 4)
            for _ in 0..4 {
                m.note_query_sent();
            }
            assert!(m.is_active());
            m.note_query_sent();
            assert!(!m.is_active());
        }

        // Now test SecondarySync (`nozzle_mcu` @ 120 MHz - 20 ppm with different boot uptime)
        let mut sec = SecondarySync::new(Arc::clone(&main));
        let sec_true_freq = 119_997_600.0;
        let sec_init_clock: u64 = 50_000_000;
        sec.inner
            .initialize_from_uptime(freq, 0, sec_init_clock as u32, t0);
        for i in 1..=20 {
            let st = t0 + (i as f64) * 0.050;
            let rt = st + 0.000_500;
            let clk = sec_init_clock + (((st + 0.000_250 - t0) * sec_true_freq) as u64);
            if i <= 8 {
                sec.inner.prepare_bootstrap_sample();
            }
            assert!(sec.inner.handle_clock(clk as u32, st, rt).is_some());
        }

        let curtime = t0 + 1.1;
        let (adj_off, adj_freq) = sec.finish_connect(curtime);
        assert!(adj_off.is_finite() && adj_freq > 119_000_000.0 && adj_freq < 121_000_000.0);

        // At sync2_print_time, primary and secondary print_time -> sys_time estimates must match closely!
        let target_pt = sec.last_sync_time;
        let main_clk = main.read().unwrap().print_time_to_clock(target_pt);
        let main_sys = main.read().unwrap().estimate_clock_systime(main_clk);
        let sec_clk = sec.print_time_to_clock(target_pt);
        let sec_sys = sec.estimate_clock_systime(sec_clk);
        assert!(
            (main_sys - sec_sys).abs() < 1.0e-4,
            "secondary sync mismatch: main_sys={main_sys} vs sec_sys={sec_sys}"
        );
    }
}
