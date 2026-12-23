//! Clean-room implementations of Creality custom extensions (`z_align`/`finetuning`,
//! `fancheck`, `transparent_send`) plus Klipper `tmcuart` (K2 `F021` `PC1` TMC2208).

use crate::board::{BoardProfile, CLOCK_FREQ_HZ};
use crate::hal::McuHardware;
use crate::proto::ShutdownReason;

// ============================================================================
// 1. Z-Align & Finetuning (`config_z_align`, `query_z_align`, `query_finetuning`)
// ============================================================================

pub const Z_ALIGN_MAX_STEPPERS: usize = 4;
const Z_ALIGN_STATUS_PERIOD_TICKS: u32 = CLOCK_FREQ_HZ / 2; // 60,000,000 ticks = 500 ms

#[derive(Debug, Clone, Copy, Default)]
pub struct ZAlignAxis {
    pub zs_pin: u8,
    pub zd_pin: u8,
    pub zd_up: bool,
    pub saved_dir: bool,
    pub zes_pin: u8,
    pub zes_untrig: bool,
    pub step_cnt: u32,
    pub filter_cnt: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZAlignMode {
    Idle,
    QuickDown,
    RiseAfterQuick,
    SlowDown { pass: u8 },
    RiseBetweenSlow,
    Finetuning,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZAlignReport {
    Align { oid: u8, flag: i32, delta_error1: i32 },
    Finetuning { oid: u8, flag: i32, steps: u32 },
}

pub struct ZAlign {
    pub configured: bool,
    pub oid: u8,
    pub num_steppers: usize,
    pub axes: [ZAlignAxis; Z_ALIGN_MAX_STEPPERS],
    pub mode: ZAlignMode,
    pub timer_active: bool,
    pub waketime: u32,
    pub step_period: u32,
    pub quick_speed: u32,
    pub slow_speed: u32,
    pub rising_dist: u32,
    pub safe_dist: u32,
    pub filter_target: u8,
    pub trig_mask: u8,
    pub status_flag: u8,
    pub delta_error1: i32,
    pub ft_steps: u32,
    pub next_report_tick: u32,
    pub pending_step_tick: bool,
}

impl ZAlign {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            num_steppers: 0,
            axes: [ZAlignAxis {
                zs_pin: 0,
                zd_pin: 0,
                zd_up: false,
                saved_dir: false,
                zes_pin: 0,
                zes_untrig: false,
                step_cnt: 0,
                filter_cnt: 0,
            }; Z_ALIGN_MAX_STEPPERS],
            mode: ZAlignMode::Idle,
            timer_active: false,
            waketime: 0,
            step_period: 0,
            quick_speed: 0,
            slow_speed: 0,
            rising_dist: 0,
            safe_dist: 0,
            filter_target: 0,
            trig_mask: 0,
            status_flag: 0,
            delta_error1: 0,
            ft_steps: 0,
            next_report_tick: 0,
            pending_step_tick: false,
        }
    }

    pub fn config(&mut self, oid: u8) {
        *self = Self::new();
        self.configured = true;
        self.oid = oid;
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_axis<H: McuHardware>(
        &mut self,
        hw: &mut H,
        z_indx: u8,
        zs_pin: u8,
        zd_pin: u8,
        zd_up: u8,
        zes_pin: u8,
        zes_untrig: u8,
    ) -> Result<(), ShutdownReason> {
        let idx = z_indx as usize;
        if idx >= Z_ALIGN_MAX_STEPPERS {
            return Err(ShutdownReason::ZAlignTooManySteppers);
        }
        hw.gpio_config_output(zs_pin, false);
        let saved = hw.gpio_read_output(zd_pin);
        hw.gpio_config_output(zd_pin, saved);
        hw.gpio_config_input(zes_pin, 1);
        self.axes[idx] = ZAlignAxis {
            zs_pin,
            zd_pin,
            zd_up: zd_up != 0,
            saved_dir: saved,
            zes_pin,
            zes_untrig: zes_untrig != 0,
            step_cnt: 0,
            filter_cnt: 0,
        };
        if idx + 1 > self.num_steppers {
            self.num_steppers = idx + 1;
        }
        Ok(())
    }

    fn save_and_set_dirs<H: McuHardware>(&mut self, hw: &mut H, go_up: bool) {
        for ax in &mut self.axes[..self.num_steppers] {
            ax.saved_dir = hw.gpio_read_output(ax.zd_pin);
            hw.gpio_write(ax.zd_pin, if go_up { ax.zd_up } else { !ax.zd_up });
            ax.step_cnt = 0;
            ax.filter_cnt = 0;
        }
        self.trig_mask = 0;
    }

    fn set_dirs<H: McuHardware>(&mut self, hw: &mut H, go_up: bool) {
        for ax in &mut self.axes[..self.num_steppers] {
            hw.gpio_write(ax.zd_pin, if go_up { ax.zd_up } else { !ax.zd_up });
            ax.step_cnt = 0;
            ax.filter_cnt = 0;
        }
        self.trig_mask = 0;
    }

    fn restore_dirs<H: McuHardware>(&self, hw: &mut H) {
        for ax in &self.axes[..self.num_steppers] {
            hw.gpio_write(ax.zd_pin, ax.saved_dir);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn query_z_align<H: McuHardware>(
        &mut self,
        hw: &mut H,
        enable: u8,
        quick_speed: u32,
        slow_speed: u32,
        rising_dist: u32,
        filter_cnt: u8,
        safe_dist: u32,
    ) -> Result<Option<ZAlignReport>, ShutdownReason> {
        self.timer_active = false;
        self.pending_step_tick = false;
        if quick_speed == 0 || slow_speed == 0 || rising_dist == 0 || filter_cnt == 0 || safe_dist == 0 {
            return Err(ShutdownReason::QueryZAlignInvalid);
        }
        if enable != 1 {
            self.mode = ZAlignMode::Idle;
            self.status_flag = 0;
            return Ok(Some(ZAlignReport::Align {
                oid: self.oid,
                flag: 0,
                delta_error1: self.delta_error1,
            }));
        }
        self.quick_speed = quick_speed;
        self.slow_speed = slow_speed;
        self.rising_dist = rising_dist;
        self.filter_target = filter_cnt.max(1);
        self.safe_dist = safe_dist;
        self.delta_error1 = 0;
        self.status_flag = 0;
        self.step_period = quick_speed;
        self.save_and_set_dirs(hw, false);
        self.mode = ZAlignMode::QuickDown;
        let now = hw.clock_ticks();
        self.waketime = now.wrapping_add(self.step_period);
        self.next_report_tick = self.waketime.wrapping_add(Z_ALIGN_STATUS_PERIOD_TICKS);
        self.timer_active = true;
        Ok(None)
    }

    pub fn query_finetuning<H: McuHardware>(
        &mut self,
        hw: &mut H,
        enable: u8,
        speed: u32,
        max_dist: u32,
        filter_cnt: u8,
    ) -> Result<ZAlignReport, ShutdownReason> {
        self.timer_active = false;
        self.pending_step_tick = false;
        if speed == 0 || max_dist == 0 || filter_cnt == 0 {
            return Err(ShutdownReason::QueryFinetuningInvalid);
        }
        if enable != 1 {
            self.mode = ZAlignMode::Idle;
            self.status_flag = 0;
            return Ok(ZAlignReport::Finetuning {
                oid: self.oid,
                flag: 0,
                steps: 0,
            });
        }
        // Check if any endstop is already triggered before stepping.
        for ax in &self.axes[..self.num_steppers] {
            if hw.gpio_read_input(ax.zes_pin) != ax.zes_untrig {
                self.mode = ZAlignMode::Idle;
                self.status_flag = 1;
                return Ok(ZAlignReport::Finetuning {
                    oid: self.oid,
                    flag: 1,
                    steps: 0,
                });
            }
        }
        self.slow_speed = speed;
        self.step_period = speed;
        self.rising_dist = max_dist;
        self.filter_target = filter_cnt.max(1);
        self.ft_steps = 0;
        self.status_flag = 0;
        self.save_and_set_dirs(hw, false);
        self.mode = ZAlignMode::Finetuning;
        let now = hw.clock_ticks();
        self.waketime = now.wrapping_add(self.step_period);
        self.next_report_tick = self.waketime.wrapping_add(Z_ALIGN_STATUS_PERIOD_TICKS);
        self.timer_active = true;
        Ok(ZAlignReport::Finetuning {
            oid: self.oid,
            flag: 0,
            steps: 0,
        })
    }

    pub fn force_stop<H: McuHardware>(&mut self, hw: &mut H) {
        if self.mode != ZAlignMode::Idle {
            self.restore_dirs(hw);
        }
        self.mode = ZAlignMode::Idle;
        self.timer_active = false;
        self.pending_step_tick = false;
        self.trig_mask = 0;
        self.status_flag = 0;
    }

    /// Timer ISR callback: marks one step tick pending and re-arms timer.
    pub fn on_timer(&mut self) {
        if !self.timer_active || self.mode == ZAlignMode::Idle {
            self.timer_active = false;
            return;
        }
        self.waketime = self.waketime.wrapping_add(self.step_period);
        self.pending_step_tick = true;
    }

    /// Background task invoked from `sched_main`. Returns a status report when due or complete.
    pub fn poll<H: McuHardware>(&mut self, hw: &mut H) -> Option<ZAlignReport> {
        if !self.pending_step_tick {
            return None;
        }
        self.pending_step_tick = false;
        let n = self.num_steppers;

        match self.mode {
            ZAlignMode::Idle => return None,
            ZAlignMode::Finetuning => {
                for ax in &mut self.axes[..n] {
                    if ax.step_cnt >= self.rising_dist {
                        self.status_flag = 2;
                        self.restore_dirs(hw);
                        self.mode = ZAlignMode::Idle;
                        self.timer_active = false;
                        break;
                    }
                    let cur = hw.gpio_read_input(ax.zes_pin);
                    if cur == ax.zes_untrig {
                        hw.gpio_toggle(ax.zs_pin);
                        ax.filter_cnt = 0;
                        ax.step_cnt += 1;
                    } else {
                        ax.filter_cnt = ax.filter_cnt.saturating_add(1);
                        if ax.filter_cnt >= self.filter_target {
                            self.ft_steps = ax.step_cnt;
                            self.status_flag = 1;
                            self.restore_dirs(hw);
                            self.mode = ZAlignMode::Idle;
                            self.timer_active = false;
                            break;
                        }
                    }
                }
                let now = hw.clock_ticks();
                if self.status_flag != 0
                    || (self.next_report_tick.wrapping_sub(now) as i32) < 0
                {
                    let flag = self.status_flag as i32;
                    let steps = self.ft_steps;
                    self.status_flag = 0;
                    self.next_report_tick = now.wrapping_add(Z_ALIGN_STATUS_PERIOD_TICKS);
                    return Some(ZAlignReport::Finetuning {
                        oid: self.oid,
                        flag,
                        steps,
                    });
                }
                return None;
            }
            ZAlignMode::QuickDown | ZAlignMode::SlowDown { .. } => {
                let mut min_steps = u32::MAX;
                let mut max_steps = 0u32;
                for i in 0..n {
                    let ax = &mut self.axes[i];
                    let cur = hw.gpio_read_input(ax.zes_pin);
                    if cur == ax.zes_untrig {
                        hw.gpio_toggle(ax.zs_pin);
                        ax.step_cnt += 1;
                        self.trig_mask &= !(1u8 << i);
                        ax.filter_cnt = 0;
                    } else {
                        ax.filter_cnt = ax.filter_cnt.saturating_add(1);
                        if ax.filter_cnt >= self.filter_target {
                            self.trig_mask |= 1u8 << i;
                        }
                    }
                    min_steps = min_steps.min(ax.step_cnt);
                    max_steps = max_steps.max(ax.step_cnt);
                }

                // Skew safety abort (`safeDist`).
                if n > 0 && max_steps.saturating_sub(min_steps) > self.safe_dist {
                    self.restore_dirs(hw);
                    self.mode = ZAlignMode::Idle;
                    self.timer_active = false;
                    self.status_flag = 2;
                } else if n > 0 && self.trig_mask == ((1u8 << n) - 1) {
                    match self.mode {
                        ZAlignMode::QuickDown => {
                            self.step_period = self.slow_speed;
                            self.set_dirs(hw, true);
                            self.mode = ZAlignMode::RiseAfterQuick;
                        }
                        ZAlignMode::SlowDown { pass } => {
                            if n >= 2 {
                                self.delta_error1 = (self.axes[1].step_cnt as i32)
                                    .wrapping_sub(self.axes[0].step_cnt as i32);
                            }
                            if pass + 1 >= 2 {
                                // Two slow passes completed -> success!
                                self.restore_dirs(hw);
                                self.mode = ZAlignMode::Idle;
                                self.timer_active = false;
                                self.status_flag = 1;
                            } else {
                                self.set_dirs(hw, true);
                                self.mode = ZAlignMode::RiseBetweenSlow;
                            }
                        }
                        _ => {}
                    }
                }
            }
            ZAlignMode::RiseAfterQuick | ZAlignMode::RiseBetweenSlow => {
                let mut any_remaining = false;
                for ax in &mut self.axes[..n] {
                    hw.gpio_toggle(ax.zs_pin);
                    ax.step_cnt += 1;
                    if ax.step_cnt < self.rising_dist {
                        any_remaining = true;
                    }
                }
                if !any_remaining {
                    // Verify ALL endstops released after backing off `risingDist`.
                    let stuck = self.axes[..n]
                        .iter()
                        .any(|ax| hw.gpio_read_input(ax.zes_pin) != ax.zes_untrig);
                    if stuck {
                        self.restore_dirs(hw);
                        self.mode = ZAlignMode::Idle;
                        self.timer_active = false;
                        self.status_flag = 2;
                    } else {
                        let next_pass = if self.mode == ZAlignMode::RiseAfterQuick { 0 } else { 1 };
                        self.set_dirs(hw, false);
                        self.mode = ZAlignMode::SlowDown { pass: next_pass };
                    }
                }
            }
        }

        let now = hw.clock_ticks();
        if self.status_flag != 0 || (self.next_report_tick.wrapping_sub(now) as i32) < 0 {
            let flag = self.status_flag as i32;
            let delta_error1 = self.delta_error1;
            self.status_flag = 0;
            self.next_report_tick = now.wrapping_add(Z_ALIGN_STATUS_PERIOD_TICKS);
            return Some(ZAlignReport::Align {
                oid: self.oid,
                flag,
                delta_error1,
            });
        }
        None
    }
}

impl Default for ZAlign {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 2. FanCheck (`config_fancheck`, `query_fancheck` -> `fan_status`)
// ============================================================================

pub const FANCHECK_MAX_FANS: usize = 5;
pub const FANCHECK_SAMPLES: usize = 120;
pub const FANCHECK_SAMPLE_TICKS: u32 = 37_500; // 0x927C = 312.5 us (3.2 kHz)
const FANCHECK_FIRST_DELAY_TICKS: u32 = 60_000; // 0xEA60 = 500 us

pub struct FanCheck {
    pub configured: bool,
    pub oid: u8,
    pub fan_num: usize,
    pub pins: [u8; FANCHECK_MAX_FANS],
    pub active_mask: u8, // bits 0..5 = enabled fans
    pub running: bool,
    pub timer_active: bool,
    pub waketime: u32,
    pub pending_sample: bool,
    pub sample_idx: usize,
    pub samples: [[u8; FANCHECK_SAMPLES]; FANCHECK_MAX_FANS],
}

impl FanCheck {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            fan_num: 0,
            pins: [0; FANCHECK_MAX_FANS],
            active_mask: 0,
            running: false,
            timer_active: false,
            waketime: 0,
            pending_sample: false,
            sample_idx: 0,
            samples: [[0; FANCHECK_SAMPLES]; FANCHECK_MAX_FANS],
        }
    }

    pub fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        oid: u8,
        fan_num: u8,
        pin_pull: [(u8, u8); FANCHECK_MAX_FANS],
    ) -> Result<(), ShutdownReason> {
        if fan_num as usize > FANCHECK_MAX_FANS {
            return Err(ShutdownReason::FancheckTooManyFans);
        }
        *self = Self::new();
        self.configured = true;
        self.oid = oid;
        self.fan_num = fan_num as usize;
        for i in 0..self.fan_num {
            let (p, pu) = pin_pull[i];
            hw.gpio_config_input(p, if pu != 0 { 1 } else { 0 });
            self.pins[i] = p;
        }
        Ok(())
    }

    pub fn query<H: McuHardware>(&mut self, hw: &mut H, which_fan: u8) -> Result<(), ShutdownReason> {
        self.timer_active = false;
        self.pending_sample = false;
        if which_fan == 0 || (which_fan & 0xE0) != 0 {
            return Err(ShutdownReason::Args1Invalid);
        }
        self.active_mask = which_fan;
        self.sample_idx = 0;
        self.running = true;
        self.waketime = hw.clock_ticks().wrapping_add(FANCHECK_FIRST_DELAY_TICKS);
        self.timer_active = true;
        Ok(())
    }

    pub fn on_timer(&mut self) {
        if !self.running {
            self.timer_active = false;
            return;
        }
        self.waketime = self.waketime.wrapping_add(FANCHECK_SAMPLE_TICKS);
        self.pending_sample = true;
    }

    /// Compute RPM for a single 120-sample tach capture (matches `mcu0_140 @ 0x08007534..0x08007610`).
    pub fn compute_rpm(buf: &[u8; FANCHECK_SAMPLES]) -> u32 {
        let first = buf[0];
        let mut i_start = 1usize;
        while i_start < FANCHECK_SAMPLES && buf[i_start] == first {
            i_start += 1;
        }
        if i_start >= FANCHECK_SAMPLES - 1 {
            return 0;
        }

        let last = buf[FANCHECK_SAMPLES - 1];
        let mut i_end = FANCHECK_SAMPLES - 2;
        while i_end > 0 && buf[i_end] == last {
            i_end -= 1;
        }
        if i_end <= 1 {
            return 0;
        }

        // Trim trailing half-period if endpoints have equal level so span covers integer full cycles.
        if buf[i_start] == buf[i_end] {
            let target = buf[i_end];
            while i_end > 0 && buf[i_end] == target {
                i_end -= 1;
            }
        }
        if i_end <= i_start + 3 {
            return 0;
        }

        let span = i_end - i_start + 1;
        let mut edges = 0u32;
        let mut high_cnt = 0u32;
        let mut prev = buf[i_start];
        for &v in &buf[i_start..=i_end] {
            if v != prev {
                edges += 1;
                prev = v;
            }
            high_cnt += v as u32;
        }
        // Duty-cycle sanity guard: [25%, 75%].
        if high_cnt < (span as u32) / 4 || high_cnt > (3 * (span as u32)) / 4 {
            return 0;
        }
        let cycles = (edges + 1) >> 1;
        if cycles == 0 || cycles > high_cnt {
            return 0;
        }
        let avg_high = high_cnt / cycles;
        if avg_high == 0 {
            return 0;
        }
        // Exact integer reduction of (120_000_000 / (avg_high * 37_500 * 4)) * 60 = 48_000 / avg_high.
        48_000 / avg_high
    }

    pub fn poll<H: McuHardware>(&mut self, hw: &mut H) -> Option<(u8, [u32; FANCHECK_MAX_FANS])> {
        if !self.pending_sample {
            return None;
        }
        self.pending_sample = false;
        if !self.running {
            return None;
        }
        if self.sample_idx < FANCHECK_SAMPLES {
            for i in 0..FANCHECK_MAX_FANS {
                let v = if ((self.active_mask >> i) & 1) != 0 && i < self.fan_num {
                    hw.gpio_read_input(self.pins[i]) as u8
                } else {
                    0
                };
                self.samples[i][self.sample_idx] = v;
            }
            self.sample_idx += 1;
            if self.sample_idx < FANCHECK_SAMPLES {
                return None;
            }
        }

        let mut rpms = [0u32; FANCHECK_MAX_FANS];
        for i in 0..FANCHECK_MAX_FANS {
            if ((self.active_mask >> i) & 1) != 0 {
                rpms[i] = Self::compute_rpm(&self.samples[i]);
            }
        }
        self.running = false;
        self.timer_active = false;
        self.active_mask = 0;
        self.sample_idx = 0;
        Some((self.oid, rpms))
    }
}

impl Default for FanCheck {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 3. Transparent RS485 Bridge (`config_transparent`, `transparent_send`)
// ============================================================================

pub const TRANSPARENT_MAX_LEN: usize = 60;
const TRANSPARENT_START_DELAY_TICKS: u32 = 24_000; // 200 us

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TransparentPhase {
    Idle,
    Tx,
    TxDrain,
    Rx,
}

pub struct TransparentBridge {
    pub configured: bool,
    pub oid: u8,
    pub poll_ticks: u32,
    pub timer_active: bool,
    pub waketime: u32,
    phase: TransparentPhase,
    tx_buf: [u8; TRANSPARENT_MAX_LEN],
    tx_len: usize,
    tx_pos: usize,
    rx_buf: [u8; TRANSPARENT_MAX_LEN],
    rx_pos: usize,
    expected_len: usize,
    deadline: u32,
    ready_reply: bool,
    active_baud: u32,
    pending_baud: u32,
    pending_is_bcast: bool,
    last_activity_tick: u32,
}

impl TransparentBridge {
    pub const fn new() -> Self {
        Self {
            configured: false,
            oid: 0,
            poll_ticks: 0,
            timer_active: false,
            waketime: 0,
            phase: TransparentPhase::Idle,
            tx_buf: [0; TRANSPARENT_MAX_LEN],
            tx_len: 0,
            tx_pos: 0,
            rx_buf: [0; TRANSPARENT_MAX_LEN],
            rx_pos: 0,
            expected_len: 0,
            deadline: 0,
            ready_reply: false,
            // Zero-initialized so static `McuEngine` stays in `.bss` (0 Flash bytes);
            // `config()` sets `active_baud = profile.transparent_baud()`.
            active_baud: 0,
            pending_baud: 0,
            pending_is_bcast: false,
            last_activity_tick: 0,
        }
    }

    pub fn config<H: McuHardware>(
        &mut self,
        hw: &mut H,
        profile: BoardProfile,
        oid: u8,
    ) -> Result<(), ShutdownReason> {
        if !profile.transparent_allowed() {
            // Structurally prevent USART3 from clobbering PB10 (Y STEP) / PB11 (X ENDSTOP) on `mcu`.
            return Err(ShutdownReason::InvalidCommand);
        }
        *self = Self::new();
        self.configured = true;
        self.oid = oid;
        self.poll_ticks = profile.transparent_poll_ticks();
        self.active_baud = profile.transparent_baud();
        self.last_activity_tick = hw.clock_ticks();
        hw.aux_uart_enable(self.active_baud);
        hw.aux_uart_set_active(false);
        Ok(())
    }

    pub fn start_send<H: McuHardware>(
        &mut self,
        hw: &mut H,
        write: &[u8],
        timeout_ms: u32,
    ) -> Result<(), ShutdownReason> {
        if write.len() > TRANSPARENT_MAX_LEN {
            return Err(ShutdownReason::DataIsTooLong);
        }
        let now = hw.clock_ticks();
        // Mirror `k2foc-fw`'s 10.0 s RS-485 baud deadman so `USART3` never stays out of sync with `022`.
        if self.active_baud != 0
            && self.active_baud != 230_400
            && now.wrapping_sub(self.last_activity_tick) >= 10u32.wrapping_mul(CLOCK_FREQ_HZ)
        {
            self.active_baud = 230_400;
            hw.aux_uart_enable(230_400);
        }
        self.pending_baud = 0;
        self.pending_is_bcast = false;
        if write.len() == 9
            && write[0] == 0xF7
            && write[2] == 0x06
            && write[3] == 0x00
            && write[4] == 0x0D
            && write[5] <= 2
            && write[6] == 0xA5
            && write[7] == 0x5A
        {
            self.pending_baud = match write[5] {
                1 => 625_000,
                2 => 1_250_000,
                _ => 230_400,
            };
            self.pending_is_bcast = write[1] == 0xFE || write[1] == 0xFF;
        }
        self.tx_len = write.len();
        self.tx_pos = 0;
        self.tx_buf[..write.len()].copy_from_slice(write);
        self.rx_pos = 0;
        self.expected_len = TRANSPARENT_MAX_LEN;
        self.ready_reply = false;
        let whole_s = timeout_ms / 1000;
        let rem_ms = timeout_ms % 1000;
        let timeout_ticks = whole_s
            .wrapping_mul(CLOCK_FREQ_HZ)
            .wrapping_add(rem_ms.wrapping_mul(CLOCK_FREQ_HZ / 1000));
        self.deadline = now.wrapping_add(TRANSPARENT_START_DELAY_TICKS).wrapping_add(timeout_ticks);
        hw.aux_uart_set_active(true);

        // Hardware IRQ-driven `USART3` (`nozzle_mcu` bare metal): transmit asynchronously via
        // `USART3_IRQHandler` (`TXEIE`/`RBNEIE`) and arm ONE single deadline timer instead of
        // polling at 46 kHz (`21.67 us`) in the real-time timer ISR!
        if hw.aux_uart_irq_driven() {
            if !write.is_empty() {
                while hw.aux_uart_read_byte().is_some() {}
                hw.aux_uart_start_tx(write);
            }
            self.phase = TransparentPhase::Rx;
            self.waketime = self.deadline;
            self.timer_active = true;
            return Ok(());
        }

        self.waketime = now.wrapping_add(TRANSPARENT_START_DELAY_TICKS);
        if write.is_empty() {
            // Empty-write flush (`k2klippy enter-022-boot`) enters RX phase immediately.
            self.phase = TransparentPhase::Rx;
        } else {
            // Drain any stale RX before transmitting.
            while hw.aux_uart_read_byte().is_some() {}
            self.phase = TransparentPhase::Tx;
        }
        self.timer_active = true;
        Ok(())
    }

    #[inline]
    fn ingest_rx_bytes<H: McuHardware>(&mut self, hw: &mut H) -> bool {
        while let Some(b) = hw.aux_uart_read_byte() {
            if self.rx_pos < TRANSPARENT_MAX_LEN {
                self.rx_buf[self.rx_pos] = b;
                self.rx_pos += 1;
                if self.rx_pos == 3 && self.rx_buf[0] == 0xF7 {
                    // RS485/022 frame `[0xF7, addr, LEN, payload..., crc8]` -> total `LEN + 3`.
                    let exp = (self.rx_buf[2] as usize).saturating_add(3);
                    self.expected_len = exp.clamp(3, TRANSPARENT_MAX_LEN);
                }
                if self.rx_pos >= self.expected_len {
                    self.phase = TransparentPhase::Idle;
                    self.timer_active = false;
                    self.ready_reply = true;
                    self.last_activity_tick = hw.clock_ticks();
                    if self.pending_baud != 0 {
                        let nb = self.pending_baud;
                        self.pending_baud = 0;
                        self.active_baud = nb;
                        hw.aux_uart_enable(nb);
                    }
                    hw.aux_uart_set_active(false);
                    return true;
                }
            }
        }
        false
    }

    /// Background drain for IRQ-driven `USART3` (`poll_background`): finishes immediately on complete `0xF7` frame.
    pub fn poll_irq_rx<H: McuHardware>(&mut self, hw: &mut H) -> bool {
        if self.phase != TransparentPhase::Rx || !hw.aux_uart_irq_driven() {
            return false;
        }
        self.ingest_rx_bytes(hw)
    }

    /// Timer callback advancing TX/RX state machine (`21.67 us` cadence in polling mode, or single deadline in IRQ mode).
    pub fn on_timer<H: McuHardware>(&mut self, hw: &mut H) {
        if !self.timer_active {
            return;
        }
        if hw.aux_uart_irq_driven() {
            if self.phase == TransparentPhase::Rx && !self.ingest_rx_bytes(hw) {
                let now = hw.clock_ticks();
                if (now.wrapping_sub(self.deadline) as i32) >= 0 {
                    self.phase = TransparentPhase::Idle;
                    self.timer_active = false;
                    self.ready_reply = true;
                    if self.pending_baud != 0 && self.pending_is_bcast {
                        let nb = self.pending_baud;
                        self.pending_baud = 0;
                        self.active_baud = nb;
                        self.last_activity_tick = now;
                        hw.aux_uart_enable(nb);
                    } else {
                        self.pending_baud = 0;
                    }
                    hw.aux_uart_set_active(false);
                } else {
                    self.waketime = self.deadline;
                }
            }
            return;
        }
        match self.phase {
            TransparentPhase::Idle => {
                self.timer_active = false;
                return;
            }
            TransparentPhase::Tx => {
                if self.tx_pos < self.tx_len {
                    if hw.aux_uart_tx_ready() {
                        hw.aux_uart_write_byte(self.tx_buf[self.tx_pos]);
                        self.tx_pos += 1;
                    }
                } else {
                    self.phase = TransparentPhase::TxDrain;
                }
            }
            TransparentPhase::TxDrain => {
                // Full-duplex TTL USART3 on `nozzle_mcu` (`PB10`/`PB11`) has zero electrical echo:
                // NEVER discard RX bytes here, since `022` can begin replying (`0xF7`) immediately
                // after the final TX stop bit.
                if hw.aux_uart_tx_complete() {
                    self.rx_pos = 0;
                    self.expected_len = TRANSPARENT_MAX_LEN;
                    self.phase = TransparentPhase::Rx;
                }
            }
            TransparentPhase::Rx => {
                if self.ingest_rx_bytes(hw) {
                    return;
                }
                let now = hw.clock_ticks();
                if (now.wrapping_sub(self.deadline) as i32) >= 0 {
                    // Timeout expired — return whatever arrived (0 bytes if silent).
                    self.phase = TransparentPhase::Idle;
                    self.timer_active = false;
                    self.ready_reply = true;
                    if self.pending_baud != 0 && self.pending_is_bcast {
                        let nb = self.pending_baud;
                        self.pending_baud = 0;
                        self.active_baud = nb;
                        self.last_activity_tick = now;
                        hw.aux_uart_enable(nb);
                    } else {
                        self.pending_baud = 0;
                    }
                    hw.aux_uart_set_active(false);
                    return;
                }
            }
        }
        self.waketime = self.waketime.wrapping_add(self.poll_ticks);
    }

    pub fn take_reply(&mut self) -> Option<(u8, &[u8])> {
        if self.ready_reply {
            self.ready_reply = false;
            Some((self.oid, &self.rx_buf[..self.rx_pos]))
        } else {
            None
        }
    }
}

impl Default for TransparentBridge {
    fn default() -> Self {
        Self::new()
    }
}

// ============================================================================
// 4. TMC Single-Wire Bit-Banged UART (`config_tmcuart`, `tmcuart_send` — K2 F021 PC1)
// ============================================================================

pub const MAX_TMCUARTS: usize = 4;
pub const TMCUART_MAX_DATA: usize = 16;

#[derive(Debug, Clone, Copy)]
pub struct TmcUart {
    pub active: bool,
    pub rx_pin: u8,
    pub tx_pin: u8,
    pub pull_up: i8,
    pub bit_time: u32,
}

impl TmcUart {
    pub const fn empty() -> Self {
        Self {
            active: false,
            rx_pin: 0,
            tx_pin: 0,
            pull_up: 0,
            bit_time: 0,
        }
    }

    pub fn configure<H: McuHardware>(
        &mut self,
        hw: &mut H,
        rx_pin: u8,
        pull_up: u8,
        tx_pin: u8,
        bit_time: u32,
    ) {
        self.active = true;
        self.rx_pin = rx_pin;
        self.tx_pin = tx_pin;
        self.pull_up = if pull_up != 0 { 1 } else { 0 };
        self.bit_time = bit_time.max(200);
        if rx_pin == tx_pin {
            hw.gpio_config_input(rx_pin, self.pull_up);
        } else {
            hw.gpio_config_output(tx_pin, true);
            hw.gpio_config_input(rx_pin, self.pull_up);
        }
    }

    /// Perform bit-banged 8N1 TX + optional half-duplex RX, writing received bytes into `out`.
    pub fn transfer<H: McuHardware>(
        &self,
        hw: &mut H,
        write: &[u8],
        read_len: usize,
        out: &mut [u8; TMCUART_MAX_DATA],
    ) -> Result<usize, ShutdownReason> {
        if write.len() > TMCUART_MAX_DATA || read_len > TMCUART_MAX_DATA {
            return Err(ShutdownReason::TmcUartDataTooLarge);
        }
        let bt = self.bit_time;
        let primask = hw.disable_irqs();

        // TX phase: 8N1 (start=0, 8 LSB-first data bits, stop=1) paced against absolute DWT clock.
        if !write.is_empty() {
            let mut next = hw.clock_ticks();
            if self.rx_pin == self.tx_pin {
                hw.gpio_config_output(self.tx_pin, true);
                next = next.wrapping_add(bt);
                hw.wait_until(next);
            }
            for &byte in write {
                let mut frame: u16 = ((byte as u16) << 1) | (1 << 9); // bit0=0 start, bits1..8=data, bit9=1 stop
                for _ in 0..10 {
                    hw.gpio_write(self.tx_pin, (frame & 1) != 0);
                    next = next.wrapping_add(bt);
                    hw.wait_until(next);
                    frame >>= 1;
                }
            }
            if self.rx_pin == self.tx_pin {
                hw.gpio_config_input(self.rx_pin, self.pull_up);
            }
        }

        // RX phase: wait for falling edge of start bit, sample 8 bits LSB-first at exact mid-bit
        // against absolute clock anchor, then wait to mid-stop-bit before syncing next start edge.
        let mut rx_count = 0usize;
        if read_len > 0 {
            let max_wait = bt.saturating_mul(24);
            for slot in out.iter_mut().take(read_len) {
                let start_wait = hw.clock_ticks();
                let mut got_start = false;
                while hw.clock_ticks().wrapping_sub(start_wait) < max_wait {
                    if !hw.gpio_read_input(self.rx_pin) {
                        got_start = true;
                        break;
                    }
                    hw.delay_ticks(12);
                }
                if !got_start {
                    break;
                }
                // Anchor to start-bit falling edge: center of bit 0 is +1.5 bit times.
                let mut next = hw.clock_ticks().wrapping_add(bt + bt / 2);
                let mut val = 0u8;
                for bit in 0..8 {
                    hw.wait_until(next);
                    if hw.gpio_read_input(self.rx_pin) {
                        val |= 1 << bit;
                    }
                    next = next.wrapping_add(bt);
                }
                // Wait to center of stop bit (0.5 bit before next byte's start-bit falling edge).
                hw.wait_until(next);
                *slot = val;
                rx_count += 1;
            }
        }

        hw.restore_irqs(primask);
        Ok(rx_count)
    }
}
