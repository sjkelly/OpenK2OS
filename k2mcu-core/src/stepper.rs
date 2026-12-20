//! Klipper-compatible step-pulse generator (`queue_step`, `both_edge`, `trsync` stop-on-trigger)
//! backed by a zero-allocation fixed-size move pool.

use crate::board::STEPPER_TOO_FAR_IN_PAST;
use crate::hal::{time_is_before, McuHardware};
use crate::proto::ShutdownReason;

pub const MAX_STEPPERS: usize = 8;

/// Single queued Klipper acceleration trapezoid segment (`16 B` compact representation).
#[derive(Debug, Clone, Copy)]
pub struct MoveNode {
    pub next: u16, // `u16::MAX` = null
    pub count: u16,
    pub add: i16,
    pub flags: u8,
    pub _pad: u8,
    pub interval: u32,
}

pub const MOVE_NULL: u16 = 0;
const MF_DIR: u8 = 1 << 0;

impl MoveNode {
    pub const fn empty() -> Self {
        Self {
            next: MOVE_NULL,
            count: 0,
            add: 0,
            flags: 0,
            _pad: 0,
            interval: 0,
        }
    }
}

/// Fixed-capacity `O(1)` freelist pool of `MoveNode` entries (`12 B` each, 100% `.bss` zero-init).
/// Node handles are 1-based (`1..=CAP`) so `0` (`MOVE_NULL`) represents null with zero `.data` cost.
pub struct MovePool<const CAP: usize> {
    nodes: [MoveNode; CAP],
    next_fresh: u16,
    free_head: u16,
    used_count: u16,
}

impl<const CAP: usize> MovePool<CAP> {
    pub const fn new() -> Self {
        Self {
            nodes: [MoveNode::empty(); CAP],
            next_fresh: 0,
            free_head: MOVE_NULL,
            used_count: 0,
        }
    }

    pub fn reset(&mut self) {
        self.next_fresh = 0;
        self.free_head = MOVE_NULL;
        self.used_count = 0;
    }

    #[inline]
    pub const fn capacity(&self) -> u16 {
        CAP as u16
    }

    #[inline]
    pub const fn free_count(&self) -> u16 {
        (CAP as u16).saturating_sub(self.used_count)
    }

    pub fn alloc(&mut self) -> Option<u16> {
        let handle = if self.free_head != MOVE_NULL {
            let h = self.free_head;
            self.free_head = self.nodes[(h - 1) as usize].next;
            h
        } else if (self.next_fresh as usize) < CAP {
            self.next_fresh += 1;
            self.next_fresh
        } else {
            return None;
        };
        self.nodes[(handle - 1) as usize].next = MOVE_NULL;
        self.used_count += 1;
        Some(handle)
    }

    pub fn free(&mut self, handle: u16) {
        if handle != MOVE_NULL && (handle as usize) <= CAP {
            self.nodes[(handle - 1) as usize].next = self.free_head;
            self.free_head = handle;
            self.used_count = self.used_count.saturating_sub(1);
        }
    }

    #[inline]
    pub fn get(&self, handle: u16) -> &MoveNode {
        &self.nodes[(handle - 1) as usize]
    }

    #[inline]
    pub fn get_mut(&mut self, handle: u16) -> &mut MoveNode {
        &mut self.nodes[(handle - 1) as usize]
    }
}

impl<const CAP: usize> Default for MovePool<CAP> {
    fn default() -> Self {
        Self::new()
    }
}

/// Per-stepper state flags matching upstream Klipper `src/stepper.c`.
const SF_LAST_DIR: u8 = 1 << 0;
const SF_NEXT_DIR: u8 = 1 << 1;
const SF_INVERT_STEP: u8 = 1 << 2;
const SF_NEED_RESET: u8 = 1 << 3;
const SF_SINGLE_SCHED: u8 = 1 << 4;
const SF_HAVE_ADD: u8 = 1 << 5;

#[derive(Debug, Clone, Copy)]
pub struct Stepper {
    pub active: bool,
    pub timer_active: bool,
    pub waketime: u32,
    pub step_pin: u8,
    pub dir_pin: u8,
    pub flags: u8,
    pub trsync_oid: Option<u8>,
    pub step_pulse_ticks: u32,
    pub interval: u32,
    pub add: i16,
    /// Remaining half-step edges (`2 * steps`) in normal mode, or remaining edges (`steps`) in `both_edge` mode.
    pub count: u32,
    pub next_step_time: u32,
    /// Instantaneous signed step position (`+1` when `dir=1`, `-1` when `dir=0`).
    pub position: i32,
    pub head: u16,
    pub tail: u16,
}

impl Stepper {
    pub const fn empty() -> Self {
        Self {
            active: false,
            timer_active: false,
            waketime: 0,
            step_pin: 0,
            dir_pin: 0,
            flags: 0,
            trsync_oid: None,
            step_pulse_ticks: 0,
            interval: 0,
            add: 0,
            count: 0,
            next_step_time: 0,
            position: 0,
            head: MOVE_NULL,
            tail: MOVE_NULL,
        }
    }

    pub fn configure<H: McuHardware>(
        &mut self,
        hw: &mut H,
        step_pin: u8,
        dir_pin: u8,
        invert_step: i8,
        step_pulse_ticks: u32,
    ) {
        *self = Self::empty();
        self.active = true;
        self.step_pin = step_pin;
        self.dir_pin = dir_pin;
        self.step_pulse_ticks = step_pulse_ticks;
        let inv = invert_step > 0;
        if inv {
            self.flags |= SF_INVERT_STEP;
        }
        if step_pulse_ticks == 0 && invert_step < 0 {
            self.flags |= SF_SINGLE_SCHED;
        }
        hw.gpio_config_output(step_pin, inv);
        hw.gpio_config_output(dir_pin, false);
    }

    pub fn set_next_dir(&mut self, dir: u8) {
        if dir != 0 {
            self.flags |= SF_NEXT_DIR;
        } else {
            self.flags &= !SF_NEXT_DIR;
        }
    }

    pub fn reset_step_clock(&mut self, clock: u32) -> Result<(), ShutdownReason> {
        if self.count != 0 || self.timer_active {
            return Err(ShutdownReason::CantResetTimeWhenStepperActive);
        }
        self.flags &= !SF_NEED_RESET;
        self.next_step_time = clock;
        Ok(())
    }

    pub fn queue_step<H: McuHardware, const CAP: usize>(
        &mut self,
        hw: &mut H,
        pool: &mut MovePool<CAP>,
        interval: u32,
        count: u16,
        add: i16,
    ) -> Result<(), ShutdownReason> {
        if count == 0 {
            return Err(ShutdownReason::InvalidCountParameter);
        }
        if self.count == 0 && (self.flags & SF_NEED_RESET) != 0 {
            // Stopped by a trsync trigger — silently discard late moves until reset_step_clock.
            return Ok(());
        }
        let idx = pool.alloc().ok_or(ShutdownReason::MoveQueueOverflow)?;
        let next_dir = (self.flags & SF_NEXT_DIR) != 0;
        let mflags = if next_dir { MF_DIR } else { 0 };
        if next_dir {
            self.flags |= SF_LAST_DIR;
        } else {
            self.flags &= !SF_LAST_DIR;
        }
        {
            let node = pool.get_mut(idx);
            node.interval = interval;
            node.count = count;
            node.add = add;
            node.flags = mflags;
            node.next = MOVE_NULL;
        }

        if self.head == MOVE_NULL {
            self.head = idx;
            self.tail = idx;
        } else {
            pool.get_mut(self.tail).next = idx;
            self.tail = idx;
        }

        if self.count == 0 {
            self.load_next(hw, pool);
        }
        Ok(())
    }

    fn load_next<H: McuHardware, const CAP: usize>(
        &mut self,
        hw: &mut H,
        pool: &mut MovePool<CAP>,
    ) -> bool {
        let idx = self.head;
        if idx == MOVE_NULL {
            self.count = 0;
            self.timer_active = false;
            return false;
        }
        let node = *pool.get(idx);
        self.head = node.next;
        if self.head == MOVE_NULL {
            self.tail = MOVE_NULL;
        }
        pool.free(idx);

        hw.gpio_write(self.dir_pin, (node.flags & MF_DIR) != 0);

        self.interval = node.interval;
        self.add = node.add;
        if node.add != 0 {
            self.flags |= SF_HAVE_ADD;
        } else {
            self.flags &= !SF_HAVE_ADD;
        }
        self.next_step_time = self.next_step_time.wrapping_add(node.interval);
        self.waketime = self.next_step_time;
        if (self.flags & SF_SINGLE_SCHED) != 0 {
            self.count = node.count as u32;
        } else {
            self.count = (node.count as u32) * 2;
        }
        self.timer_active = true;
        true
    }

    /// Execute one scheduled stepper timer wakeup. Returns `Err(StepperTooFarInPast)` on overrun.
    pub fn on_timer<H: McuHardware, const CAP: usize>(
        &mut self,
        hw: &mut H,
        pool: &mut MovePool<CAP>,
    ) -> Result<(), ShutdownReason> {
        if !self.timer_active || self.count == 0 {
            self.timer_active = false;
            return Ok(());
        }

        let dir_fwd = hw.gpio_read_output(self.dir_pin);
        if (self.flags & SF_SINGLE_SCHED) != 0 {
            // `both_edge` mode: every edge is one full step.
            hw.gpio_toggle(self.step_pin);
            if dir_fwd {
                self.position = self.position.wrapping_add(1);
            } else {
                self.position = self.position.wrapping_sub(1);
            }
            self.count -= 1;
            let loaded_next = if self.count == 0 {
                if !self.load_next(hw, pool) {
                    return Ok(());
                }
                true
            } else {
                self.interval = self.interval.wrapping_add(self.add as i32 as u32);
                self.next_step_time = self.next_step_time.wrapping_add(self.interval);
                self.waketime = self.next_step_time;
                false
            };
            let min_next = hw.clock_ticks();
            if time_is_before(self.waketime, min_next) {
                if loaded_next {
                    let diff = self.waketime.wrapping_sub(min_next) as i32;
                    if diff < STEPPER_TOO_FAR_IN_PAST {
                        self.timer_active = false;
                        return Err(ShutdownReason::StepperTooFarInPast);
                    }
                }
                self.waketime = min_next;
            }
            return Ok(());
        }

        // Standard 2-edge pulse mode: odd `count` after decrement = active edge, even = unstep edge.
        hw.gpio_toggle(self.step_pin);
        self.count -= 1;
        let min_next = hw.clock_ticks().wrapping_add(self.step_pulse_ticks);
        if (self.count & 1) == 1 {
            // Active step edge just emitted — count step and schedule unstep edge.
            if dir_fwd {
                self.position = self.position.wrapping_add(1);
            } else {
                self.position = self.position.wrapping_sub(1);
            }
            self.waketime = min_next;
            return Ok(());
        }

        // Unstep edge just emitted — advance to next step or next move.
        if self.count == 0 {
            if !self.load_next(hw, pool) {
                return Ok(());
            }
            let diff = self.waketime.wrapping_sub(min_next) as i32;
            if diff < 0 {
                if diff < STEPPER_TOO_FAR_IN_PAST {
                    self.timer_active = false;
                    return Err(ShutdownReason::StepperTooFarInPast);
                }
                self.waketime = min_next;
            }
            return Ok(());
        }

        self.interval = self.interval.wrapping_add(self.add as i32 as u32);
        self.next_step_time = self.next_step_time.wrapping_add(self.interval);
        let diff = self.next_step_time.wrapping_sub(min_next) as i32;
        if diff < 0 {
            self.waketime = min_next;
        } else {
            self.waketime = self.next_step_time;
        }
        Ok(())
    }

    /// Immediately halt stepper on a `trsync` trigger, freeing all queued moves.
    pub fn stop_on_trigger<H: McuHardware, const CAP: usize>(
        &mut self,
        hw: &mut H,
        pool: &mut MovePool<CAP>,
    ) {
        self.timer_active = false;
        self.count = 0;
        while self.head != MOVE_NULL {
            let idx = self.head;
            self.head = pool.get(idx).next;
            pool.free(idx);
        }
        self.tail = MOVE_NULL;
        self.flags |= SF_NEED_RESET;
        // Return step pin to inactive level in 2-edge mode.
        if (self.flags & SF_SINGLE_SCHED) == 0 {
            let inv = (self.flags & SF_INVERT_STEP) != 0;
            hw.gpio_write(self.step_pin, inv);
        }
    }

    /// Remaining full steps in the active move (`cont_prtouch_step`).
    #[inline]
    pub const fn remaining_count(&self) -> i32 {
        self.count as i32
    }

    /// Instantaneous signed step position matching Klipper `stepper_get_position`.
    #[inline]
    pub const fn get_position(&self) -> i32 {
        self.position
    }
}
