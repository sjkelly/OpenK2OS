//! Compact, exact ARMv7E-M (Cortex-M4, soft-float Thumb / Thumb-2) CPU interpreter for executing
//! real cross-compiled `k2mcu_main_gd32f303xe` and `k2mcu_noz_gd32f303xb` firmware binaries.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusFault {
    UnmappedRead(u32),
    UnmappedWrite(u32),
    ForbiddenFmc(u32),
    ForbiddenUsart3(u32),
    SramOverflow(u32),
}

pub trait ArmBus {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault>;
    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault>;
    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault>;
    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault>;
    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault>;
    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault>;
    fn vtor(&self) -> u32;
    fn tick_cycles(&mut self, cycles: u32);
    fn take_pending_exception(
        &mut self,
        current_ipsr: u32,
        primask: u32,
        basepri: u32,
    ) -> Option<u32>;
    /// ARMv7-M WFI wakeup: true if ANY enabled interrupt is pending (even when `PRIMASK == 1`).
    fn has_wakeup_irq(&self) -> bool {
        false
    }
    fn is_reset_requested(&self) -> bool;
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepOutcome {
    Executed,
    Wfi,
    SystemReset,
    Trap { pc: u32, detail: &'static str },
}

pub struct ThumbCpu {
    pub r: [u32; 16],
    pub n: bool,
    pub z: bool,
    pub c: bool,
    pub v: bool,
    pub q: bool,
    pub primask: u32,
    pub basepri: u32,
    pub ipsr: u32,
    /// ARMv7-M ITSTATE (`[7:4]` = basecond, `[3:0]` = mask; `mask == 0` => outside IT block).
    pub it_state: u8,
    pub in_wfi: bool,
    pub cycles: u64,
    pub insn_count: u64,
}

impl ThumbCpu {
    pub fn new() -> Self {
        Self {
            r: [0; 16],
            n: false,
            z: false,
            c: false,
            v: false,
            q: false,
            primask: 0,
            basepri: 0,
            ipsr: 0,
            it_state: 0,
            in_wfi: false,
            cycles: 0,
            insn_count: 0,
        }
    }

    /// Hardware reset from vector table at `vtor` (e.g., `0x0800_3000`).
    pub fn reset_from_vtor<B: ArmBus>(&mut self, bus: &mut B, vtor: u32) -> Result<(), BusFault> {
        *self = Self::new();
        let msp = bus.read_u32(vtor)?;
        let reset_vec = bus.read_u32(vtor + 4)?;
        self.r[13] = msp;
        self.r[14] = 0xFFFF_FFFF;
        self.r[15] = reset_vec & !1;
        Ok(())
    }

    #[inline]
    pub fn pc(&self) -> u32 {
        self.r[15]
    }

    #[inline]
    fn in_it_block(&self) -> bool {
        (self.it_state & 0x0F) != 0
    }

    #[inline]
    fn it_condition_passed(&self) -> bool {
        if !self.in_it_block() {
            return true;
        }
        self.cond_passed(self.it_state >> 4)
    }

    #[inline]
    fn advance_it(&mut self) {
        if (self.it_state & 0x07) == 0 {
            self.it_state = 0;
        } else {
            let low5 = ((self.it_state & 0x1F) << 1) & 0x1F;
            self.it_state = (self.it_state & 0xE0) | low5;
        }
    }

    #[inline]
    pub fn cond_passed(&self, cond: u8) -> bool {
        let base = match cond >> 1 {
            0b000 => self.z,
            0b001 => self.c,
            0b010 => self.n,
            0b011 => self.v,
            0b100 => self.c && !self.z,
            0b101 => self.n == self.v,
            0b110 => !self.z && (self.n == self.v),
            _ => true,
        };
        if (cond & 1) != 0 && cond != 0xF {
            !base
        } else {
            base
        }
    }

    fn xpsr(&self) -> u32 {
        let mut x = 1u32 << 24; // T bit always 1 on Cortex-M
        if self.n {
            x |= 1 << 31;
        }
        if self.z {
            x |= 1 << 30;
        }
        if self.c {
            x |= 1 << 29;
        }
        if self.v {
            x |= 1 << 28;
        }
        if self.q {
            x |= 1 << 27;
        }
        let it = self.it_state as u32;
        x |= (it & 0x03) << 25;
        x |= ((it >> 2) & 0x3F) << 10;
        x |= self.ipsr & 0x1FF;
        x
    }

    fn set_xpsr(&mut self, x: u32) {
        self.n = (x & (1 << 31)) != 0;
        self.z = (x & (1 << 30)) != 0;
        self.c = (x & (1 << 29)) != 0;
        self.v = (x & (1 << 28)) != 0;
        self.q = (x & (1 << 27)) != 0;
        let it_lo = ((x >> 25) & 0x03) as u8;
        let it_hi = ((x >> 10) & 0x3F) as u8;
        self.it_state = (it_hi << 2) | it_lo;
        self.ipsr = x & 0x1FF;
    }

    #[inline]
    fn set_nz(&mut self, val: u32) {
        self.n = (val & 0x8000_0000) != 0;
        self.z = val == 0;
    }

    /// Standard ARMv7-M `AddWithCarry(x, y, carry_in) -> (result, carry_out, overflow)`.
    #[inline]
    fn add_with_carry(x: u32, y: u32, carry_in: bool) -> (u32, bool, bool) {
        let cin = carry_in as u64;
        let usum = (x as u64) + (y as u64) + cin;
        let res = usum as u32;
        let carry_out = usum > 0xFFFF_FFFF;
        let ssum = (x as i32 as i64) + (y as i32 as i64) + (carry_in as i64);
        let overflow = ssum != (res as i32 as i64);
        (res, carry_out, overflow)
    }

    #[inline]
    fn shift_c(&self, val: u32, stype: u8, amount: u32, carry_in: bool) -> (u32, bool) {
        if amount == 0 {
            return (val, carry_in);
        }
        match stype & 3 {
            0 => {
                // LSL
                if amount < 32 {
                    (val << amount, ((val >> (32 - amount)) & 1) != 0)
                } else if amount == 32 {
                    (0, (val & 1) != 0)
                } else {
                    (0, false)
                }
            }
            1 => {
                // LSR
                if amount < 32 {
                    (val >> amount, ((val >> (amount - 1)) & 1) != 0)
                } else if amount == 32 {
                    (0, (val & 0x8000_0000) != 0)
                } else {
                    (0, false)
                }
            }
            2 => {
                // ASR
                if amount < 32 {
                    (((val as i32) >> amount) as u32, ((val >> (amount - 1)) & 1) != 0)
                } else {
                    let sign = (val & 0x8000_0000) != 0;
                    (if sign { 0xFFFF_FFFF } else { 0 }, sign)
                }
            }
            _ => {
                // ROR
                let m = amount & 31;
                let res = val.rotate_right(m);
                (res, (res & 0x8000_0000) != 0)
            }
        }
    }

    /// Decode ARMv7-M `DecodeImmShift(type, imm5)` -> `(stype, amount)` handling RRX (`type=3, imm5=0`).
    #[inline]
    fn shift_imm_c(&self, val: u32, stype: u8, imm5: u32, carry_in: bool) -> (u32, bool) {
        match stype & 3 {
            0 => self.shift_c(val, 0, imm5, carry_in),
            1 => self.shift_c(val, 1, if imm5 == 0 { 32 } else { imm5 }, carry_in),
            2 => self.shift_c(val, 2, if imm5 == 0 { 32 } else { imm5 }, carry_in),
            _ => {
                if imm5 == 0 {
                    // RRX
                    let out = (val >> 1) | ((carry_in as u32) << 31);
                    (out, (val & 1) != 0)
                } else {
                    self.shift_c(val, 3, imm5, carry_in)
                }
            }
        }
    }

    /// ARMv7-M `ThumbExpandImm_C(imm12, carry_in)`.
    fn thumb_expand_imm_c(imm12: u32, carry_in: bool) -> (u32, bool) {
        if (imm12 >> 10) == 0 {
            let imm8 = imm12 & 0xFF;
            let val = match (imm12 >> 8) & 3 {
                0 => imm8,
                1 => (imm8 << 16) | imm8,
                2 => (imm8 << 24) | (imm8 << 8),
                _ => (imm8 << 24) | (imm8 << 16) | (imm8 << 8) | imm8,
            };
            (val, carry_in)
        } else {
            let unrot = 0x80 | (imm12 & 0x7F);
            let rot = (imm12 >> 7) & 0x1F;
            let res = unrot.rotate_right(rot);
            (res, (res & 0x8000_0000) != 0)
        }
    }

    pub fn enter_exception<B: ArmBus>(&mut self, exc_num: u32, bus: &mut B) -> Result<(), BusFault> {
        let was_handler = self.ipsr != 0;
        let ret_pc = self.r[15];
        let mut xpsr = self.xpsr();
        let align_pad = (self.r[13] & 4) != 0;
        if align_pad {
            xpsr |= 1 << 9;
        }
        let frame_sp = (self.r[13].wrapping_sub(32)) & !7;
        bus.write_u32(frame_sp, self.r[0])?;
        bus.write_u32(frame_sp + 4, self.r[1])?;
        bus.write_u32(frame_sp + 8, self.r[2])?;
        bus.write_u32(frame_sp + 12, self.r[3])?;
        bus.write_u32(frame_sp + 16, self.r[12])?;
        bus.write_u32(frame_sp + 20, self.r[14])?;
        bus.write_u32(frame_sp + 24, ret_pc)?;
        bus.write_u32(frame_sp + 28, xpsr)?;
        self.r[13] = frame_sp;
        self.r[14] = if was_handler { 0xFFFF_FFF1 } else { 0xFFFF_FFF9 };
        self.it_state = 0;
        self.in_wfi = false;
        self.ipsr = exc_num;
        let vec = bus.read_u32(bus.vtor().wrapping_add(exc_num * 4))?;
        self.r[15] = vec & !1;
        Ok(())
    }

    fn exception_return<B: ArmBus>(&mut self, _exc_return: u32, bus: &mut B) -> Result<(), BusFault> {
        let sp = self.r[13];
        self.r[0] = bus.read_u32(sp)?;
        self.r[1] = bus.read_u32(sp + 4)?;
        self.r[2] = bus.read_u32(sp + 8)?;
        self.r[3] = bus.read_u32(sp + 12)?;
        self.r[12] = bus.read_u32(sp + 16)?;
        self.r[14] = bus.read_u32(sp + 20)?;
        let ret_pc = bus.read_u32(sp + 24)?;
        let xpsr = bus.read_u32(sp + 28)?;
        let pad = if (xpsr & (1 << 9)) != 0 { 4u32 } else { 0u32 };
        self.r[13] = sp.wrapping_add(32 + pad);
        self.set_xpsr(xpsr);
        self.r[15] = ret_pc & !1;
        Ok(())
    }

    fn write_pc_or_exc_return<B: ArmBus>(&mut self, target: u32, bus: &mut B) -> Result<(), BusFault> {
        if target >= 0xFFFF_FFF0 {
            self.exception_return(target, bus)
        } else {
            self.r[15] = target & !1;
            Ok(())
        }
    }

    #[inline]
    fn read_reg(&self, reg: usize, pc_plus_4: u32) -> u32 {
        if reg == 15 {
            pc_plus_4
        } else {
            self.r[reg]
        }
    }

    /// Execute one instruction (or take a pending Cortex-M4 exception).
    pub fn step<B: ArmBus>(&mut self, bus: &mut B, cycles_per_step: u32) -> Result<StepOutcome, BusFault> {
        if bus.is_reset_requested() {
            return Ok(StepOutcome::SystemReset);
        }

        if let Some(exc) = bus.take_pending_exception(self.ipsr, self.primask, self.basepri) {
            self.enter_exception(exc, bus)?;
            bus.tick_cycles(cycles_per_step);
            self.cycles += cycles_per_step as u64;
            return Ok(StepOutcome::Executed);
        }

        if self.in_wfi {
            if bus.has_wakeup_irq() {
                self.in_wfi = false;
            } else {
                bus.tick_cycles(cycles_per_step);
                self.cycles += cycles_per_step as u64;
                return Ok(StepOutcome::Wfi);
            }
        }

        let pc = self.r[15];
        let hw1 = bus.read_u16(pc)?;
        let is_32 = matches!(hw1 >> 11, 0b11101 | 0b11110 | 0b11111);
        let insn_len = if is_32 { 4u32 } else { 2u32 };
        let next_pc = pc.wrapping_add(insn_len);
        let pc_plus_4 = pc.wrapping_add(4);

        let was_in_it = self.in_it_block();
        let cond_ok = self.it_condition_passed();

        if !is_32 {
            // 16-bit Thumb IT instruction itself is always unconditional.
            if (hw1 & 0xFF00) == 0xBF00 && (hw1 & 0x000F) != 0 {
                self.it_state = (hw1 & 0xFF) as u8;
                self.r[15] = next_pc;
                self.insn_count += 1;
                bus.tick_cycles(cycles_per_step);
                self.cycles += cycles_per_step as u64;
                return Ok(StepOutcome::Executed);
            }
            self.r[15] = next_pc;
            let outcome = if cond_ok {
                self.exec_thumb16(hw1, pc, pc_plus_4, was_in_it, bus)?
            } else {
                StepOutcome::Executed
            };
            if was_in_it {
                self.advance_it();
            }
            self.insn_count += 1;
            bus.tick_cycles(cycles_per_step);
            self.cycles += cycles_per_step as u64;
            if bus.is_reset_requested() {
                return Ok(StepOutcome::SystemReset);
            }
            return Ok(outcome);
        }

        let hw2 = bus.read_u16(pc.wrapping_add(2))?;
        self.r[15] = next_pc;
        let outcome = if cond_ok {
            self.exec_thumb32(hw1, hw2, pc, pc_plus_4, bus)?
        } else {
            StepOutcome::Executed
        };
        if was_in_it {
            self.advance_it();
        }
        self.insn_count += 1;
        bus.tick_cycles(cycles_per_step);
        self.cycles += cycles_per_step as u64;
        if bus.is_reset_requested() {
            return Ok(StepOutcome::SystemReset);
        }
        Ok(outcome)
    }

    fn exec_thumb16<B: ArmBus>(
        &mut self,
        hw: u16,
        pc: u32,
        pc_plus_4: u32,
        in_it: bool,
        bus: &mut B,
    ) -> Result<StepOutcome, BusFault> {
        let setflags = !in_it;
        let op6 = hw >> 10;
        match hw >> 13 {
            // Shift (imm), add, subtract, move, compare
            0b000 => {
                let rd = (hw & 7) as usize;
                let rm = ((hw >> 3) & 7) as usize;
                let imm5 = ((hw >> 6) & 0x1F) as u32;
                let sub = (hw >> 11) & 3;
                match sub {
                    0 => {
                        let (res, c) = self.shift_c(self.r[rm], 0, imm5, self.c);
                        self.r[rd] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                        }
                    }
                    1 => {
                        let amt = if imm5 == 0 { 32 } else { imm5 };
                        let (res, c) = self.shift_c(self.r[rm], 1, amt, self.c);
                        self.r[rd] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                        }
                    }
                    2 => {
                        let amt = if imm5 == 0 { 32 } else { imm5 };
                        let (res, c) = self.shift_c(self.r[rm], 2, amt, self.c);
                        self.r[rd] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                        }
                    }
                    _ => {
                        // Add/sub reg or 3-bit imm
                        let rn = rm;
                        let op = (hw >> 9) & 3;
                        let b = match op {
                            0 | 1 => self.r[((hw >> 6) & 7) as usize],
                            _ => ((hw >> 6) & 7) as u32,
                        };
                        let is_sub = (op & 1) != 0;
                        let (res, c, v) = if is_sub {
                            Self::add_with_carry(self.r[rn], !b, true)
                        } else {
                            Self::add_with_carry(self.r[rn], b, false)
                        };
                        self.r[rd] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                    }
                }
                return Ok(StepOutcome::Executed);
            }
            // MOV / CMP / ADD / SUB 8-bit imm
            0b001 => {
                let rdn = ((hw >> 8) & 7) as usize;
                let imm8 = (hw & 0xFF) as u32;
                match (hw >> 11) & 3 {
                    0 => {
                        self.r[rdn] = imm8;
                        if setflags {
                            self.set_nz(imm8);
                        }
                    }
                    1 => {
                        let (res, c, v) = Self::add_with_carry(self.r[rdn], !imm8, true);
                        self.set_nz(res);
                        self.c = c;
                        self.v = v;
                    }
                    2 => {
                        let (res, c, v) = Self::add_with_carry(self.r[rdn], imm8, false);
                        self.r[rdn] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                    }
                    _ => {
                        let (res, c, v) = Self::add_with_carry(self.r[rdn], !imm8, true);
                        self.r[rdn] = res;
                        if setflags {
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                    }
                }
                return Ok(StepOutcome::Executed);
            }
            0b010 => {
                if op6 == 0b010000 {
                    // Data-processing register (16 ops)
                    let rdn = (hw & 7) as usize;
                    let rm = ((hw >> 3) & 7) as usize;
                    let a = self.r[rdn];
                    let b = self.r[rm];
                    match (hw >> 6) & 0xF {
                        0x0 => {
                            let res = a & b;
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                        0x1 => {
                            let res = a ^ b;
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                        0x2 => {
                            let (res, c) = self.shift_c(a, 0, b & 0xFF, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; }
                        }
                        0x3 => {
                            let (res, c) = self.shift_c(a, 1, b & 0xFF, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; }
                        }
                        0x4 => {
                            let (res, c) = self.shift_c(a, 2, b & 0xFF, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; }
                        }
                        0x5 => {
                            let (res, c, v) = Self::add_with_carry(a, b, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; self.v = v; }
                        }
                        0x6 => {
                            let (res, c, v) = Self::add_with_carry(a, !b, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; self.v = v; }
                        }
                        0x7 => {
                            let (res, c) = self.shift_c(a, 3, b & 0xFF, self.c);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; }
                        }
                        0x8 => {
                            self.set_nz(a & b);
                        }
                        0x9 => {
                            let (res, c, v) = Self::add_with_carry(!b, 0, true);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); self.c = c; self.v = v; }
                        }
                        0xA => {
                            let (res, c, v) = Self::add_with_carry(a, !b, true);
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                        0xB => {
                            let (res, c, v) = Self::add_with_carry(a, b, false);
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                        0xC => {
                            let res = a | b;
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                        0xD => {
                            let res = a.wrapping_mul(b);
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                        0xE => {
                            let res = a & !b;
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                        _ => {
                            let res = !b;
                            self.r[rdn] = res;
                            if setflags { self.set_nz(res); }
                        }
                    }
                    return Ok(StepOutcome::Executed);
                }
                if op6 == 0b010001 {
                    // Special data & branch/exchange
                    let rm = ((hw >> 3) & 0xF) as usize;
                    let rdn = (((hw >> 4) & 8) | (hw & 7)) as usize;
                    match (hw >> 8) & 3 {
                        0 => {
                            let res = self.read_reg(rdn, pc_plus_4)
                                .wrapping_add(self.read_reg(rm, pc_plus_4));
                            if rdn == 15 {
                                self.r[15] = res & !1;
                            } else {
                                self.r[rdn] = res;
                            }
                        }
                        1 => {
                            let a = self.read_reg(rdn, pc_plus_4);
                            let b = self.read_reg(rm, pc_plus_4);
                            let (res, c, v) = Self::add_with_carry(a, !b, true);
                            self.set_nz(res);
                            self.c = c;
                            self.v = v;
                        }
                        2 => {
                            let val = self.read_reg(rm, pc_plus_4);
                            if rdn == 15 {
                                self.r[15] = val & !1;
                            } else {
                                self.r[rdn] = val;
                            }
                        }
                        _ => {
                            let link = (hw & 0x80) != 0;
                            let target = self.read_reg(rm, pc_plus_4);
                            if link {
                                self.r[14] = (pc.wrapping_add(2)) | 1;
                                self.r[15] = target & !1;
                            } else {
                                self.write_pc_or_exc_return(target, bus)?;
                            }
                        }
                    }
                    return Ok(StepOutcome::Executed);
                }
                if (hw >> 11) == 0b01001 {
                    // LDR (literal)
                    let rt = ((hw >> 8) & 7) as usize;
                    let imm = ((hw & 0xFF) as u32) << 2;
                    let addr = (pc_plus_4 & !3).wrapping_add(imm);
                    self.r[rt] = bus.read_u32(addr)?;
                    return Ok(StepOutcome::Executed);
                }
                // Load/store register offset (0101xx)
                let rt = (hw & 7) as usize;
                let rn = ((hw >> 3) & 7) as usize;
                let rm = ((hw >> 6) & 7) as usize;
                let addr = self.r[rn].wrapping_add(self.r[rm]);
                match (hw >> 9) & 7 {
                    0 => bus.write_u32(addr, self.r[rt])?,
                    1 => bus.write_u16(addr, self.r[rt] as u16)?,
                    2 => bus.write_u8(addr, self.r[rt] as u8)?,
                    3 => self.r[rt] = (bus.read_u8(addr)? as i8) as i32 as u32,
                    4 => self.r[rt] = bus.read_u32(addr)?,
                    5 => self.r[rt] = bus.read_u16(addr)? as u32,
                    6 => self.r[rt] = bus.read_u8(addr)? as u32,
                    _ => self.r[rt] = (bus.read_u16(addr)? as i16) as i32 as u32,
                }
                return Ok(StepOutcome::Executed);
            }
            // LDR/STR word/byte immediate offset
            0b011 => {
                let rt = (hw & 7) as usize;
                let rn = ((hw >> 3) & 7) as usize;
                let imm5 = ((hw >> 6) & 0x1F) as u32;
                match (hw >> 11) & 3 {
                    0 => bus.write_u32(self.r[rn].wrapping_add(imm5 << 2), self.r[rt])?,
                    1 => self.r[rt] = bus.read_u32(self.r[rn].wrapping_add(imm5 << 2))?,
                    2 => bus.write_u8(self.r[rn].wrapping_add(imm5), self.r[rt] as u8)?,
                    _ => self.r[rt] = bus.read_u8(self.r[rn].wrapping_add(imm5))? as u32,
                }
                return Ok(StepOutcome::Executed);
            }
            // LDRH/STRH immediate + LDR/STR SP-relative
            0b100 => {
                match (hw >> 11) & 3 {
                    0 => {
                        let rt = (hw & 7) as usize;
                        let rn = ((hw >> 3) & 7) as usize;
                        let imm = (((hw >> 6) & 0x1F) as u32) << 1;
                        bus.write_u16(self.r[rn].wrapping_add(imm), self.r[rt] as u16)?;
                    }
                    1 => {
                        let rt = (hw & 7) as usize;
                        let rn = ((hw >> 3) & 7) as usize;
                        let imm = (((hw >> 6) & 0x1F) as u32) << 1;
                        self.r[rt] = bus.read_u16(self.r[rn].wrapping_add(imm))? as u32;
                    }
                    2 => {
                        let rt = ((hw >> 8) & 7) as usize;
                        let imm = ((hw & 0xFF) as u32) << 2;
                        bus.write_u32(self.r[13].wrapping_add(imm), self.r[rt])?;
                    }
                    _ => {
                        let rt = ((hw >> 8) & 7) as usize;
                        let imm = ((hw & 0xFF) as u32) << 2;
                        self.r[rt] = bus.read_u32(self.r[13].wrapping_add(imm))?;
                    }
                }
                return Ok(StepOutcome::Executed);
            }
            // ADR / ADD SP imm / Misc 16-bit
            0b101 => {
                if (hw & 0xF000) == 0xA000 {
                    let rd = ((hw >> 8) & 7) as usize;
                    let imm = ((hw & 0xFF) as u32) << 2;
                    if (hw & 0x0800) == 0 {
                        self.r[rd] = (pc_plus_4 & !3).wrapping_add(imm);
                    } else {
                        self.r[rd] = self.r[13].wrapping_add(imm);
                    }
                    return Ok(StepOutcome::Executed);
                }
                // Misc 0xBxxx
                match (hw >> 8) & 0xF {
                    0x0 => {
                        let imm = ((hw & 0x7F) as u32) << 2;
                        if (hw & 0x80) != 0 {
                            self.r[13] = self.r[13].wrapping_sub(imm);
                        } else {
                            self.r[13] = self.r[13].wrapping_add(imm);
                        }
                    }
                    0x1 | 0x3 | 0x9 | 0xB => {
                        // CBZ / CBNZ
                        let rn = (hw & 7) as usize;
                        let nonzero = (hw & 0x0800) != 0;
                        let i = ((hw >> 9) & 1) as u32;
                        let imm5 = ((hw >> 3) & 0x1F) as u32;
                        let offset = (i << 6) | (imm5 << 1);
                        let taken = if nonzero { self.r[rn] != 0 } else { self.r[rn] == 0 };
                        if taken {
                            self.r[15] = pc_plus_4.wrapping_add(offset);
                        }
                    }
                    0x2 => {
                        // SXTH / SXTB / UXTH / UXTB
                        let rd = (hw & 7) as usize;
                        let rm = ((hw >> 3) & 7) as usize;
                        self.r[rd] = match (hw >> 6) & 3 {
                            0 => (self.r[rm] as u16 as i16) as i32 as u32,
                            1 => (self.r[rm] as u8 as i8) as i32 as u32,
                            2 => (self.r[rm] as u16) as u32,
                            _ => (self.r[rm] as u8) as u32,
                        };
                    }
                    0x4 | 0x5 => {
                        // PUSH {reg_list, lr?}
                        let mut regs = (hw & 0xFF) as u32;
                        if (hw & 0x0100) != 0 {
                            regs |= 1 << 14;
                        }
                        let count = regs.count_ones();
                        let mut addr = self.r[13].wrapping_sub(count * 4);
                        self.r[13] = addr;
                        for r in 0..16usize {
                            if (regs & (1 << r)) != 0 {
                                bus.write_u32(addr, self.r[r])?;
                                addr = addr.wrapping_add(4);
                            }
                        }
                    }
                    0x6 => {
                        // CPSID / CPSIE
                        if (hw & 0x00E0) == 0x0060 {
                            let disable = (hw & 0x0010) != 0;
                            if (hw & 0x0002) != 0 {
                                self.primask = if disable { 1 } else { 0 };
                            }
                        }
                    }
                    0xA => {
                        // REV / REV16 / REVSH
                        let rd = (hw & 7) as usize;
                        let rm = ((hw >> 3) & 7) as usize;
                        let v = self.r[rm];
                        self.r[rd] = match (hw >> 6) & 3 {
                            0 => v.swap_bytes(),
                            1 => ((v & 0x00FF_00FF) << 8) | ((v & 0xFF00_FF00) >> 8),
                            3 => ((v as u16).swap_bytes() as i16) as i32 as u32,
                            _ => return Ok(StepOutcome::Trap { pc, detail: "unknown 16-bit rev" }),
                        };
                    }
                    0xC | 0xD => {
                        // POP {reg_list, pc?}
                        let mut regs = (hw & 0xFF) as u32;
                        if (hw & 0x0100) != 0 {
                            regs |= 1 << 15;
                        }
                        let mut addr = self.r[13];
                        let mut new_pc = None;
                        for r in 0..16usize {
                            if (regs & (1 << r)) != 0 {
                                let v = bus.read_u32(addr)?;
                                addr = addr.wrapping_add(4);
                                if r == 15 {
                                    new_pc = Some(v);
                                } else {
                                    self.r[r] = v;
                                }
                            }
                        }
                        self.r[13] = addr;
                        if let Some(target) = new_pc {
                            self.write_pc_or_exc_return(target, bus)?;
                        }
                    }
                    0xE => {
                        return Ok(StepOutcome::Trap { pc, detail: "bkpt" });
                    }
                    0xF => {
                        // Hints (NOP, YIELD, WFE, WFI, SEV)
                        match hw & 0xFF {
                            0x00 | 0x10 | 0x20 | 0x40 => {}
                            0x30 => {
                                self.in_wfi = true;
                                return Ok(StepOutcome::Wfi);
                            }
                            _ => {}
                        }
                    }
                    _ => {
                        return Ok(StepOutcome::Trap { pc, detail: "unhandled 0xBxxx thumb16" });
                    }
                }
                return Ok(StepOutcome::Executed);
            }
            // LDM / STM / Conditional branch / SVC
            0b110 => {
                if (hw & 0xF000) == 0xC000 {
                    let rn = ((hw >> 8) & 7) as usize;
                    let regs = (hw & 0xFF) as u32;
                    let is_load = (hw & 0x0800) != 0;
                    let mut addr = self.r[rn];
                    if is_load {
                        for r in 0..8usize {
                            if (regs & (1 << r)) != 0 {
                                self.r[r] = bus.read_u32(addr)?;
                                addr = addr.wrapping_add(4);
                            }
                        }
                        if (regs & (1 << rn)) == 0 {
                            self.r[rn] = addr;
                        }
                    } else {
                        for r in 0..8usize {
                            if (regs & (1 << r)) != 0 {
                                bus.write_u32(addr, self.r[r])?;
                                addr = addr.wrapping_add(4);
                            }
                        }
                        self.r[rn] = addr;
                    }
                    return Ok(StepOutcome::Executed);
                }
                let cond = ((hw >> 8) & 0xF) as u8;
                if cond == 0xE {
                    return Ok(StepOutcome::Trap { pc, detail: "udf16" });
                }
                if cond == 0xF {
                    return Ok(StepOutcome::Trap { pc, detail: "svc" });
                }
                if self.cond_passed(cond) {
                    let imm = ((hw & 0xFF) as i8 as i32) << 1;
                    self.r[15] = pc_plus_4.wrapping_add(imm as u32);
                }
                return Ok(StepOutcome::Executed);
            }
            // Unconditional 16-bit branch `B`
            _ => {
                if (hw >> 11) == 0b11100 {
                    let raw = (hw & 0x7FF) as i32;
                    let simm = ((raw << 21) >> 20) as u32;
                    self.r[15] = pc_plus_4.wrapping_add(simm);
                    return Ok(StepOutcome::Executed);
                }
                return Ok(StepOutcome::Trap { pc, detail: "invalid thumb16" });
            }
        }
    }

    fn exec_thumb32<B: ArmBus>(
        &mut self,
        hw1: u16,
        hw2: u16,
        pc: u32,
        pc_plus_4: u32,
        bus: &mut B,
    ) -> Result<StepOutcome, BusFault> {
        let op1 = (hw1 >> 11) & 3;
        let op2 = (hw1 >> 4) & 0x7F;
        let op = (hw2 >> 15) & 1;

        match (op1, op2, op) {
            // 1. Load/store multiple (STM, LDM, PUSH.W, POP.W)
            (0b01, x, _) if (x & 0x64) == 0x00 => {
                let l = ((hw1 >> 4) & 1) != 0;
                let w = ((hw1 >> 5) & 1) != 0;
                let opc = (hw1 >> 7) & 3; // 1 = IA, 2 = DB
                let rn = (hw1 & 0xF) as usize;
                let regs = hw2 as u32;
                let count = regs.count_ones();
                let base = self.r[rn];
                let mut addr = match opc {
                    1 => base,
                    2 => base.wrapping_sub(count * 4),
                    _ => return Ok(StepOutcome::Trap { pc, detail: "bad ldm/stm mode" }),
                };
                let mut new_pc = None;
                for r in 0..16usize {
                    if (regs & (1 << r)) != 0 {
                        if l {
                            let v = bus.read_u32(addr)?;
                            if r == 15 {
                                new_pc = Some(v);
                            } else {
                                self.r[r] = v;
                            }
                        } else {
                            bus.write_u32(addr, self.r[r])?;
                        }
                        addr = addr.wrapping_add(4);
                    }
                }
                if w && (!l || (regs & (1 << rn)) == 0) {
                    self.r[rn] = if opc == 1 {
                        base.wrapping_add(count * 4)
                    } else {
                        base.wrapping_sub(count * 4)
                    };
                }
                if let Some(target) = new_pc {
                    self.write_pc_or_exc_return(target, bus)?;
                }
                return Ok(StepOutcome::Executed);
            }

            // 2. Load/store dual, load/store exclusive, table branch (TBB / TBH)
            (0b01, x, _) if (x & 0x64) == 0x04 => {
                let p = ((hw1 >> 8) & 1) != 0;
                let u = ((hw1 >> 7) & 1) != 0;
                let w = ((hw1 >> 5) & 1) != 0;
                let l = ((hw1 >> 4) & 1) != 0;
                if !p && !w {
                    // TBB / TBH / LDREX / STREX
                    let rn = (hw1 & 0xF) as usize;
                    let rm = (hw2 & 0xF) as usize;
                    if u && l && ((hw2 >> 5) & 0x7) == 0 {
                        let is_h = ((hw2 >> 4) & 1) != 0;
                        let base = self.read_reg(rn, pc_plus_4);
                        let halfwords = if is_h {
                            bus.read_u16(base.wrapping_add(self.r[rm] << 1))? as u32
                        } else {
                            bus.read_u8(base.wrapping_add(self.r[rm]))? as u32
                        };
                        self.r[15] = pc_plus_4.wrapping_add(halfwords << 1);
                        return Ok(StepOutcome::Executed);
                    }
                    // LDREX / STREX fallback (single-core atomic)
                    let rt = ((hw2 >> 12) & 0xF) as usize;
                    let rd = ((hw2 >> 8) & 0xF) as usize;
                    let imm = ((hw2 & 0xFF) as u32) << 2;
                    let addr = self.r[rn].wrapping_add(imm);
                    if !u {
                        if l {
                            self.r[rt] = bus.read_u32(addr)?;
                        } else {
                            bus.write_u32(addr, self.r[rt])?;
                            self.r[rd] = 0;
                        }
                        return Ok(StepOutcome::Executed);
                    }
                    return Ok(StepOutcome::Trap { pc, detail: "unhandled ldrex/tbx" });
                }
                // LDRD / STRD (immediate / literal)
                let rn = (hw1 & 0xF) as usize;
                let rt = ((hw2 >> 12) & 0xF) as usize;
                let rt2 = ((hw2 >> 8) & 0xF) as usize;
                let imm = ((hw2 & 0xFF) as u32) << 2;
                let base = if rn == 15 { pc_plus_4 & !3 } else { self.r[rn] };
                let offset_addr = if u { base.wrapping_add(imm) } else { base.wrapping_sub(imm) };
                let addr = if p { offset_addr } else { base };
                if l {
                    self.r[rt] = bus.read_u32(addr)?;
                    self.r[rt2] = bus.read_u32(addr.wrapping_add(4))?;
                } else {
                    bus.write_u32(addr, self.r[rt])?;
                    bus.write_u32(addr.wrapping_add(4), self.r[rt2])?;
                }
                if w {
                    self.r[rn] = offset_addr;
                }
                return Ok(StepOutcome::Executed);
            }

            // 3. Data-processing (shifted register) + PKHBT / PKHTB
            (0b01, x, _) if (x & 0x60) == 0x20 => {
                let op_dp = (hw1 >> 5) & 0xF;
                let s = ((hw1 >> 4) & 1) != 0;
                let rn = (hw1 & 0xF) as usize;
                let rd = ((hw2 >> 8) & 0xF) as usize;
                let rm = (hw2 & 0xF) as usize;
                let imm3 = ((hw2 >> 12) & 7) as u32;
                let imm2 = ((hw2 >> 6) & 3) as u32;
                let imm5 = (imm3 << 2) | imm2;
                let stype = ((hw2 >> 4) & 3) as u8;

                if op_dp == 0b0110 && !s && (hw2 & 0x0010) == 0 {
                    // PKHBT / PKHTB
                    let tb = (hw2 & 0x0020) != 0;
                    let (shifted, _) = if tb {
                        self.shift_imm_c(self.r[rm], 2, imm5, self.c)
                    } else {
                        self.shift_imm_c(self.r[rm], 0, imm5, self.c)
                    };
                    let res = if tb {
                        (self.r[rn] & 0xFFFF_0000) | (shifted & 0x0000_FFFF)
                    } else {
                        (shifted & 0xFFFF_0000) | (self.r[rn] & 0x0000_FFFF)
                    };
                    self.r[rd] = res;
                    return Ok(StepOutcome::Executed);
                }

                let (shifted, shift_c) = self.shift_imm_c(self.r[rm], stype, imm5, self.c);
                let a = self.r[rn];
                match op_dp {
                    0x0 => {
                        // AND / TST
                        let res = a & shifted;
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = shift_c; }
                    }
                    0x1 => {
                        // BIC
                        let res = a & !shifted;
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = shift_c; }
                    }
                    0x2 => {
                        // ORR / MOV (shifted)
                        let res = if rn == 15 { shifted } else { a | shifted };
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = shift_c; }
                    }
                    0x3 => {
                        // ORN / MVN
                        let res = if rn == 15 { !shifted } else { a | !shifted };
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = shift_c; }
                    }
                    0x4 => {
                        // EOR / TEQ
                        let res = a ^ shifted;
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = shift_c; }
                    }
                    0x8 => {
                        // ADD / CMN
                        let (res, c, v) = Self::add_with_carry(a, shifted, false);
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xA => {
                        // ADC
                        let (res, c, v) = Self::add_with_carry(a, shifted, self.c);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xB => {
                        // SBC
                        let (res, c, v) = Self::add_with_carry(a, !shifted, self.c);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xD => {
                        // SUB / CMP
                        let (res, c, v) = Self::add_with_carry(a, !shifted, true);
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xE => {
                        // RSB
                        let (res, c, v) = Self::add_with_carry(!a, shifted, true);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled dp shifted reg" }),
                }
                return Ok(StepOutcome::Executed);
            }

            // 4. Data-processing (modified immediate): op1=10, hw1[9]=0 (`op2 & 0x20 == 0`), op=0
            (0b10, x, 0) if (x & 0x20) == 0 => {
                let op_dp = (hw1 >> 5) & 0xF;
                let s = ((hw1 >> 4) & 1) != 0;
                let rn = (hw1 & 0xF) as usize;
                let rd = ((hw2 >> 8) & 0xF) as usize;
                let i = ((hw1 >> 10) & 1) as u32;
                let imm3 = ((hw2 >> 12) & 7) as u32;
                let imm8 = (hw2 & 0xFF) as u32;
                let imm12 = (i << 11) | (imm3 << 8) | imm8;
                let (imm, carry_out) = Self::thumb_expand_imm_c(imm12, self.c);
                let a = self.r[rn];
                match op_dp {
                    0x0 => {
                        let res = a & imm;
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = carry_out; }
                    }
                    0x1 => {
                        let res = a & !imm;
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = carry_out; }
                    }
                    0x2 => {
                        let res = if rn == 15 { imm } else { a | imm };
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = carry_out; }
                    }
                    0x3 => {
                        let res = if rn == 15 { !imm } else { a | !imm };
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = carry_out; }
                    }
                    0x4 => {
                        let res = a ^ imm;
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = carry_out; }
                    }
                    0x8 => {
                        let (res, c, v) = Self::add_with_carry(a, imm, false);
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xA => {
                        let (res, c, v) = Self::add_with_carry(a, imm, self.c);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xB => {
                        let (res, c, v) = Self::add_with_carry(a, !imm, self.c);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xD => {
                        let (res, c, v) = Self::add_with_carry(a, !imm, true);
                        if rd != 15 { self.r[rd] = res; }
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    0xE => {
                        let (res, c, v) = Self::add_with_carry(!a, imm, true);
                        self.r[rd] = res;
                        if s { self.set_nz(res); self.c = c; self.v = v; }
                    }
                    _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled dp mod imm" }),
                }
                return Ok(StepOutcome::Executed);
            }

            // 5. Data-processing (plain binary immediate): MOVW, MOVT, ADDW, SUBW, BFI, BFC, UBFX, SBFX, SSAT, USAT
            (0b10, x, 0) if (x & 0x20) != 0 => {
                let op_bi = (hw1 >> 4) & 0x1F;
                let rn = (hw1 & 0xF) as usize;
                let rd = ((hw2 >> 8) & 0xF) as usize;
                let i = ((hw1 >> 10) & 1) as u32;
                let imm3 = ((hw2 >> 12) & 7) as u32;
                let imm8 = (hw2 & 0xFF) as u32;
                match op_bi {
                    0x00 => {
                        // ADDW / ADR (add)
                        let imm12 = (i << 11) | (imm3 << 8) | imm8;
                        let base = if rn == 15 { pc_plus_4 & !3 } else { self.r[rn] };
                        self.r[rd] = base.wrapping_add(imm12);
                    }
                    0x04 => {
                        // MOVW
                        let imm16 = ((hw1 as u32 & 0xF) << 12) | (i << 11) | (imm3 << 8) | imm8;
                        self.r[rd] = imm16;
                    }
                    0x0A => {
                        // SUBW / ADR (sub)
                        let imm12 = (i << 11) | (imm3 << 8) | imm8;
                        let base = if rn == 15 { pc_plus_4 & !3 } else { self.r[rn] };
                        self.r[rd] = base.wrapping_sub(imm12);
                    }
                    0x0C => {
                        // MOVT
                        let imm16 = ((hw1 as u32 & 0xF) << 12) | (i << 11) | (imm3 << 8) | imm8;
                        self.r[rd] = (self.r[rd] & 0x0000_FFFF) | (imm16 << 16);
                    }
                    0x14 => {
                        // SBFX
                        let lsbit = (imm3 << 2) | (((hw2 >> 6) & 3) as u32);
                        let widthm1 = (hw2 & 0x1F) as u32;
                        let width = widthm1 + 1;
                        let v = (self.r[rn] >> lsbit) << (32 - width);
                        self.r[rd] = ((v as i32) >> (32 - width)) as u32;
                    }
                    0x16 => {
                        // BFI / BFC
                        let lsbit = (imm3 << 2) | (((hw2 >> 6) & 3) as u32);
                        let msbit = (hw2 & 0x1F) as u32;
                        let width = msbit.saturating_sub(lsbit) + 1;
                        let mask = if width >= 32 { u32::MAX } else { (1u32 << width) - 1 };
                        let src = if rn == 15 { 0 } else { self.r[rn] & mask };
                        self.r[rd] = (self.r[rd] & !(mask << lsbit)) | (src << lsbit);
                    }
                    0x1C => {
                        // UBFX
                        let lsbit = (imm3 << 2) | (((hw2 >> 6) & 3) as u32);
                        let widthm1 = (hw2 & 0x1F) as u32;
                        let width = widthm1 + 1;
                        let mask = if width >= 32 { u32::MAX } else { (1u32 << width) - 1 };
                        self.r[rd] = (self.r[rn] >> lsbit) & mask;
                    }
                    0x10 | 0x12 => {
                        // SSAT
                        let sh = ((hw1 >> 5) & 1) != 0;
                        let imm5 = (imm3 << 2) | (((hw2 >> 6) & 3) as u32);
                        let sat_bits = (hw2 & 0x1F) + 1;
                        let (opv, _) = self.shift_imm_c(self.r[rn], if sh { 2 } else { 0 }, imm5, false);
                        let sval = opv as i32;
                        let maxv = (1i64 << (sat_bits - 1)) - 1;
                        let minv = -(1i64 << (sat_bits - 1));
                        let clamped = (sval as i64).clamp(minv, maxv);
                        if clamped != sval as i64 { self.q = true; }
                        self.r[rd] = clamped as i32 as u32;
                    }
                    0x18 | 0x1A => {
                        // USAT
                        let sh = ((hw1 >> 5) & 1) != 0;
                        let imm5 = (imm3 << 2) | (((hw2 >> 6) & 3) as u32);
                        let sat_bits = (hw2 & 0x1F) as u32;
                        let (opv, _) = self.shift_imm_c(self.r[rn], if sh { 2 } else { 0 }, imm5, false);
                        let sval = opv as i32;
                        let maxv = (1i64 << sat_bits) - 1;
                        let clamped = (sval as i64).clamp(0, maxv);
                        if clamped != sval as i64 { self.q = true; }
                        self.r[rd] = clamped as u32;
                    }
                    _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled plain binary imm" }),
                }
                return Ok(StepOutcome::Executed);
            }

            // 6. Branches & Miscellaneous Control (B.W, B<cond>.W, BL, MRS, MSR, DMB, DSB, ISB, NOP.W)
            (0b10, _, 1) => {
                let op_ctrl = (hw2 >> 12) & 7;
                if (op_ctrl & 0b101) == 0b000 {
                    // Conditional branch B<cond>.W or Misc control (MSR / MRS / Barriers)
                    let op_hi = (hw1 >> 4) & 0x7F;
                    if (op_hi & 0x38) != 0x38 {
                        // B<cond>.W
                        let cond = ((hw1 >> 6) & 0xF) as u8;
                        if self.cond_passed(cond) {
                            let s = ((hw1 >> 10) & 1) as u32;
                            let j1 = ((hw2 >> 13) & 1) as u32;
                            let j2 = ((hw2 >> 11) & 1) as u32;
                            let imm6 = (hw1 & 0x3F) as u32;
                            let imm11 = (hw2 & 0x7FF) as u32;
                            let raw = (s << 20) | (j2 << 19) | (j1 << 18) | (imm6 << 12) | (imm11 << 1);
                            let simm = (((raw as i32) << 11) >> 11) as u32;
                            self.r[15] = pc_plus_4.wrapping_add(simm);
                        }
                        return Ok(StepOutcome::Executed);
                    }
                    // Misc control: MSR (011100x), Barriers/Hints (0111011), MRS (011111x)
                    match op_hi {
                        0x38 | 0x39 => {
                            // MSR <spec_reg>, Rn
                            let rn = (hw1 & 0xF) as usize;
                            let sysm = (hw2 & 0xFF) as u8;
                            match sysm {
                                0x10 => self.primask = self.r[rn] & 1,
                                0x11 => self.basepri = self.r[rn] & 0xFF,
                                0x12 => {
                                    let v = self.r[rn] & 0xFF;
                                    if v != 0 && (self.basepri == 0 || v < self.basepri) {
                                        self.basepri = v;
                                    }
                                }
                                0x08 => self.r[13] = self.r[rn],
                                _ => {}
                            }
                        }
                        0x3B => {
                            // DSB / DMB / ISB / CLREX
                        }
                        0x3A => {
                            // Hints (NOP.W / WFI.W)
                            if (hw2 & 0xFF) == 0x03 {
                                self.in_wfi = true;
                                return Ok(StepOutcome::Wfi);
                            }
                        }
                        0x3E | 0x3F => {
                            // MRS Rd, <spec_reg>
                            let rd = ((hw2 >> 8) & 0xF) as usize;
                            let sysm = (hw2 & 0xFF) as u8;
                            self.r[rd] = match sysm {
                                0x10 => self.primask & 1,
                                0x11 | 0x12 => self.basepri & 0xFF,
                                0x08 => self.r[13],
                                0x05 => self.ipsr,
                                0x00..=0x03 => self.xpsr(),
                                _ => 0,
                            };
                        }
                        _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled misc ctrl" }),
                    }
                    return Ok(StepOutcome::Executed);
                }
                // Unconditional B.W (op_ctrl & 5 == 1) or BL (op_ctrl & 5 == 5)
                let s = ((hw1 >> 10) & 1) as u32;
                let j1 = ((hw2 >> 13) & 1) as u32;
                let j2 = ((hw2 >> 11) & 1) as u32;
                let i1 = (!(j1 ^ s)) & 1;
                let i2 = (!(j2 ^ s)) & 1;
                let imm10 = (hw1 & 0x3FF) as u32;
                let imm11 = (hw2 & 0x7FF) as u32;
                let raw = (s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1);
                let simm = (((raw as i32) << 7) >> 7) as u32;
                if (op_ctrl & 4) != 0 {
                    // BL
                    self.r[14] = pc_plus_4 | 1;
                }
                self.r[15] = pc_plus_4.wrapping_add(simm);
                return Ok(StepOutcome::Executed);
            }

            // 7. Store single data item (STR.W / STRB.W / STRH.W)
            (0b11, x, _) if (x & 0x71) == 0x00 => {
                let size = (hw1 >> 5) & 3; // 0=B, 1=H, 2=W
                let is_imm12 = ((hw1 >> 7) & 1) != 0;
                let rn = (hw1 & 0xF) as usize;
                let rt = ((hw2 >> 12) & 0xF) as usize;
                let (addr, wb_addr) = if is_imm12 {
                    (self.r[rn].wrapping_add((hw2 & 0xFFF) as u32), None)
                } else if (hw2 & 0x0800) == 0 {
                    // Register offset
                    let rm = (hw2 & 0xF) as usize;
                    let shift = ((hw2 >> 4) & 3) as u32;
                    (self.r[rn].wrapping_add(self.r[rm] << shift), None)
                } else {
                    // 8-bit imm pre/post-indexed
                    let p = ((hw2 >> 10) & 1) != 0;
                    let u = ((hw2 >> 9) & 1) != 0;
                    let w = ((hw2 >> 8) & 1) != 0;
                    let imm8 = (hw2 & 0xFF) as u32;
                    let base = self.r[rn];
                    let off_addr = if u { base.wrapping_add(imm8) } else { base.wrapping_sub(imm8) };
                    (if p { off_addr } else { base }, if w { Some(off_addr) } else { None })
                };
                match size {
                    0 => bus.write_u8(addr, self.r[rt] as u8)?,
                    1 => bus.write_u16(addr, self.r[rt] as u16)?,
                    2 => bus.write_u32(addr, self.r[rt])?,
                    _ => return Ok(StepOutcome::Trap { pc, detail: "bad str.w size" }),
                }
                if let Some(wb) = wb_addr {
                    self.r[rn] = wb;
                }
                return Ok(StepOutcome::Executed);
            }

            // 8. Load single data item (LDR/LDRB/LDRH/LDRSB/LDRSH .W)
            (0b11, x, _) if (x & 0x61) == 0x01 || (x & 0x67) == 0x01 || ((x & 0x60) == 0x00 && (x & 1) == 1) => {
                let size = (hw1 >> 5) & 3; // 0=B, 1=H, 2=W
                let is_signed = ((hw1 >> 8) & 1) != 0;
                let is_imm12_or_u = ((hw1 >> 7) & 1) != 0;
                let rn = (hw1 & 0xF) as usize;
                let rt = ((hw2 >> 12) & 0xF) as usize;

                let (addr, wb_addr) = if rn == 15 {
                    let imm12 = (hw2 & 0xFFF) as u32;
                    let base = pc_plus_4 & !3;
                    (if is_imm12_or_u { base.wrapping_add(imm12) } else { base.wrapping_sub(imm12) }, None)
                } else if is_imm12_or_u {
                    (self.r[rn].wrapping_add((hw2 & 0xFFF) as u32), None)
                } else if (hw2 & 0x0800) == 0 {
                    let rm = (hw2 & 0xF) as usize;
                    let shift = ((hw2 >> 4) & 3) as u32;
                    (self.r[rn].wrapping_add(self.r[rm] << shift), None)
                } else {
                    let p = ((hw2 >> 10) & 1) != 0;
                    let u = ((hw2 >> 9) & 1) != 0;
                    let w = ((hw2 >> 8) & 1) != 0;
                    let imm8 = (hw2 & 0xFF) as u32;
                    let base = self.r[rn];
                    let off_addr = if u { base.wrapping_add(imm8) } else { base.wrapping_sub(imm8) };
                    (if p { off_addr } else { base }, if w { Some(off_addr) } else { None })
                };

                // PLD / PLI hint if rt == 15 on byte/halfword load
                if rt == 15 && size != 2 {
                    return Ok(StepOutcome::Executed);
                }

                let val = match (size, is_signed) {
                    (0, false) => bus.read_u8(addr)? as u32,
                    (0, true) => (bus.read_u8(addr)? as i8) as i32 as u32,
                    (1, false) => bus.read_u16(addr)? as u32,
                    (1, true) => (bus.read_u16(addr)? as i16) as i32 as u32,
                    (2, false) => bus.read_u32(addr)?,
                    _ => return Ok(StepOutcome::Trap { pc, detail: "bad ldr.w size" }),
                };
                if let Some(wb) = wb_addr {
                    self.r[rn] = wb;
                }
                if rt == 15 {
                    self.write_pc_or_exc_return(val, bus)?;
                } else {
                    self.r[rt] = val;
                }
                return Ok(StepOutcome::Executed);
            }

            // 9. Data-processing (register): shifts, sign/zero extend + add, parallel saturating (UQADD8/16, UQSUB16), QADD, CLZ, REV, RBIT
            (0b11, x, _) if (x & 0x70) == 0x20 => {
                let op1_dp = (hw1 >> 4) & 0xF;
                let rn = (hw1 & 0xF) as usize;
                let rd = ((hw2 >> 8) & 0xF) as usize;
                let rm = (hw2 & 0xF) as usize;
                let op2_dp = (hw2 >> 4) & 0xF;

                if op1_dp <= 7 && op2_dp == 0 {
                    // Register-controlled shift: LSL/LSR/ASR/ROR .W
                    let s = (op1_dp & 1) != 0;
                    let stype = ((op1_dp >> 1) & 3) as u8;
                    let (res, c) = self.shift_c(self.r[rn], stype, self.r[rm] & 0xFF, self.c);
                    self.r[rd] = res;
                    if s { self.set_nz(res); self.c = c; }
                    return Ok(StepOutcome::Executed);
                }
                if op1_dp <= 5 && (op2_dp & 0x8) != 0 {
                    // SXTH/SXTB/UXTH/UXTB / SXTAB/UXTAB/UXTAH .W
                    let rot = (((hw2 >> 4) & 3) as u32) * 8;
                    let rval = self.r[rm].rotate_right(rot);
                    let ext = match op1_dp {
                        0 => (rval as u16 as i16) as i32 as u32, // SXTH / SXTAH
                        1 => (rval as u16) as u32,               // UXTH / UXTAH
                        4 => (rval as u8 as i8) as i32 as u32,   // SXTB / SXTAB
                        5 => (rval as u8) as u32,                // UXTB / UXTAB
                        _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled ext.w" }),
                    };
                    self.r[rd] = if rn == 15 { ext } else { self.r[rn].wrapping_add(ext) };
                    return Ok(StepOutcome::Executed);
                }
                if (op1_dp & 0x8) != 0 {
                    // Parallel add/sub (UQADD8/16, UQSUB8/16, etc.) and Misc (QADD, CLZ, REV, RBIT)
                    if (op1_dp & 0xC) == 0x8 && (op2_dp & 0xC) == 0x4 {
                        // Unsigned saturating parallel add/sub (op2 == 0b0101 = UQ...)
                        let a = self.r[rn];
                        let b = self.r[rm];
                        let res = match (op1_dp & 3, op2_dp & 3) {
                            (0, 1) => {
                                // UQADD8
                                let mut out = 0u32;
                                for k in 0..4 {
                                    let sh = k * 8;
                                    let s = ((a >> sh) & 0xFF).saturating_add((b >> sh) & 0xFF).min(0xFF);
                                    out |= s << sh;
                                }
                                out
                            }
                            (1, 1) => {
                                // UQADD16
                                let lo = (a & 0xFFFF).saturating_add(b & 0xFFFF).min(0xFFFF);
                                let hi = (a >> 16).saturating_add(b >> 16).min(0xFFFF);
                                (hi << 16) | lo
                            }
                            (0, 2) => {
                                // UHADD8 (not expected, safe fallback)
                                let mut out = 0u32;
                                for k in 0..4 {
                                    let sh = k * 8;
                                    out |= ((((a >> sh) & 0xFF) + ((b >> sh) & 0xFF)) >> 1) << sh;
                                }
                                out
                            }
                            _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled parallel add" }),
                        };
                        self.r[rd] = res;
                        return Ok(StepOutcome::Executed);
                    }
                    if (op1_dp & 0xC) == 0xC && (op2_dp & 0xC) == 0x4 {
                        // Unsigned saturating parallel sub (UQSUB8/16)
                        let a = self.r[rn];
                        let b = self.r[rm];
                        let res = match (op1_dp & 3, op2_dp & 3) {
                            (0, 1) => {
                                // UQSUB8
                                let mut out = 0u32;
                                for k in 0..4 {
                                    let sh = k * 8;
                                    let s = ((a >> sh) & 0xFF).saturating_sub((b >> sh) & 0xFF);
                                    out |= s << sh;
                                }
                                out
                            }
                            (1, 1) => {
                                // UQSUB16
                                let lo = (a & 0xFFFF).saturating_sub(b & 0xFFFF);
                                let hi = (a >> 16).saturating_sub(b >> 16);
                                (hi << 16) | lo
                            }
                            _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled parallel sub" }),
                        };
                        self.r[rd] = res;
                        return Ok(StepOutcome::Executed);
                    }
                    if op1_dp == 0x8 && (op2_dp & 0xC) == 0x8 {
                        // QADD / QDADD / QSUB / QDSUB
                        let a = self.r[rm] as i32 as i64;
                        let b = self.r[rn] as i32 as i64;
                        let sum = match op2_dp & 3 {
                            0 => a + b,
                            1 => a + (b * 2).clamp(i32::MIN as i64, i32::MAX as i64),
                            2 => a - b,
                            _ => a - (b * 2).clamp(i32::MIN as i64, i32::MAX as i64),
                        };
                        let clamped = sum.clamp(i32::MIN as i64, i32::MAX as i64);
                        if clamped != sum { self.q = true; }
                        self.r[rd] = clamped as i32 as u32;
                        return Ok(StepOutcome::Executed);
                    }
                    if op1_dp == 0x9 && (op2_dp & 0xC) == 0x8 {
                        // REV / REV16 / RBIT / REVSH .W
                        let v = self.r[rm];
                        self.r[rd] = match op2_dp & 3 {
                            0 => v.swap_bytes(),
                            1 => ((v & 0x00FF_00FF) << 8) | ((v & 0xFF00_FF00) >> 8),
                            2 => v.reverse_bits(),
                            _ => ((v as u16).swap_bytes() as i16) as i32 as u32,
                        };
                        return Ok(StepOutcome::Executed);
                    }
                    if op1_dp == 0xB && op2_dp == 0x8 {
                        // CLZ
                        self.r[rd] = self.r[rm].leading_zeros();
                        return Ok(StepOutcome::Executed);
                    }
                }
                return Ok(StepOutcome::Trap { pc, detail: "unhandled dp reg32" });
            }

            // 10. Multiply, multiply-accumulate (MUL, MLA, MLS, SMLABB/BT/TB/TT)
            (0b11, x, _) if (x & 0x78) == 0x30 => {
                let op1_m = (hw1 >> 4) & 7;
                let rn = (hw1 & 0xF) as usize;
                let ra = ((hw2 >> 12) & 0xF) as usize;
                let rd = ((hw2 >> 8) & 0xF) as usize;
                let op2_m = (hw2 >> 4) & 3;
                let rm = (hw2 & 0xF) as usize;
                match (op1_m, op2_m) {
                    (0, 0) => {
                        let prod = self.r[rn].wrapping_mul(self.r[rm]);
                        self.r[rd] = if ra == 15 { prod } else { prod.wrapping_add(self.r[ra]) };
                    }
                    (0, 1) => {
                        let prod = self.r[rn].wrapping_mul(self.r[rm]);
                        self.r[rd] = self.r[ra].wrapping_sub(prod);
                    }
                    (1, _) => {
                        // SMLABB / SMLABT / SMLATB / SMLATT / SMULBB..
                        let n_top = (op2_m & 2) != 0;
                        let m_top = (op2_m & 1) != 0;
                        let a = if n_top { (self.r[rn] >> 16) as i16 } else { self.r[rn] as i16 } as i32;
                        let b = if m_top { (self.r[rm] >> 16) as i16 } else { self.r[rm] as i16 } as i32;
                        let prod = a.wrapping_mul(b) as u32;
                        self.r[rd] = if ra == 15 { prod } else { prod.wrapping_add(self.r[ra]) };
                    }
                    _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled mul32" }),
                }
                return Ok(StepOutcome::Executed);
            }

            // 11. Long multiply & divide (SMULL, UMULL, SMLAL, UMLAL, SDIV, UDIV)
            (0b11, x, _) if (x & 0x78) == 0x38 => {
                let op1_l = (hw1 >> 4) & 7;
                let rn = (hw1 & 0xF) as usize;
                let rd_lo = ((hw2 >> 12) & 0xF) as usize;
                let rd_hi = ((hw2 >> 8) & 0xF) as usize;
                let op2_l = (hw2 >> 4) & 0xF;
                let rm = (hw2 & 0xF) as usize;
                match (op1_l, op2_l) {
                    (0, 0x0) => {
                        // SMULL
                        let res = (self.r[rn] as i32 as i64).wrapping_mul(self.r[rm] as i32 as i64) as u64;
                        self.r[rd_lo] = res as u32;
                        self.r[rd_hi] = (res >> 32) as u32;
                    }
                    (1, 0xF) => {
                        // SDIV
                        let num = self.r[rn] as i32;
                        let den = self.r[rm] as i32;
                        let q = if den == 0 {
                            0
                        } else if num == i32::MIN && den == -1 {
                            i32::MIN
                        } else {
                            num / den
                        };
                        self.r[rd_hi] = q as u32;
                    }
                    (2, 0x0) => {
                        // UMULL
                        let res = (self.r[rn] as u64).wrapping_mul(self.r[rm] as u64);
                        self.r[rd_lo] = res as u32;
                        self.r[rd_hi] = (res >> 32) as u32;
                    }
                    (3, 0xF) => {
                        // UDIV
                        let num = self.r[rn];
                        let den = self.r[rm];
                        self.r[rd_hi] = if den == 0 { 0 } else { num / den };
                    }
                    (4, 0x0) => {
                        // SMLAL
                        let acc = (((self.r[rd_hi] as u64) << 32) | (self.r[rd_lo] as u64)) as i64;
                        let prod = (self.r[rn] as i32 as i64).wrapping_mul(self.r[rm] as i32 as i64);
                        let res = acc.wrapping_add(prod) as u64;
                        self.r[rd_lo] = res as u32;
                        self.r[rd_hi] = (res >> 32) as u32;
                    }
                    (6, 0x0) => {
                        // UMLAL
                        let acc = ((self.r[rd_hi] as u64) << 32) | (self.r[rd_lo] as u64);
                        let res = acc.wrapping_add((self.r[rn] as u64).wrapping_mul(self.r[rm] as u64));
                        self.r[rd_lo] = res as u32;
                        self.r[rd_hi] = (res >> 32) as u32;
                    }
                    _ => return Ok(StepOutcome::Trap { pc, detail: "unhandled long mul/div" }),
                }
                return Ok(StepOutcome::Executed);
            }

            _ => Ok(StepOutcome::Trap {
                pc,
                detail: "unhandled thumb32",
            }),
        }
    }
}
