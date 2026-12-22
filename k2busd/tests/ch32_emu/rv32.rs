#![allow(dead_code)]

use std::cmp::Ordering;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusFault {
    UnmappedRead(u32),
    UnmappedWrite(u32),
    Misaligned(u32),
    FlashCtrlWriteViolation(u32),
}

pub trait MemoryBus {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault>;
    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault>;
    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault>;
    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault>;
    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault>;
    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault>;
    fn take_pending_irq(&mut self) -> Option<u32>;
    /// Optional QingKe V4 PFIC Vector-Table-Free (VTF) direct handler address for `irq`.
    fn vtf_target(&self, _irq: u32) -> Option<u32> {
        None
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepOutcome {
    Ok,
    WfiSleep,
    IrqTaken(u32),
    TrapTaken { cause: u32, pc: u32, tval: u32 },
    BusFault(BusFault),
}

pub const CAUSE_MISALIGNED_FETCH: u32 = 0;
pub const CAUSE_ILLEGAL_INSN: u32 = 2;
pub const CAUSE_BREAKPOINT: u32 = 3;
pub const CAUSE_LOAD_ACCESS_FAULT: u32 = 5;
pub const CAUSE_STORE_ACCESS_FAULT: u32 = 7;
pub const CAUSE_ECALL_M: u32 = 11;

pub struct Rv32Cpu {
    pub x: [u32; 32],
    pub f: [u32; 32],
    pub pc: u32,
    pub fcsr: u32,
    pub mstatus: u32,
    pub mtvec: u32,
    pub mepc: u32,
    pub mcause: u32,
    pub mtval: u32,
    /// QingKe V4F custom CSR `0xBC0` (core pipeline configuration).
    pub csr_corecfgr: u32,
    /// QingKe V4F custom CSR `0x804` (interrupt nesting configuration).
    pub csr_intsyscr: u32,
    pub csr_gintenr_writes: u64,
    pub insn_count: u64,
    pub wfi_count: u64,
    pub waiting_for_irq: bool,
    pub trap_count: u64,
    pub irq_count: u64,
    pub vtf_dispatch_count: u64,
}

impl Rv32Cpu {
    pub fn new(entry_pc: u32) -> Self {
        Self {
            x: [0u32; 32],
            f: [0u32; 32],
            pc: entry_pc,
            fcsr: 0,
            mstatus: 0x0000_1800, // MPP = Machine
            mtvec: 0,
            mepc: 0,
            mcause: 0,
            mtval: 0,
            csr_corecfgr: 0,
            csr_intsyscr: 0,
            csr_gintenr_writes: 0,
            insn_count: 0,
            wfi_count: 0,
            waiting_for_irq: false,
            trap_count: 0,
            irq_count: 0,
            vtf_dispatch_count: 0,
        }
    }

    #[inline]
    fn set_x(&mut self, rd: usize, val: u32) {
        if rd != 0 {
            self.x[rd] = val;
        }
    }

    #[inline]
    fn f32(&self, r: usize) -> f32 {
        f32::from_bits(self.f[r])
    }

    #[inline]
    fn set_f32(&mut self, r: usize, v: f32) {
        self.f[r] = v.to_bits();
    }

    fn dispatch_vector<B: MemoryBus>(&mut self, bus: &mut B, vector_slot: u32, is_irq: bool, cause: u32) -> bool {
        self.mepc = self.pc;
        self.mcause = cause;
        let mie = (self.mstatus >> 3) & 1;
        // Clear MIE (bit 3), set MPIE (bit 7) to previous MIE, set MPP = 3
        self.mstatus = (self.mstatus & !(1 << 3) & !(1 << 7)) | (mie << 7) | 0x0000_1800;

        if is_irq {
            if let Some(vtf_addr) = bus.vtf_target(vector_slot) {
                self.vtf_dispatch_count += 1;
                self.pc = vtf_addr & !0x1;
                return true;
            }
        }

        let mode = self.mtvec & 0x3;
        let base = self.mtvec & !0x3;
        if mode == 0x3 {
            // QingKe V4F Mode-3 vector pointer table: mtvec[31:2] holds base of 32-bit pointers.
            let vec_addr = base.wrapping_add(vector_slot.wrapping_mul(4));
            match bus.read_u32(vec_addr) {
                Ok(target) => {
                    self.pc = target & !0x1;
                    true
                }
                Err(_) => {
                    self.pc = base;
                    false
                }
            }
        } else if mode == 0x1 && is_irq {
            self.pc = base.wrapping_add(vector_slot.wrapping_mul(4));
            true
        } else {
            self.pc = base;
            true
        }
    }

    pub fn trigger_trap<B: MemoryBus>(&mut self, bus: &mut B, cause: u32, tval: u32) -> StepOutcome {
        let fault_pc = self.pc;
        self.mtval = tval;
        self.trap_count += 1;
        // QingKe V4F Mode-3 places HardFault / EXC at slot #3, Breakpoint at #9, Ecall-M at #5.
        let slot = match cause {
            CAUSE_BREAKPOINT => 9,
            CAUSE_ECALL_M => 5,
            _ => 3,
        };
        let _ = self.dispatch_vector(bus, slot, false, cause);
        StepOutcome::TrapTaken {
            cause,
            pc: fault_pc,
            tval,
        }
    }

    pub fn step<B: MemoryBus>(&mut self, bus: &mut B) -> StepOutcome {
        // Check pending maskable interrupt before instruction fetch.
        // QingKe V4F silicon gates global IRQs on both MIE (bit 3) and MPIE (bit 7) via gintenr (0x800).
        if (self.mstatus & 0x88) == 0x88 {
            if let Some(irq) = bus.take_pending_irq() {
                self.waiting_for_irq = false;
                self.irq_count += 1;
                let _ = self.dispatch_vector(bus, irq, true, 0x8000_0000 | irq);
                return StepOutcome::IrqTaken(irq);
            }
        }

        if self.waiting_for_irq {
            return StepOutcome::WfiSleep;
        }

        if (self.pc & 0x1) != 0 {
            return self.trigger_trap(bus, CAUSE_MISALIGNED_FETCH, self.pc);
        }

        let lo = match bus.read_u16(self.pc) {
            Ok(v) => v,
            Err(e) => return StepOutcome::BusFault(e),
        };

        self.insn_count += 1;

        if (lo & 0x3) != 0x3 {
            return self.exec_rvc(bus, lo);
        }

        let hi = match bus.read_u16(self.pc.wrapping_add(2)) {
            Ok(v) => v,
            Err(e) => return StepOutcome::BusFault(e),
        };
        let insn = ((hi as u32) << 16) | (lo as u32);
        self.exec_rv32(bus, insn)
    }

    fn exec_rvc<B: MemoryBus>(&mut self, bus: &mut B, c: u16) -> StepOutcome {
        let next_pc = self.pc.wrapping_add(2);
        let q = c & 0x3;
        let funct3 = (c >> 13) & 0x7;

        match (q, funct3) {
            // Quadrant 00
            (0b00, 0b000) => {
                // C.ADDI4SPN (c == 0x0000 falls here -> illegal instruction!)
                let nzuimm = (((c >> 7) & 0x0F) << 6)
                    | (((c >> 11) & 0x03) << 4)
                    | (((c >> 5) & 0x01) << 3)
                    | (((c >> 6) & 0x01) << 2);
                if nzuimm == 0 {
                    return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                }
                let rd = 8 + ((c >> 2) & 0x7) as usize;
                self.set_x(rd, self.x[2].wrapping_add(nzuimm as u32));
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b00, 0b010) | (0b00, 0b011) => {
                // C.LW (010) / C.FLW (011, RV32FC)
                let uimm = (((c >> 5) & 0x1) << 6)
                    | (((c >> 10) & 0x7) << 3)
                    | (((c >> 6) & 0x1) << 2);
                let rs1 = 8 + ((c >> 7) & 0x7) as usize;
                let rd = 8 + ((c >> 2) & 0x7) as usize;
                let addr = self.x[rs1].wrapping_add(uimm as u32);
                match bus.read_u32(addr) {
                    Ok(v) => {
                        if funct3 == 0b011 {
                            self.f[rd] = v;
                        } else {
                            self.set_x(rd, v);
                        }
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_LOAD_ACCESS_FAULT, addr)
                    }
                }
            }
            (0b00, 0b110) | (0b00, 0b111) => {
                // C.SW (110) / C.FSW (111, RV32FC)
                let uimm = (((c >> 5) & 0x1) << 6)
                    | (((c >> 10) & 0x7) << 3)
                    | (((c >> 6) & 0x1) << 2);
                let rs1 = 8 + ((c >> 7) & 0x7) as usize;
                let rs2 = 8 + ((c >> 2) & 0x7) as usize;
                let addr = self.x[rs1].wrapping_add(uimm as u32);
                let val = if funct3 == 0b111 {
                    self.f[rs2]
                } else {
                    self.x[rs2]
                };
                match bus.write_u32(addr, val) {
                    Ok(()) => {
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_STORE_ACCESS_FAULT, addr)
                    }
                }
            }

            // Quadrant 01
            (0b01, 0b000) => {
                // C.NOP / C.ADDI
                let rd = ((c >> 7) & 0x1F) as usize;
                let imm = sext(((((c >> 12) & 1) << 5) | ((c >> 2) & 0x1F)) as u32, 6);
                self.set_x(rd, self.x[rd].wrapping_add(imm as u32));
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b01, 0b001) | (0b01, 0b101) => {
                // C.JAL (001, RV32) / C.J (101)
                let off = cj_offset(c);
                if funct3 == 0b001 {
                    self.set_x(1, next_pc);
                }
                self.pc = self.pc.wrapping_add(off as u32);
                StepOutcome::Ok
            }
            (0b01, 0b010) => {
                // C.LI
                let rd = ((c >> 7) & 0x1F) as usize;
                let imm = sext(((((c >> 12) & 1) << 5) | ((c >> 2) & 0x1F)) as u32, 6);
                self.set_x(rd, imm as u32);
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b01, 0b011) => {
                let rd = ((c >> 7) & 0x1F) as usize;
                if rd == 2 {
                    // C.ADDI16SP
                    let nzimm_raw = (((c >> 12) & 1) << 9)
                        | (((c >> 3) & 0x3) << 7)
                        | (((c >> 5) & 1) << 6)
                        | (((c >> 2) & 1) << 5)
                        | (((c >> 6) & 1) << 4);
                    if nzimm_raw == 0 {
                        return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                    }
                    let imm = sext(nzimm_raw as u32, 10);
                    self.set_x(2, self.x[2].wrapping_add(imm as u32));
                } else {
                    // C.LUI
                    let nzimm_raw = (((c >> 12) & 1) << 5) | ((c >> 2) & 0x1F);
                    if nzimm_raw == 0 {
                        return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                    }
                    let imm = (sext(nzimm_raw as u32, 6) as u32) << 12;
                    self.set_x(rd, imm);
                }
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b01, 0b100) => {
                let subop = (c >> 10) & 0x3;
                let rd = 8 + ((c >> 7) & 0x7) as usize;
                let shamt = ((((c >> 12) & 1) << 5) | ((c >> 2) & 0x1F)) as u32;
                match subop {
                    0b00 => {
                        if (shamt & 0x20) != 0 {
                            return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                        }
                        self.set_x(rd, self.x[rd] >> shamt);
                    }
                    0b01 => {
                        if (shamt & 0x20) != 0 {
                            return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                        }
                        self.set_x(rd, ((self.x[rd] as i32) >> shamt) as u32);
                    }
                    0b10 => {
                        let imm = sext(shamt, 6) as u32;
                        self.set_x(rd, self.x[rd] & imm);
                    }
                    0b11 => {
                        if ((c >> 12) & 1) != 0 {
                            return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                        }
                        let rs2 = 8 + ((c >> 2) & 0x7) as usize;
                        let funct2 = (c >> 5) & 0x3;
                        let a = self.x[rd];
                        let b = self.x[rs2];
                        let res = match funct2 {
                            0b00 => a.wrapping_sub(b),
                            0b01 => a ^ b,
                            0b10 => a | b,
                            _ => a & b,
                        };
                        self.set_x(rd, res);
                    }
                    _ => unreachable!(),
                }
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b01, 0b110) | (0b01, 0b111) => {
                // C.BEQZ (110) / C.BNEZ (111)
                let rs1 = 8 + ((c >> 7) & 0x7) as usize;
                let off_raw = (((c >> 12) & 1) << 8)
                    | (((c >> 5) & 0x3) << 6)
                    | (((c >> 2) & 1) << 5)
                    | (((c >> 10) & 0x3) << 3)
                    | (((c >> 3) & 0x3) << 1);
                let off = sext(off_raw as u32, 9);
                let take = if funct3 == 0b110 {
                    self.x[rs1] == 0
                } else {
                    self.x[rs1] != 0
                };
                self.pc = if take {
                    self.pc.wrapping_add(off as u32)
                } else {
                    next_pc
                };
                StepOutcome::Ok
            }

            // Quadrant 10
            (0b10, 0b000) => {
                // C.SLLI
                if ((c >> 12) & 1) != 0 {
                    return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                }
                let rd = ((c >> 7) & 0x1F) as usize;
                let shamt = ((c >> 2) & 0x1F) as u32;
                self.set_x(rd, self.x[rd] << shamt);
                self.pc = next_pc;
                StepOutcome::Ok
            }
            (0b10, 0b010) | (0b10, 0b011) => {
                // C.LWSP (010) / C.FLWSP (011, RV32FC)
                let rd = ((c >> 7) & 0x1F) as usize;
                if funct3 == 0b010 && rd == 0 {
                    return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32);
                }
                let uimm = (((c >> 2) & 0x3) << 6)
                    | (((c >> 12) & 1) << 5)
                    | (((c >> 4) & 0x7) << 2);
                let addr = self.x[2].wrapping_add(uimm as u32);
                match bus.read_u32(addr) {
                    Ok(v) => {
                        if funct3 == 0b011 {
                            self.f[rd] = v;
                        } else {
                            self.set_x(rd, v);
                        }
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_LOAD_ACCESS_FAULT, addr)
                    }
                }
            }
            (0b10, 0b100) => {
                let bit12 = (c >> 12) & 1;
                let rd = ((c >> 7) & 0x1F) as usize;
                let rs2 = ((c >> 2) & 0x1F) as usize;
                match (bit12, rd, rs2) {
                    (0, 0, 0) => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32),
                    (0, _, 0) => {
                        // C.JR
                        self.pc = self.x[rd] & !1;
                    }
                    (0, _, _) => {
                        // C.MV
                        self.set_x(rd, self.x[rs2]);
                        self.pc = next_pc;
                    }
                    (1, 0, 0) => {
                        // C.EBREAK
                        return self.trigger_trap(bus, CAUSE_BREAKPOINT, self.pc);
                    }
                    (1, _, 0) => {
                        // C.JALR
                        let target = self.x[rd] & !1;
                        self.set_x(1, next_pc);
                        self.pc = target;
                    }
                    (1, _, _) => {
                        // C.ADD
                        self.set_x(rd, self.x[rd].wrapping_add(self.x[rs2]));
                        self.pc = next_pc;
                    }
                    _ => unreachable!(),
                }
                StepOutcome::Ok
            }
            (0b10, 0b110) | (0b10, 0b111) => {
                // C.SWSP (110) / C.FSWSP (111, RV32FC)
                let rs2 = ((c >> 2) & 0x1F) as usize;
                let uimm = (((c >> 7) & 0x3) << 6) | (((c >> 9) & 0xF) << 2);
                let addr = self.x[2].wrapping_add(uimm as u32);
                let val = if funct3 == 0b111 {
                    self.f[rs2]
                } else {
                    self.x[rs2]
                };
                match bus.write_u32(addr, val) {
                    Ok(()) => {
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_STORE_ACCESS_FAULT, addr)
                    }
                }
            }
            _ => self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, c as u32),
        }
    }

    fn exec_rv32<B: MemoryBus>(&mut self, bus: &mut B, insn: u32) -> StepOutcome {
        let next_pc = self.pc.wrapping_add(4);
        let opcode = insn & 0x7F;
        let rd = ((insn >> 7) & 0x1F) as usize;
        let funct3 = (insn >> 12) & 0x7;
        let rs1 = ((insn >> 15) & 0x1F) as usize;
        let rs2 = ((insn >> 20) & 0x1F) as usize;
        let funct7 = (insn >> 25) & 0x7F;

        match opcode {
            // LUI
            0x37 => {
                self.set_x(rd, insn & 0xFFFF_F000);
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // AUIPC
            0x17 => {
                self.set_x(rd, self.pc.wrapping_add(insn & 0xFFFF_F000));
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // JAL
            0x6F => {
                let imm = (((insn >> 31) & 1) << 20)
                    | (((insn >> 12) & 0xFF) << 12)
                    | (((insn >> 20) & 1) << 11)
                    | (((insn >> 21) & 0x3FF) << 1);
                let off = sext(imm, 21) as u32;
                self.set_x(rd, next_pc);
                self.pc = self.pc.wrapping_add(off);
                StepOutcome::Ok
            }
            // JALR
            0x67 if funct3 == 0 => {
                let off = sext(insn >> 20, 12) as u32;
                let target = self.x[rs1].wrapping_add(off) & !1;
                self.set_x(rd, next_pc);
                self.pc = target;
                StepOutcome::Ok
            }
            // BRANCH
            0x63 => {
                let a = self.x[rs1];
                let b = self.x[rs2];
                let take = match funct3 {
                    0b000 => a == b,
                    0b001 => a != b,
                    0b100 => (a as i32) < (b as i32),
                    0b101 => (a as i32) >= (b as i32),
                    0b110 => a < b,
                    0b111 => a >= b,
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                if take {
                    let imm = (((insn >> 31) & 1) << 12)
                        | (((insn >> 7) & 1) << 11)
                        | (((insn >> 25) & 0x3F) << 5)
                        | (((insn >> 8) & 0xF) << 1);
                    let off = sext(imm, 13) as u32;
                    self.pc = self.pc.wrapping_add(off);
                } else {
                    self.pc = next_pc;
                }
                StepOutcome::Ok
            }
            // LOAD
            0x03 => {
                let off = sext(insn >> 20, 12) as u32;
                let addr = self.x[rs1].wrapping_add(off);
                let res = match funct3 {
                    0b000 => bus.read_u8(addr).map(|v| (v as i8 as i32) as u32),
                    0b001 => bus.read_u16(addr).map(|v| (v as i16 as i32) as u32),
                    0b010 => bus.read_u32(addr),
                    0b100 => bus.read_u8(addr).map(|v| v as u32),
                    0b101 => bus.read_u16(addr).map(|v| v as u32),
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                match res {
                    Ok(v) => {
                        self.set_x(rd, v);
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_LOAD_ACCESS_FAULT, addr)
                    }
                }
            }
            // STORE
            0x23 => {
                let imm = (((insn >> 25) & 0x7F) << 5) | ((insn >> 7) & 0x1F);
                let off = sext(imm, 12) as u32;
                let addr = self.x[rs1].wrapping_add(off);
                let val = self.x[rs2];
                let res = match funct3 {
                    0b000 => bus.write_u8(addr, val as u8),
                    0b001 => bus.write_u16(addr, val as u16),
                    0b010 => bus.write_u32(addr, val),
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                match res {
                    Ok(()) => {
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_STORE_ACCESS_FAULT, addr)
                    }
                }
            }
            // OP-IMM
            0x13 => {
                let a = self.x[rs1];
                let imm = sext(insn >> 20, 12);
                let shamt = (insn >> 20) & 0x1F;
                let res = match funct3 {
                    0b000 => a.wrapping_add(imm as u32),
                    0b010 => {
                        if (a as i32) < imm {
                            1
                        } else {
                            0
                        }
                    }
                    0b011 => {
                        if a < (imm as u32) {
                            1
                        } else {
                            0
                        }
                    }
                    0b100 => a ^ (imm as u32),
                    0b110 => a | (imm as u32),
                    0b111 => a & (imm as u32),
                    0b001 if funct7 == 0 => a << shamt,
                    0b101 if funct7 == 0 => a >> shamt,
                    0b101 if funct7 == 0x20 => ((a as i32) >> shamt) as u32,
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.set_x(rd, res);
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // OP (RV32I + RV32M)
            0x33 => {
                let a = self.x[rs1];
                let b = self.x[rs2];
                let res = match (funct7, funct3) {
                    (0x00, 0b000) => a.wrapping_add(b),
                    (0x20, 0b000) => a.wrapping_sub(b),
                    (0x00, 0b001) => a << (b & 0x1F),
                    (0x00, 0b010) => {
                        if (a as i32) < (b as i32) {
                            1
                        } else {
                            0
                        }
                    }
                    (0x00, 0b011) => {
                        if a < b {
                            1
                        } else {
                            0
                        }
                    }
                    (0x00, 0b100) => a ^ b,
                    (0x00, 0b101) => a >> (b & 0x1F),
                    (0x20, 0b101) => ((a as i32) >> (b & 0x1F)) as u32,
                    (0x00, 0b110) => a | b,
                    (0x00, 0b111) => a & b,
                    // RV32M
                    (0x01, 0b000) => a.wrapping_mul(b),
                    (0x01, 0b001) => (((a as i32 as i64).wrapping_mul(b as i32 as i64)) >> 32) as u32,
                    (0x01, 0b010) => (((a as i32 as i64).wrapping_mul(b as u64 as i64)) >> 32) as u32,
                    (0x01, 0b011) => (((a as u64).wrapping_mul(b as u64)) >> 32) as u32,
                    (0x01, 0b100) => {
                        let sa = a as i32;
                        let sb = b as i32;
                        if sb == 0 {
                            u32::MAX
                        } else if sa == i32::MIN && sb == -1 {
                            sa as u32
                        } else {
                            sa.wrapping_div(sb) as u32
                        }
                    }
                    (0x01, 0b101) => {
                        if b == 0 {
                            u32::MAX
                        } else {
                            a / b
                        }
                    }
                    (0x01, 0b110) => {
                        let sa = a as i32;
                        let sb = b as i32;
                        if sb == 0 {
                            a
                        } else if sa == i32::MIN && sb == -1 {
                            0
                        } else {
                            sa.wrapping_rem(sb) as u32
                        }
                    }
                    (0x01, 0b111) => {
                        if b == 0 {
                            a
                        } else {
                            a % b
                        }
                    }
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.set_x(rd, res);
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // MISC-MEM (FENCE)
            0x0F => {
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // LOAD-FP (FLW)
            0x07 if funct3 == 0b010 => {
                let off = sext(insn >> 20, 12) as u32;
                let addr = self.x[rs1].wrapping_add(off);
                match bus.read_u32(addr) {
                    Ok(v) => {
                        self.f[rd] = v;
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_LOAD_ACCESS_FAULT, addr)
                    }
                }
            }
            // STORE-FP (FSW)
            0x27 if funct3 == 0b010 => {
                let imm = (((insn >> 25) & 0x7F) << 5) | ((insn >> 7) & 0x1F);
                let off = sext(imm, 12) as u32;
                let addr = self.x[rs1].wrapping_add(off);
                let val = self.f[rs2];
                match bus.write_u32(addr, val) {
                    Ok(()) => {
                        self.pc = next_pc;
                        StepOutcome::Ok
                    }
                    Err(e) => {
                        if matches!(e, BusFault::FlashCtrlWriteViolation(_)) {
                            return StepOutcome::BusFault(e);
                        }
                        self.trigger_trap(bus, CAUSE_STORE_ACCESS_FAULT, addr)
                    }
                }
            }
            // FMADD.S / FMSUB.S / FNMSUB.S / FNMADD.S
            0x43 | 0x47 | 0x4B | 0x4F if ((insn >> 25) & 0x3) == 0 => {
                let rs3 = ((insn >> 27) & 0x1F) as usize;
                let a = self.f32(rs1) as f64;
                let b = self.f32(rs2) as f64;
                let c = self.f32(rs3) as f64;
                let r = match opcode {
                    0x43 => (a * b + c) as f32,
                    0x47 => (a * b - c) as f32,
                    0x4B => (-(a * b) + c) as f32,
                    _ => (-(a * b) - c) as f32,
                };
                self.set_f32(rd, canonicalize_f32(r));
                self.pc = next_pc;
                StepOutcome::Ok
            }
            // OP-FP (single-precision RV32F)
            0x53 => self.exec_op_fp(bus, insn, next_pc),
            // SYSTEM
            0x73 => self.exec_system(bus, insn, next_pc),
            _ => self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
        }
    }

    fn exec_op_fp<B: MemoryBus>(&mut self, bus: &mut B, insn: u32, next_pc: u32) -> StepOutcome {
        let rd = ((insn >> 7) & 0x1F) as usize;
        let funct3 = (insn >> 12) & 0x7;
        let rs1 = ((insn >> 15) & 0x1F) as usize;
        let rs2 = ((insn >> 20) & 0x1F) as usize;
        let funct7 = (insn >> 25) & 0x7F;

        match funct7 {
            0x00 => self.set_f32(rd, canonicalize_f32(self.f32(rs1) + self.f32(rs2))),
            0x04 => self.set_f32(rd, canonicalize_f32(self.f32(rs1) - self.f32(rs2))),
            0x08 => self.set_f32(rd, canonicalize_f32(self.f32(rs1) * self.f32(rs2))),
            0x0C => self.set_f32(rd, canonicalize_f32(self.f32(rs1) / self.f32(rs2))),
            0x2C if rs2 == 0 => self.set_f32(rd, canonicalize_f32(self.f32(rs1).sqrt())),
            0x10 => {
                let b1 = self.f[rs1];
                let b2 = self.f[rs2];
                let res = match funct3 {
                    0b000 => (b1 & 0x7FFF_FFFF) | (b2 & 0x8000_0000),
                    0b001 => (b1 & 0x7FFF_FFFF) | ((b2 ^ 0x8000_0000) & 0x8000_0000),
                    0b010 => b1 ^ (b2 & 0x8000_0000),
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.f[rd] = res;
            }
            0x14 => {
                let a = self.f32(rs1);
                let b = self.f32(rs2);
                let out = match funct3 {
                    0b000 => {
                        if a.is_nan() && b.is_nan() {
                            f32::from_bits(0x7FC0_0000)
                        } else if a.is_nan() {
                            b
                        } else if b.is_nan() {
                            a
                        } else if a == 0.0 && b == 0.0 {
                            if a.to_bits() == 0x8000_0000 || b.to_bits() == 0x8000_0000 {
                                -0.0
                            } else {
                                0.0
                            }
                        } else {
                            a.min(b)
                        }
                    }
                    0b001 => {
                        if a.is_nan() && b.is_nan() {
                            f32::from_bits(0x7FC0_0000)
                        } else if a.is_nan() {
                            b
                        } else if b.is_nan() {
                            a
                        } else if a == 0.0 && b == 0.0 {
                            if a.to_bits() == 0 || b.to_bits() == 0 {
                                0.0
                            } else {
                                -0.0
                            }
                        } else {
                            a.max(b)
                        }
                    }
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.set_f32(rd, canonicalize_f32(out));
            }
            0x60 => {
                // FCVT.W.S / FCVT.WU.S (RISC-V saturating float-to-int with rounding mode)
                let val = self.f32(rs1);
                let rm = if funct3 == 0b111 {
                    (self.fcsr >> 5) & 0x7
                } else {
                    funct3
                };
                let rounded = round_f32_rm(val, rm);
                let out = if rs2 == 0 {
                    // FCVT.W.S
                    if val.is_nan() {
                        i32::MAX as u32
                    } else if rounded >= (i32::MAX as f32) {
                        i32::MAX as u32
                    } else if rounded <= (i32::MIN as f32) {
                        i32::MIN as u32
                    } else {
                        (rounded as i32) as u32
                    }
                } else if rs2 == 1 {
                    // FCVT.WU.S
                    if val.is_nan() {
                        u32::MAX
                    } else if rounded < 0.0 {
                        0
                    } else if rounded >= 4_294_967_296.0 {
                        u32::MAX
                    } else {
                        rounded as u32
                    }
                } else {
                    return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn);
                };
                self.set_x(rd, out);
            }
            0x68 => {
                // FCVT.S.W / FCVT.S.WU
                let f = match rs2 {
                    0 => (self.x[rs1] as i32) as f32,
                    1 => self.x[rs1] as f32,
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.set_f32(rd, f);
            }
            0x70 if rs2 == 0 => {
                match funct3 {
                    0b000 => self.set_x(rd, self.f[rs1]), // FMV.X.W
                    0b001 => self.set_x(rd, fclass_f32(self.f[rs1])), // FCLASS.S
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                }
            }
            0x78 if rs2 == 0 && funct3 == 0 => {
                // FMV.W.X
                self.f[rd] = self.x[rs1];
            }
            0x50 => {
                let a = self.f32(rs1);
                let b = self.f32(rs2);
                let res = match funct3 {
                    0b010 => u32::from(a == b),
                    0b001 => u32::from(a < b),
                    0b000 => u32::from(a <= b),
                    _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
                };
                self.set_x(rd, res);
            }
            _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
        }
        self.pc = next_pc;
        StepOutcome::Ok
    }

    fn exec_system<B: MemoryBus>(&mut self, bus: &mut B, insn: u32, next_pc: u32) -> StepOutcome {
        let rd = ((insn >> 7) & 0x1F) as usize;
        let funct3 = (insn >> 12) & 0x7;
        let rs1 = ((insn >> 15) & 0x1F) as usize;
        let csr = (insn >> 20) & 0xFFF;

        if funct3 == 0 {
            return match insn {
                0x0000_0073 => self.trigger_trap(bus, CAUSE_ECALL_M, 0),
                0x0010_0073 => self.trigger_trap(bus, CAUSE_BREAKPOINT, self.pc),
                0x3020_0073 => {
                    // MRET: restore MIE from MPIE (bit 7 -> bit 3), set MPIE = 1
                    let mpie = (self.mstatus >> 7) & 1;
                    self.mstatus = (self.mstatus & !(1 << 3)) | (mpie << 3) | (1 << 7);
                    self.pc = self.mepc & !1;
                    StepOutcome::Ok
                }
                0x1050_0073 => {
                    // WFI: halt instruction fetch until next enabled interrupt wakes the core
                    self.wfi_count += 1;
                    self.waiting_for_irq = true;
                    self.pc = next_pc;
                    StepOutcome::WfiSleep
                }
                _ => self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
            };
        }

        let old = match self.read_csr(csr) {
            Some(v) => v,
            None => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
        };
        let zimm = rs1 as u32;
        let write_val = match funct3 {
            0b001 => Some(self.x[rs1]),                         // CSRRW
            0b010 => (rs1 != 0).then(|| old | self.x[rs1]),     // CSRRS
            0b011 => (rs1 != 0).then(|| old & !self.x[rs1]),    // CSRRC
            0b101 => Some(zimm),                                // CSRRWI
            0b110 => (zimm != 0).then(|| old | zimm),           // CSRRSI
            0b111 => (zimm != 0).then(|| old & !zimm),          // CSRRCI
            _ => return self.trigger_trap(bus, CAUSE_ILLEGAL_INSN, insn),
        };
        if let Some(new_val) = write_val {
            self.write_csr(csr, new_val);
        }
        self.set_x(rd, old);
        self.pc = next_pc;
        StepOutcome::Ok
    }

    fn read_csr(&self, csr: u32) -> Option<u32> {
        match csr {
            0x001 => Some(self.fcsr & 0x1F),
            0x002 => Some((self.fcsr >> 5) & 0x7),
            0x003 => Some(self.fcsr & 0xFF),
            0x300 => Some(self.mstatus),
            0x305 => Some(self.mtvec),
            0x341 => Some(self.mepc),
            0x342 => Some(self.mcause),
            0x343 => Some(self.mtval),
            0x800 => Some(self.mstatus & 0x6088),
            0x804 => Some(self.csr_intsyscr),
            0xBC0 => Some(self.csr_corecfgr),
            _ => None,
        }
    }

    fn write_csr(&mut self, csr: u32, val: u32) {
        match csr {
            0x001 => self.fcsr = (self.fcsr & !0x1F) | (val & 0x1F),
            0x002 => self.fcsr = (self.fcsr & !(0x7 << 5)) | ((val & 0x7) << 5),
            0x003 => self.fcsr = val & 0xFF,
            0x300 => self.mstatus = val & 0x0000_7FFF,
            0x305 => self.mtvec = val,
            0x341 => self.mepc = val & !1,
            0x342 => self.mcause = val,
            0x343 => self.mtval = val,
            0x800 => {
                self.mstatus = (self.mstatus & !0x6088) | (val & 0x6088);
                self.csr_gintenr_writes += 1;
            }
            0x804 => self.csr_intsyscr = val,
            0xBC0 => self.csr_corecfgr = val,
            _ => {}
        }
    }
}

#[inline]
fn sext(v: u32, bits: u32) -> i32 {
    let shift = 32 - bits;
    ((v << shift) as i32) >> shift
}

#[inline]
fn cj_offset(c: u16) -> i32 {
    let raw = (((c >> 12) & 1) << 11)
        | (((c >> 8) & 1) << 10)
        | (((c >> 9) & 0x3) << 8)
        | (((c >> 6) & 1) << 7)
        | (((c >> 7) & 1) << 6)
        | (((c >> 2) & 1) << 5)
        | (((c >> 11) & 1) << 4)
        | (((c >> 3) & 0x7) << 1);
    sext(raw as u32, 12)
}

#[inline]
fn canonicalize_f32(v: f32) -> f32 {
    if v.is_nan() {
        f32::from_bits(0x7FC0_0000)
    } else {
        v
    }
}

fn round_f32_rm(val: f32, rm: u32) -> f32 {
    match rm {
        0b000 => val.round_ties_even(),
        0b001 => val.trunc(),
        0b010 => val.floor(),
        0b011 => val.ceil(),
        0b100 => {
            if val >= 0.0 {
                (val + 0.5).floor()
            } else {
                (val - 0.5).ceil()
            }
        }
        _ => val.round_ties_even(),
    }
}

fn fclass_f32(bits: u32) -> u32 {
    let sign = (bits >> 31) & 1;
    let exp = (bits >> 23) & 0xFF;
    let frac = bits & 0x7F_FFFF;
    if exp == 0xFF {
        if frac == 0 {
            if sign == 1 {
                1 << 0 // -inf
            } else {
                1 << 7 // +inf
            }
        } else if (frac & 0x40_0000) == 0 {
            1 << 8 // signaling NaN
        } else {
            1 << 9 // quiet NaN
        }
    } else if exp == 0 {
        if frac == 0 {
            if sign == 1 {
                1 << 3 // -0
            } else {
                1 << 4 // +0
            }
        } else if sign == 1 {
            1 << 2 // -subnormal
        } else {
            1 << 5 // +subnormal
        }
    } else if sign == 1 {
        1 << 1 // -normal
    } else {
        1 << 6 // +normal
    }
}

#[allow(dead_code)]
fn _cmp_unused(a: Ordering) -> bool {
    matches!(a, Ordering::Equal)
}
