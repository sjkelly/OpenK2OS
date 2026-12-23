//! Freestanding `WCH CH32V003` (`QingKe V2A`, `RV32EC`) startup, Mode-3 `mtvec` vector table,
//! strictly 16-register `RV32E` ISR trampolines (`ra, t0..t2, a0..a5` — zero `x16..x31`!),
//! `+0x200` Creality bootloader header, and fail-safe `PD4 = HIGH` (`~ENABLE` off) fault trap.

use core::arch::global_asm;
use core::panic::PanicInfo;

use crate::pac::{wr32, GPIOD_BASE, GPIO_BSHR_OFF, PFIC_CFGR, PFIC_CFGR_SYSRESET};

/// Exact Creality `#pragma pack(1)` `+0x200` (`0x0000_2200`) bootloader image header (`32 B`).
#[repr(C, packed)]
pub struct PackedBootImageHeader {
    pub version_tag: [u8; 12],
    pub app_crc16: u16,
    pub app_len: u32,
    pub reserved: [u8; 14],
}

impl PackedBootImageHeader {
    pub const fn new(version_tag: [u8; 12]) -> Self {
        Self {
            version_tag,
            app_crc16: 0,
            app_len: 0,
            reserved: [0u8; 14],
        }
    }
}

global_asm!(
    r#"
    .option arch, +zicsr

    /* +0x000: Entry jump (matches stock bet0_023_C03 bootloader vector-table base) */
    .section .init.entry, "ax", @progbits
    .option push
    .option norvc
    .global _k2belt_entry
_k2belt_entry:
    j _k2belt_reset
    .option pop

    /* +0x004..+0x09F: QingKe V2A Mode-3 absolute 32-bit vector table (entries 1..38) */
    .section .init.vectors, "a", @progbits
    .p2align 2
    .global _k2belt_vectors
_k2belt_vectors:
    .word 0                            /*  1: Reserved */
    .word _k2belt_fault_trap           /*  2: NMI */
    .word _k2belt_fault_trap           /*  3: HardFault / EXC */
    .word 0                            /*  4 */
    .word 0                            /*  5 */
    .word 0                            /*  6 */
    .word 0                            /*  7 */
    .word 0                            /*  8 */
    .word 0                            /*  9 */
    .word 0                            /* 10 */
    .word 0                            /* 11 */
    .word _k2belt_fault_trap           /* 12: SysTick */
    .word 0                            /* 13 */
    .word _k2belt_fault_trap           /* 14: SW_Handler */
    .word 0                            /* 15 */
    /* External IRQs 16..31 */
    .rept 16
    .word _k2belt_fault_trap
    .endr
    .word _k2belt_usart1_trampoline    /* 32 (+0x080): USART1_IRQn */
    .word _k2belt_fault_trap           /* 33 */
    .word _k2belt_fault_trap           /* 34 */
    .word _k2belt_fault_trap           /* 35 */
    .word _k2belt_fault_trap           /* 36 */
    .word _k2belt_fault_trap           /* 37 */
    .word _k2belt_tim2_trampoline      /* 38 (+0x098): TIM2_IRQn (50 us stepper + RX idle) */

    .section .text._k2belt_rt, "ax", @progbits
    .p2align 2
    .global _k2belt_reset
_k2belt_reset:
    /* 1. Mask machine interrupts immediately and force PD4 HIGH (~ENABLE deasserted) */
    csrci mstatus, 0x8
    lui t0, 0x40011
    addi t0, t0, 0x400                 /* 0x4001_1400 = GPIOD_BASE */
    li t1, (1 << 4)
    sw t1, 0x10(t0)                    /* GPIOD->BSHR = PD4 HIGH */

    /* 2. Canonicalize PC to zero-wait 0x0000_2xxx I-Code space BEFORE any auipc/la */
    .option push
    .option norelax
    lui t0, %hi(_k2belt_reset_icode)
    addi t0, t0, %lo(_k2belt_reset_icode)
    jr t0
    .option pop
_k2belt_reset_icode:

    /* 3. Initialize SP at 2 KiB SRAM top (0x2000_0800) */
    la sp, _stack_top

    /* 4. Copy .data from FLASH (_sidata) to SRAM (_sdata.._edata) */
    la a0, _sidata
    la a1, _sdata
    la a2, _edata
1:
    bgeu a1, a2, 2f
    lw t0, 0(a0)
    sw t0, 0(a1)
    addi a0, a0, 4
    addi a1, a1, 4
    j 1b
2:
    /* 5. Zero .bss (_sbss.._ebss) */
    la a0, _sbss
    la a1, _ebss
3:
    bgeu a0, a1, 4f
    sw zero, 0(a0)
    addi a0, a0, 4
    j 3b
4:
    /* 6. QingKe V2A CSR setup:
     *    - INTSYSCR (0x804) = 0 (strictly software-saved, non-nested interrupts)
     *    - mstatus = 0x1800 (MPP=Machine, MPIE=0, MIE=0 until boot_init completes)
     *    - mtvec = _svectors | 3 (Mode-3 absolute vector table at 0x0000_2000) */
    csrw 0x804, zero
    li t0, 0x1800
    csrw mstatus, t0
    la t0, _svectors
    ori t0, t0, 0x3
    csrw mtvec, t0

    /* 7. Enter Rust main cleanly via mret (pops any residual bootloader PFIC state) */
    la t0, _k2belt_rust_main
    csrw mepc, t0
    mret
5:
    j 5b

    /* Fail-safe fault trap: mask IRQs, force PD4 HIGH (~ENABLE off), trigger PFIC SYSRESET */
    .p2align 2
    .global _k2belt_fault_trap
_k2belt_fault_trap:
    csrci mstatus, 0x8
    lui t0, 0x40011
    addi t0, t0, 0x400                 /* GPIOD_BASE */
    li t1, (1 << 4)
    sw t1, 0x10(t0)                    /* GPIOD->BSHR = PD4 HIGH */
    lui t0, 0xE000E                    /* PFIC_BASE */
    lui t1, 0xBEEF0
    addi t1, t1, 0x080                 /* 0xBEEF_0080 = PFIC->CFGR SYSRESET */
    sw t1, 0x048(t0)
6:
    j 6b

    /* Strictly 16-register RV32E caller-saved ISR trampolines (ra, t0..t2, a0..a5 = 10 regs = 48 B aligned) */
    .p2align 2
    .global _k2belt_usart1_trampoline
_k2belt_usart1_trampoline:
    addi sp, sp, -48
    sw ra, 44(sp)
    sw t0, 40(sp)
    sw t1, 36(sp)
    sw t2, 32(sp)
    sw a0, 28(sp)
    sw a1, 24(sp)
    sw a2, 20(sp)
    sw a3, 16(sp)
    sw a4, 12(sp)
    sw a5,  8(sp)
    call _k2belt_rust_usart1_isr
    lw a5,  8(sp)
    lw a4, 12(sp)
    lw a3, 16(sp)
    lw a2, 20(sp)
    lw a1, 24(sp)
    lw a0, 28(sp)
    lw t2, 32(sp)
    lw t1, 36(sp)
    lw t0, 40(sp)
    lw ra, 44(sp)
    addi sp, sp, 48
    mret

    .p2align 2
    .global _k2belt_tim2_trampoline
_k2belt_tim2_trampoline:
    addi sp, sp, -48
    sw ra, 44(sp)
    sw t0, 40(sp)
    sw t1, 36(sp)
    sw t2, 32(sp)
    sw a0, 28(sp)
    sw a1, 24(sp)
    sw a2, 20(sp)
    sw a3, 16(sp)
    sw a4, 12(sp)
    sw a5,  8(sp)
    call _k2belt_rust_tim2_isr
    lw a5,  8(sp)
    lw a4, 12(sp)
    lw a3, 16(sp)
    lw a2, 20(sp)
    lw a1, 24(sp)
    lw a0, 28(sp)
    lw t2, 32(sp)
    lw t1, 36(sp)
    lw t0, 40(sp)
    lw ra, 44(sp)
    addi sp, sp, 48
    mret
"#
);

#[inline(always)]
pub unsafe fn enable_global_irqs() {
    // QingKe V2A (`CH32V003`) requires both MIE (bit 3) and MPIE (bit 7) set in `mstatus`
    // (matching WCH `core_riscv.h` / stock `bet0` `mstatus = 0x80 -> mret -> 0x88`).
    let val: usize = 0x1888;
    core::arch::asm!(
        ".option push",
        ".option arch, +zicsr",
        "csrw mstatus, {0}",
        ".option pop",
        in(reg) val,
        options(nomem, nostack)
    );
}

#[inline(always)]
pub unsafe fn disable_global_irqs() {
    let val: usize = 0x1800;
    core::arch::asm!(
        ".option push",
        ".option arch, +zicsr",
        "csrw mstatus, {0}",
        ".option pop",
        in(reg) val,
        options(nomem, nostack)
    );
}

#[inline(always)]
pub unsafe fn wait_for_interrupt() {
    core::arch::asm!("wfi", options(nomem, nostack));
}

#[no_mangle]
pub unsafe extern "C" fn memset(
    dst: *mut core::ffi::c_void,
    val: core::ffi::c_int,
    n: usize,
) -> *mut core::ffi::c_void {
    let p = dst as *mut u8;
    let mut i = 0;
    while i < n {
        core::ptr::write_volatile(p.add(i), val as u8);
        i += 1;
    }
    dst
}

#[no_mangle]
pub unsafe extern "C" fn memcpy(
    dst: *mut core::ffi::c_void,
    src: *const core::ffi::c_void,
    n: usize,
) -> *mut core::ffi::c_void {
    let d = dst as *mut u8;
    let s = src as *const u8;
    let mut i = 0;
    while i < n {
        core::ptr::write_volatile(d.add(i), core::ptr::read_volatile(s.add(i)));
        i += 1;
    }
    dst
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    unsafe {
        disable_global_irqs();
        wr32(GPIOD_BASE + GPIO_BSHR_OFF, 1 << 4); // PD4 HIGH (~ENABLE off)
        wr32(PFIC_CFGR, PFIC_CFGR_SYSRESET);
    }
    loop {
        core::hint::spin_loop();
    }
}
