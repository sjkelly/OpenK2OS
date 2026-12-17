//! Freestanding `WCH CH32V303CBT6` (`QingKe V4F` `RV32IMAFC` `ilp32f`) startup, Mode-3
//! `mtvec` vector table (`0x0000_3038`), full integer + `float32` FPU ISR save/restore
//! trampolines (`EXTI9_5` & `TIM1_UP`), and fail-safe `PB9 = LOW` `#[panic_handler]`.

use core::arch::global_asm;
use core::panic::PanicInfo;

use crate::pac::{
    BOOTLOADER_MAGIC_ENTER_DFU, BOOTLOADER_MAGIC_SRAM_ADDR, GPIOB_BASE, GPIO_BCR_OFF, IWDG_BASE,
    IWDG_CTLR_OFF, IWDG_KEY_ENABLE, IWDG_KEY_RELOAD, IWDG_KEY_UNLOCK, IWDG_PSCR_OFF, IWDG_RLDR_OFF,
    TIM1_BASE, TIM_CH1CVR_OFF, TIM_CH2CVR_OFF, TIM_CH3CVR_OFF, TIM_CH4CVR_OFF,
};

global_asm!(
    r#"
    .option arch, +zicsr
    /* +0x000..+0x038: Exact 56-byte factory RS485 bootloader entry block */
    .section .init.entry, "ax", @progbits
    .option push
    .option norvc
    .global _k2foc_entry
_k2foc_entry:
    j _k2foc_reset
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    nop
    ebreak
    .option pop

    /* +0x038..+0x200: QingKe V4 Mode-3 absolute 32-bit vector pointer table (114 entries = 456 B) */
    .section .init.vectors, "a", @progbits
    .p2align 2
    .global _k2foc_vectors
_k2foc_vectors:
    .word _k2foc_entry                 /*  0: Reset */
    .word 0                            /*  1: Reserved */
    .word _k2foc_default_irq           /*  2: NMI */
    .word _k2foc_fault_trap            /*  3: HardFault / EXC (immediately cuts PB9!) */
    .word 0                            /*  4 */
    .word _k2foc_default_irq           /*  5: Ecall-M */
    .word 0                            /*  6 */
    .word 0                            /*  7 */
    .word _k2foc_default_irq           /*  8: Ecall-U */
    .word _k2foc_default_irq           /*  9: Breakpoint */
    .word 0                            /* 10 */
    .word 0                            /* 11 */
    .word _k2foc_default_irq           /* 12: SysTick */
    .word 0                            /* 13 */
    .word _k2foc_sw_bootloader_jump    /* 14 (+0x070): SW_Handler (jr zero) */
    .word 0                            /* 15 */
    /* External IRQs 16..38 */
    .rept 23
    .word _k2foc_default_irq
    .endr
    .word _k2foc_exti9_5_trampoline    /* 39 (+0x0D4): EXTI9_5_IRQn (PB8 DIR) */
    .word _k2foc_default_irq           /* 40: TIM1_BRK */
    .word _k2foc_tim1_up_trampoline    /* 41 (+0x0DC): TIM1_UP_IRQn (28.571 kHz FOC ISR) */
    /* Remaining External IRQs 42..113 (72 slots -> ends cleanly at +0x200 .k2foc_hdr) */
    .rept 72
    .word _k2foc_default_irq
    .endr

    .section .text._k2foc_rt, "ax", @progbits
    .p2align 2
    .global _k2foc_reset
_k2foc_reset:
    /* 1. Mask interrupts and immediately force PB9 (H-bridge gate enable) LOW before RAM init */
    csrci mstatus, 0x8
    lui t0, 0x40011
    addi t0, t0, -0x400                /* 0x40010C00 = GPIOB_BASE */
    li t1, (1 << 9)
    sw t1, 0x14(t0)                    /* GPIOB->BCR = PB9 LOW */

    /* 2. Initialize stack pointer at top of 32 KiB SRAM (0x20008000) */
    la sp, _stack_top

    /* 3. Copy .data from FLASH (_sidata) to SRAM (_sdata.._edata) */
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
    /* 4. Zero .bss (_sbss.._ebss; note 0x2000_1EC0 bootloader magic sits below 0x2000_2000) */
    la a0, _sbss
    la a1, _ebss
3:
    bgeu a0, a1, 4f
    sw zero, 0(a0)
    addi a0, a0, 4
    j 3b
4:
    /* 5. Configure QingKe V4F pipeline, software-stacked nested IRQs, RV32F FPU, and Mode-3 mtvec */
    li t0, 0x1f
    csrw 0xbc0, t0
    li t0, 0x02
    csrw 0x804, t0
    li t0, 0x6000
    csrs mstatus, t0
    fscsr zero
    la t0, _svectors
    ori t0, t0, 0x3
    csrw mtvec, t0

    /* 6. Enter variant Rust main (enables mstatus.MIE after peripheral bring-up completes) */
    call _k2foc_rust_main
5:
    j 5b

    .p2align 2
_k2foc_default_irq:
    mret

    .p2align 2
_k2foc_sw_bootloader_jump:
    jr zero

    .p2align 2
_k2foc_fault_trap:
    csrci mstatus, 0x8
    lui t0, 0x40011
    addi t0, t0, -0x400                /* GPIOB_BASE */
    li t1, (1 << 9)
    sw t1, 0x14(t0)                    /* GPIOB->BCR = PB9 LOW */
    /* Brick-proof auto-DFU fallback: stamp 0x8567 at 0x20001EC0 and trigger immediate IWDG reset */
    lui t0, 0x20002
    li t1, 0x8567
    sh t1, -0x140(t0)                  /* *(u16*)0x20001EC0 = 0x8567 (ENTER_DFU) */
    lui t0, 0x40003                    /* 0x40003000 = IWDG_BASE */
    li t1, 0x5555
    sw t1, 0x00(t0)
    sw zero, 0x04(t0)
    li t1, 2
    sw t1, 0x08(t0)
    li t1, 0xaaaa
    sw t1, 0x00(t0)
    li t1, 0xcccc
    sw t1, 0x00(t0)
6:
    j 6b

    /* Fast integer-only ISR trampoline for EXTI9_5 (PB8 DIR toggles TIM3->CTLR1.DIR) */
    .p2align 2
    .global _k2foc_exti9_5_trampoline
_k2foc_exti9_5_trampoline:
    addi sp, sp, -64
    sw ra,  60(sp)
    sw t0,  56(sp)
    sw t1,  52(sp)
    sw t2,  48(sp)
    sw a0,  44(sp)
    sw a1,  40(sp)
    sw a2,  36(sp)
    sw a3,  32(sp)
    sw a4,  28(sp)
    sw a5,  24(sp)
    sw a6,  20(sp)
    sw a7,  16(sp)
    sw t3,  12(sp)
    sw t4,   8(sp)
    sw t5,   4(sp)
    sw t6,   0(sp)

    call _k2foc_rust_exti9_5_isr

    lw t6,   0(sp)
    lw t5,   4(sp)
    lw t4,   8(sp)
    lw t3,  12(sp)
    lw a7,  16(sp)
    lw a6,  20(sp)
    lw a5,  24(sp)
    lw a4,  28(sp)
    lw a3,  32(sp)
    lw a2,  36(sp)
    lw a1,  40(sp)
    lw a0,  44(sp)
    lw t2,  48(sp)
    lw t1,  52(sp)
    lw t0,  56(sp)
    lw ra,  60(sp)
    addi sp, sp, 64
    mret

    /* Full integer + RV32F float32 caller-saved ISR trampoline for 28.571 kHz TIM1_UP FOC ISR */
    .p2align 2
    .global _k2foc_tim1_up_trampoline
_k2foc_tim1_up_trampoline:
    addi sp, sp, -160
    sw ra, 156(sp)
    sw t0, 152(sp)
    sw t1, 148(sp)
    sw t2, 144(sp)
    sw a0, 140(sp)
    sw a1, 136(sp)
    sw a2, 132(sp)
    sw a3, 128(sp)
    sw a4, 124(sp)
    sw a5, 120(sp)
    sw a6, 116(sp)
    sw a7, 112(sp)
    sw t3, 108(sp)
    sw t4, 104(sp)
    sw t5, 100(sp)
    sw t6,  96(sp)
    frcsr t0
    sw t0,  92(sp)
    fsw ft0,  88(sp)
    fsw ft1,  84(sp)
    fsw ft2,  80(sp)
    fsw ft3,  76(sp)
    fsw ft4,  72(sp)
    fsw ft5,  68(sp)
    fsw ft6,  64(sp)
    fsw ft7,  60(sp)
    fsw fa0,  56(sp)
    fsw fa1,  52(sp)
    fsw fa2,  48(sp)
    fsw fa3,  44(sp)
    fsw fa4,  40(sp)
    fsw fa5,  36(sp)
    fsw fa6,  32(sp)
    fsw fa7,  28(sp)
    fsw ft8,  24(sp)
    fsw ft9,  20(sp)
    fsw ft10, 16(sp)
    fsw ft11, 12(sp)

    call _k2foc_rust_tim1_up_isr

    flw ft11, 12(sp)
    flw ft10, 16(sp)
    flw ft9,  20(sp)
    flw ft8,  24(sp)
    flw fa7,  28(sp)
    flw fa6,  32(sp)
    flw fa5,  36(sp)
    flw fa4,  40(sp)
    flw fa3,  44(sp)
    flw fa2,  48(sp)
    flw fa1,  52(sp)
    flw fa0,  56(sp)
    flw ft7,  60(sp)
    flw ft6,  64(sp)
    flw ft5,  68(sp)
    flw ft4,  72(sp)
    flw ft3,  76(sp)
    flw ft2,  80(sp)
    flw ft1,  84(sp)
    flw ft0,  88(sp)
    lw t0,  92(sp)
    fscsr t0
    lw t6,  96(sp)
    lw t5, 100(sp)
    lw t4, 104(sp)
    lw t3, 108(sp)
    lw a7, 112(sp)
    lw a6, 116(sp)
    lw a5, 120(sp)
    lw a4, 124(sp)
    lw a3, 128(sp)
    lw a2, 132(sp)
    lw a1, 136(sp)
    lw a0, 140(sp)
    lw t2, 144(sp)
    lw t1, 148(sp)
    lw t0, 152(sp)
    lw ra, 156(sp)
    addi sp, sp, 160
    mret
"#
);

/// Enable global machine-mode interrupts (`mstatus.MIE = 1`) once peripheral init completes.
#[inline(always)]
pub unsafe fn enable_global_irqs() {
    core::arch::asm!(
        ".option push",
        ".option arch, +zicsr",
        "csrsi mstatus, 0x8",
        ".option pop",
        options(nomem, nostack)
    );
}

/// Fail-safe panic handler: immediately masks interrupts, drives `PB9 = LOW` (disabling H-bridge
/// gate drivers), sets neutral `50%` PWM duties on `TIM1_CH1..4`, stamps `0x8567` at `0x2000_1EC0`,
/// and triggers an immediate `IWDG` reset back into the `12 KiB` factory bootloader.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    unsafe {
        core::arch::asm!(
            ".option push",
            ".option arch, +zicsr",
            "csrci mstatus, 0x8",
            ".option pop",
            options(nomem, nostack)
        );
        core::ptr::write_volatile((GPIOB_BASE + GPIO_BCR_OFF) as usize as *mut u32, 1 << 9);
        let mid = (k2foc_core::TIM1_PWM_ARR / 2) as u32;
        core::ptr::write_volatile((TIM1_BASE + TIM_CH1CVR_OFF) as usize as *mut u32, mid);
        core::ptr::write_volatile((TIM1_BASE + TIM_CH2CVR_OFF) as usize as *mut u32, mid);
        core::ptr::write_volatile((TIM1_BASE + TIM_CH3CVR_OFF) as usize as *mut u32, mid);
        core::ptr::write_volatile((TIM1_BASE + TIM_CH4CVR_OFF) as usize as *mut u32, mid);
        core::ptr::write_volatile(
            BOOTLOADER_MAGIC_SRAM_ADDR as usize as *mut u16,
            BOOTLOADER_MAGIC_ENTER_DFU,
        );
        core::ptr::write_volatile(
            (IWDG_BASE + IWDG_CTLR_OFF) as usize as *mut u32,
            IWDG_KEY_UNLOCK,
        );
        core::ptr::write_volatile((IWDG_BASE + IWDG_PSCR_OFF) as usize as *mut u32, 0);
        core::ptr::write_volatile((IWDG_BASE + IWDG_RLDR_OFF) as usize as *mut u32, 2);
        core::ptr::write_volatile(
            (IWDG_BASE + IWDG_CTLR_OFF) as usize as *mut u32,
            IWDG_KEY_RELOAD,
        );
        core::ptr::write_volatile(
            (IWDG_BASE + IWDG_CTLR_OFF) as usize as *mut u32,
            IWDG_KEY_ENABLE,
        );
    }
    loop {
        core::hint::spin_loop();
    }
}
