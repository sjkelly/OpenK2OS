//! Cortex-M23 (`GD32E230`) vector table, `+0x200` Creality bootloader header, clean bootloader
//! NVIC/SysTick handoff (strictly 32-bit word IPR/SHPR accesses per ARMv8-M Baseline), `72 MHz`
//! `HXTAL × 9` PLL bring-up, `1.60 s` `FWDGT`, and fail-safe `PA6 = LOW` fault trap.

use crate::pac::*;

/// Exact Creality `#pragma pack(1)` `+0x200` (`0x0800_3200`) bootloader image header (`32 B`).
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

/// Cortex-M23 vector table placed at `0x0800_3000` (`48` entries = `192 B` < `+0x200`).
#[repr(C, align(256))]
pub struct VectorTable {
    pub initial_sp: u32,
    pub vectors: [unsafe extern "C" fn(); 47],
}

impl VectorTable {
    pub const fn new(
        initial_sp: u32,
        reset: unsafe extern "C" fn(),
        systick: unsafe extern "C" fn(),
        timer5: unsafe extern "C" fn(),
        usart0: unsafe extern "C" fn(),
        fault: unsafe extern "C" fn(),
    ) -> Self {
        let mut v = [fault; 47];
        v[0] = reset; // Exception 1: Reset_Handler
        v[14] = systick; // Exception 15: SysTick_Handler
        v[32] = timer5; // Exception 33: IRQ 17 = TIMER5_IRQHandler (1 ms tick)
        v[42] = usart0; // Exception 43: IRQ 27 = USART0_IRQHandler (230,400 RS-485)
        Self {
            initial_sp,
            vectors: v,
        }
    }
}

#[inline(always)]
pub fn disable_irqs() {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        core::arch::asm!("cpsid i", options(nomem, nostack));
    }
}

#[inline(always)]
pub fn enable_irqs() {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        core::arch::asm!("cpsie i", options(nomem, nostack));
    }
}

#[inline(always)]
pub fn dsb_isb() {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        core::arch::asm!("dsb sy", "isb sy", options(nomem, nostack));
    }
}

/// Immediately force `PA6 = LOW` (deassert host notify pin) and issue `SCB->AIRCR` system reset
/// into the `12 KiB` factory `0xFB` RS-485 bootloader.
#[inline(never)]
pub unsafe fn fault_safe_reset() -> ! {
    disable_irqs();
    if (rd32(RCU_AHBEN) & RCU_AHB_PAEN) != 0 {
        wr32(GPIOA_BC, 1 << 6); // PA6 = LOW
    }
    dsb_isb();
    wr32(SCB_AIRCR, SCB_AIRCR_SYSRESETREQ);
    dsb_isb();
    loop {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        core::arch::asm!("wfi", options(nomem, nostack));
    }
}

/// Wait for `USART0` TX completion, then issue `SCB->AIRCR` system reset into `0xFB` bootloader.
#[inline(never)]
pub unsafe fn system_reset_to_bootloader() -> ! {
    disable_irqs();
    let mut guard = 20_000u32;
    while (rd32(USART0_STAT) & USART_STAT_TC) == 0 && guard > 0 {
        guard -= 1;
    }
    wr32(GPIOA_BC, 1 << 6); // PA6 = LOW
    dsb_isb();
    wr32(SCB_AIRCR, SCB_AIRCR_SYSRESETREQ);
    dsb_isb();
    loop {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        core::arch::asm!("wfi", options(nomem, nostack));
    }
}

/// Set one NVIC interrupt priority on ARMv8-M Baseline using strictly 32-bit word RMW.
#[inline(always)]
unsafe fn nvic_enable_irq_word(irqn: usize, prio: u8) {
    let reg = NVIC_IPR + ((irqn / 4) * 4) as u32;
    let shift = (irqn % 4) * 8;
    let cur = rd32(reg) & !(0xFFu32 << shift);
    wr32(reg, cur | ((prio as u32) << shift));
    wr32(NVIC_ISER, 1u32 << irqn);
}

/// Full GD32E230 bare-metal initialization:
/// 1. Relocate `SCB->VTOR = 0x0800_3000` and scrub all bootloader NVIC/SysTick state (32-bit writes).
/// 2. Copy `.data` and zero `.bss`.
/// 3. Step down clocks via `IRC8M`, bring up `8 MHz HXTAL × 9 = 72 MHz` PLL (`FMC_WS = 2`).
/// 4. Enable `GPIOA`, `USART0`, `TIMER2`, `TIMER5`, and arm `1.60 s` `FWDGT`.
pub unsafe fn gd32e230_boot_init() {
    disable_irqs();

    // 1. Clean Cortex-M23 vector table, NVIC, and SysTick state from factory bootloader.
    wr32(SCB_VTOR, 0x0800_3000);
    wr32(NVIC_ICER, 0xFFFF_FFFF);
    dsb_isb();
    wr32(NVIC_ICPR, 0xFFFF_FFFF);
    for i in 0..8u32 {
        wr32(NVIC_IPR + i * 4, 0);
    }
    wr32(SYSTICK_CTRL, 0x04); // CLKSOURCE=HCLK, ENABLE=0, TICKINT=0
    wr32(SYSTICK_LOAD, 0x00FF_FFFF);
    wr32(SYSTICK_VAL, 0);
    dsb_isb();
    wr32(SCB_ICSR, 0x0A00_0000); // PENDSTCLR | PENDSVCLR
    wr32(SCB_SHPR2, 0);
    wr32(SCB_SHPR3, 0);
    dsb_isb();

    // 2. Initialize `.data` and `.bss` (ARM bare-metal target only).
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    {
        extern "C" {
            static mut _sdata: u32;
            static mut _edata: u32;
            static _sidata: u32;
            static mut _sbss: u32;
            static mut _ebss: u32;
        }
        let mut dst = core::ptr::addr_of_mut!(_sdata);
        let end = core::ptr::addr_of_mut!(_edata);
        let mut src = core::ptr::addr_of!(_sidata);
        while dst < end {
            core::ptr::write_volatile(dst, core::ptr::read_volatile(src));
            dst = dst.add(1);
            src = src.add(1);
        }
        let mut bss = core::ptr::addr_of_mut!(_sbss);
        let bss_end = core::ptr::addr_of_mut!(_ebss);
        while bss < bss_end {
            core::ptr::write_volatile(bss, 0);
            bss = bss.add(1);
        }
    }

    // 3. Safe clock step-down via IRC8M, then 8.000 MHz HXTAL * 9 = 72.000 MHz PLL.
    wr32(RCU_CTL, rd32(RCU_CTL) | RCU_CTL_IRC8MEN);
    while (rd32(RCU_CTL) & RCU_CTL_IRC8MSTB) == 0 {}
    wr32(RCU_CFG0, rd32(RCU_CFG0) & !0x03); // SCS = IRC8M
    while (rd32(RCU_CFG0) & 0x0C) != 0x00 {}
    wr32(RCU_CTL, rd32(RCU_CTL) & !RCU_CTL_PLLEN);
    while (rd32(RCU_CTL) & RCU_CTL_PLLSTB) != 0 {}

    // Enable 8 MHz external crystal (HXTAL).
    wr32(RCU_CTL, rd32(RCU_CTL) | RCU_CTL_HXTALEN);
    let mut hxtal_wait = 0xFFFFu32;
    while (rd32(RCU_CTL) & RCU_CTL_HXTALSTB) == 0 && hxtal_wait > 0 {
        hxtal_wait -= 1;
    }

    // Configure 2 Flash wait states for 72 MHz HCLK (`FMC_WS = 2`, exact match to stock rfd0).
    wr32(FMC_WS, (rd32(FMC_WS) & !0x07) | 0x02);

    // Clear AHB/APB1/APB2 prescalers and PLL multiplier fields, then set:
    // PLLSEL = HXTAL (bit 16), PREDV = /1 (bit 17 = 0), PLLMF = x9 (0b0111 << 18) -> 0x001D_0000.
    let cfg = rd32(RCU_CFG0) & 0x77C2_000F;
    wr32(RCU_CFG0, cfg | 0x001D_0000);

    // Start PLL & wait PLLSTB.
    wr32(RCU_CTL, rd32(RCU_CTL) | RCU_CTL_PLLEN);
    while (rd32(RCU_CTL) & RCU_CTL_PLLSTB) == 0 {}

    // Switch SYSCLK to PLL and confirm SCSS == 0b10.
    wr32(RCU_CFG0, (rd32(RCU_CFG0) & !0x03) | 0x02);
    while (rd32(RCU_CFG0) & 0x0C) != 0x08 {}

    // 4. Enable peripheral clocks (`GPIOA`, `USART0`, `TIMER2`, `TIMER5`).
    wr32(RCU_AHBEN, rd32(RCU_AHBEN) | RCU_AHB_PAEN);
    wr32(RCU_APB2EN, rd32(RCU_APB2EN) | RCU_APB2_USART0EN);
    wr32(
        RCU_APB1EN,
        rd32(RCU_APB1EN) | RCU_APB1_TIMER2EN | RCU_APB1_TIMER5EN,
    );

    // 5. Configure SysTick free-running 72 MHz down-counter (1 ms reload = 71,999, no IRQ)
    //    for sub-microsecond I2C timing.
    wr32(SYSTICK_LOAD, 71_999);
    wr32(SYSTICK_VAL, 0);
    wr32(SYSTICK_CTRL, 0x05); // ENABLE | CLKSOURCE (72 MHz)

    // 6. Initialize GPIOA, TIMER2 (muted PA7), TIMER5 (1 ms tick), and USART0 (230,400 8N1).
    crate::hal::peripherals_init();

    // 7. Enable USART0 (IRQ 27, highest prio 0x00) and TIMER5 (IRQ 17, prio 0x40).
    nvic_enable_irq_word(USART0_IRQN, 0x00);
    nvic_enable_irq_word(TIMER5_IRQN, 0x40);

    // 8. Arm 1.60 s hardware watchdog (`FWDGT`: ~40 kHz / 64 = 625 Hz, RLD = 1000).
    wr32(FWDGT_CTL, FWDGT_KEY_UNLOCK);
    let mut wguard = 20_000u32;
    while (rd32(FWDGT_STAT) & 0x03) != 0 && wguard > 0 {
        wguard -= 1;
    }
    wr32(FWDGT_PSC, 4); // /64
    wr32(FWDGT_RLD, 1000);
    wr32(FWDGT_CTL, FWDGT_KEY_RELOAD);
    wr32(FWDGT_CTL, FWDGT_KEY_ENABLE);
}
