//! Cortex-M4 startup runtime, `+0x200` Creality bootloader header, bootloader-handoff
//! interrupt cleanup, `120 MHz` GD32F303 PLL + PMU High-Drive init, and heater-safe fault traps.

use crate::pac::{
    gpio_force_output, rd32, wr32, wr8, AFIO_PCF0, COREDEBUG_DEMCR, DWT_CTRL, DWT_CYCCNT,
    IWDG_CTL, IWDG_PSC, IWDG_RLD, IWDG_STAT, NVIC_ICER, NVIC_ICPR, NVIC_IP, NVIC_ISER, PMU_CS,
    PMU_CTL, RCU_APB1EN, RCU_APB2EN, RCU_CFG0, RCU_CTL, RCU_RSTSCK, SCB_AIRCR, SCB_CFSR, SCB_ICSR,
    SCB_SHPR, SCB_VTOR, SYSTICK_CTRL, SYSTICK_LOAD, SYSTICK_VAL, USART2_IRQN,
};
use k2mcu_core::BoardProfile;

pub const RESET_TAG_FAULT: u32 = 0xFACE_0001;
pub const RESET_TAG_PANIC: u32 = 0xFACE_0002;
pub const RESET_TAG_CMD: u32 = 0xFACE_0003;

/// Boot-preserved hardware reset cause & previous fault trap breadcrumb:
/// `[0] = RCU_RSTSCK` (captured & cleared at boot), `[1] = tag`, `[2] = SCB_CFSR`, `[3] = IPSR`.
static mut G_RESET_DIAG: [u32; 4] = [0; 4];

pub fn read_reset_diag(addr: u32) -> u32 {
    unsafe {
        let diag = core::ptr::addr_of!(G_RESET_DIAG);
        match addr {
            0x4002_1024 => core::ptr::read_volatile((*diag).as_ptr().add(0)),
            0xE000_ED24 => core::ptr::read_volatile((*diag).as_ptr().add(1)),
            0xE000_ED28 => core::ptr::read_volatile((*diag).as_ptr().add(2)),
            0xE000_ED2C => core::ptr::read_volatile((*diag).as_ptr().add(3)),
            _ => 0,
        }
    }
}

/// Exact Creality `#pragma pack(1)` `+0x200` (`0x0800_3200`) bootloader image header (`32 B` padded).
/// `crc16` (`CRC-16/XMODEM` for `mcu0`, `CRC-16/BUYPASS` for `noz0`) and `app_len` are stamped
/// post-`objcopy` by `tools/mcu/k2mcu_image.py`.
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

/// Cortex-M4 vector table placed at `0x0800_3000` (`64` slots = `256 B`, well before `+0x200`).
#[repr(C, align(256))]
pub struct VectorTable {
    pub initial_sp: u32,
    pub vectors: [unsafe extern "C" fn(); 63],
}

impl VectorTable {
    pub const fn new(
        initial_sp: u32,
        reset: unsafe extern "C" fn(),
        systick: unsafe extern "C" fn(),
        usart2: unsafe extern "C" fn(),
        fault: unsafe extern "C" fn(),
    ) -> Self {
        let mut v = [fault; 63];
        v[0] = reset; // Exception 1: Reset_Handler
        v[14] = systick; // Exception 15: SysTick_Handler
        v[53] = usart2; // Exception 54: IRQ 38 = USART2_IRQHandler
        Self {
            initial_sp,
            vectors: v,
        }
    }
}

#[inline(always)]
pub fn disable_irqs() -> u32 {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        let primask: u32;
        core::arch::asm!("mrs {}, primask", "cpsid i", out(reg) primask, options(nomem, nostack));
        primask
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        0
    }
}

#[inline(always)]
pub fn restore_irqs(primask: u32) {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        core::arch::asm!("msr primask, {}", in(reg) primask, options(nomem, nostack));
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        let _ = primask;
    }
}

/// Mask `SysTick` (priority `0x20`) and lower-priority interrupts via Cortex-M4 `BASEPRI`,
/// keeping `USART2_IRQHandler` (priority `0x00`) 100% unmasked so host RX never overruns!
#[inline(always)]
pub fn mask_timer_irqs() -> u32 {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        let prev: u32;
        let prio: u32 = 0x20;
        core::arch::asm!(
            "mrs {prev}, basepri",
            "msr basepri_max, {prio}",
            prev = out(reg) prev,
            prio = in(reg) prio,
            options(nomem, nostack)
        );
        prev
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        0
    }
}

#[inline(always)]
pub fn restore_timer_irqs(prev_basepri: u32) {
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    unsafe {
        core::arch::asm!("msr basepri, {}", in(reg) prev_basepri, options(nomem, nostack));
    }
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        let _ = prev_basepri;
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

/// Immediately force all board heater & motor-enable pins safe, record fault breadcrumb,
/// and issue `NVIC_SystemReset()` into the `12 KiB` factory UART bootloader.
#[inline(never)]
pub unsafe fn fault_cutoff_and_reset_tagged(profile: BoardProfile, tag: u32) -> ! {
    let _ = disable_irqs();
    for p in profile.fault_safe_pins() {
        gpio_force_output(p.pin, p.high);
    }
    let cfsr = rd32(SCB_CFSR);
    let ipsr: u32;
    #[cfg(all(target_arch = "arm", target_os = "none"))]
    core::arch::asm!("mrs {}, ipsr", out(reg) ipsr, options(nomem, nostack));
    #[cfg(not(all(target_arch = "arm", target_os = "none")))]
    {
        ipsr = 0;
    }
    let p = core::ptr::addr_of_mut!(G_RESET_DIAG) as *mut u32;
    core::ptr::write_volatile(p.add(1), tag);
    core::ptr::write_volatile(p.add(2), cfsr);
    core::ptr::write_volatile(p.add(3), ipsr);
    dsb_isb();
    let aircr = rd32(SCB_AIRCR);
    wr32(SCB_AIRCR, 0x05FA_0004 | (aircr & 0x0700));
    dsb_isb();
    loop {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        core::arch::asm!("wfi", options(nomem, nostack));
    }
}

#[inline(never)]
pub unsafe fn fault_cutoff_and_reset(profile: BoardProfile) -> ! {
    fault_cutoff_and_reset_tagged(profile, RESET_TAG_FAULT)
}

/// Perform full GD32F303 bare-metal reset initialization matching stock `armcm_main`:
/// 1. Bootloader handoff interrupt cleanup (disable/clear NVIC, SysTick, SCB pending bits, set VTOR).
/// 2. Copy `.data` and zero `.bss`.
/// 3. Apply `INITIAL_PINS` immediately (before clocks/IWDG/UART) so heaters are forced OFF within µs.
/// 4. Step down bootloader clocks via `IRC8M`, bring up `8 MHz HXTAL / 2 * 30 = 120 MHz` PLL +
///    GD32F303 `PMU` High-Drive (`LDOVS=11`, `HDEN`/`HDRF`, `HDS`/`HDSRF`), `APB1=60 MHz`,
///    `APB2=60 MHz`, `ADCCLK=10 MHz`.
/// 5. Configure `AFIO_PCF0.SWJ_CFG = 0b010` (free `PA15`/`PB3`/`PB4`, keep SWD active).
/// 6. Enable `CoreDebug->DEMCR.TRCENA` + `DWT->CYCCNT` (`120 MHz` master clock).
/// 7. Set NVIC priorities (`USART2 = 0x00`, `SysTick = 0x20`) and enable `USART2_IRQn`.
/// 8. Arm `500 ms` `IWDG` (`PR=1 /8 = 5 kHz`, `RLR=2500`).
pub unsafe fn gd32f303_boot_init(profile: BoardProfile) {
    let _ = disable_irqs();

    // 1. Relocate vector table and scrub all bootloader interrupt state.
    wr32(SCB_VTOR, 0x0800_3000);
    for i in 0..8usize {
        wr32(NVIC_ICER + i * 4, 0xFFFF_FFFF);
        dsb_isb();
        wr32(NVIC_ICPR + i * 4, 0xFFFF_FFFF);
    }
    for i in 0..240usize {
        wr8(NVIC_IP + i, 0);
    }
    wr32(SYSTICK_CTRL, 0x04); // CLKSOURCE=HCLK, ENABLE=0, TICKINT=0
    wr32(SYSTICK_LOAD, 0x00FF_FFFF);
    wr32(SYSTICK_VAL, 0);
    dsb_isb();
    wr32(SCB_ICSR, 0x0A00_0000); // PENDSTCLR | PENDSVCLR
    for i in 0..12usize {
        wr8(SCB_SHPR + i, 0);
    }
    dsb_isb();

    // Capture hardware reset cause & prior-boot software fault breadcrumb BEFORE zeroing `.bss`.
    let boot_rstsck = rd32(RCU_RSTSCK);
    wr32(RCU_RSTSCK, boot_rstsck | (1 << 24)); // Clear sticky reset flags (RSTFC)
    let diag_ptr = core::ptr::addr_of!(G_RESET_DIAG) as *const u32;
    let prev_tag = core::ptr::read_volatile(diag_ptr.add(1));
    let prev_cfsr = core::ptr::read_volatile(diag_ptr.add(2));
    let prev_ipsr = core::ptr::read_volatile(diag_ptr.add(3));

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

    // Store captured reset diagnostics now that `.bss` is zeroed.
    let diag_mut = core::ptr::addr_of_mut!(G_RESET_DIAG) as *mut u32;
    core::ptr::write_volatile(diag_mut.add(0), boot_rstsck);
    core::ptr::write_volatile(diag_mut.add(1), prev_tag);
    core::ptr::write_volatile(diag_mut.add(2), prev_cfsr);
    core::ptr::write_volatile(diag_mut.add(3), prev_ipsr);

    // 3. Enable AFIO + GPIOA..D clocks, free JTAG pins while keeping SWD active, apply INITIAL_PINS.
    wr32(RCU_APB2EN, rd32(RCU_APB2EN) | 0x0000_003D); // AFEN | PAEN | PBEN | PCEN | PDEN
    let pcf0 = rd32(AFIO_PCF0) & !0x0700_0000;
    wr32(AFIO_PCF0, pcf0 | 0x0200_0000); // SWJ_CFG = 0b010 (JTAG off, SWD on)
    for p in profile.initial_pins() {
        gpio_force_output(p.pin, p.high);
    }

    // 4. Safe clock step-down via IRC8M, then 8 MHz HXTAL / 2 * 30 = 120 MHz PLL + PMU High-Drive.
    wr32(RCU_CTL, rd32(RCU_CTL) | 0x01); // IRC8MEN
    while (rd32(RCU_CTL) & 0x02) == 0 {} // Wait IRC8MSTB

    // Step AHB prescaler down cleanly before switching SYSCLK back to IRC8M.
    let cfg = rd32(RCU_CFG0) & !0xF0;
    wr32(RCU_CFG0, cfg | 0x80); // AHB / 2
    spin_cycles(80);
    wr32(RCU_CFG0, cfg | 0x90); // AHB / 4
    spin_cycles(80);
    wr32(RCU_CFG0, (rd32(RCU_CFG0) & !0x03) | 0x00); // SCS = IRC8M
    while (rd32(RCU_CFG0) & 0x0C) != 0x00 {}

    // Disable PLL before reconfiguring multipliers.
    wr32(RCU_CTL, rd32(RCU_CTL) & !(1 << 24));
    while (rd32(RCU_CTL) & (1 << 25)) != 0 {}

    // Enable HXTAL (8.000 MHz crystal).
    wr32(RCU_CTL, rd32(RCU_CTL) | (1 << 16));
    while (rd32(RCU_CTL) & (1 << 17)) == 0 {}

    // Enable PMU clock and select LDOVS = 0b11 for 120 MHz.
    wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 28));
    wr32(PMU_CTL, rd32(PMU_CTL) | 0x0000_C000);

    // Configure PLL: HXTAL / 2 (PREDV0=1) * 30 (PLLMF=0b11101 -> bit27 | 0x0034_0000),
    // AHB=/1, APB1=/2 (0x400), APB2=/2 (0x2000), ADCCLK=APB2/6 (0x8000).
    let pll_cfg = (1 << 16) // PLLSEL = HXTAL
        | (1 << 17)         // PREDV0 = /2 -> 4 MHz
        | 0x0834_0000       // PLLMF = x30 -> 120 MHz
        | 0x0000_0400       // APB1 = HCLK / 2 = 60 MHz
        | 0x0000_2000       // APB2 = HCLK / 2 = 60 MHz
        | 0x0000_8000;      // ADCPSC = APB2 / 6 = 10 MHz
    wr32(RCU_CFG0, pll_cfg);

    // Start PLL & wait PLLSTB.
    wr32(RCU_CTL, rd32(RCU_CTL) | (1 << 24));
    while (rd32(RCU_CTL) & (1 << 25)) == 0 {}

    // Engage GD32F303 High-Drive mode (`HDEN` -> `HDRF`, `HDS` -> `HDSRF`) before switching to 120 MHz.
    wr32(PMU_CTL, rd32(PMU_CTL) | (1 << 16));
    while (rd32(PMU_CS) & (1 << 16)) == 0 {}
    wr32(PMU_CTL, rd32(PMU_CTL) | (1 << 17));
    while (rd32(PMU_CS) & (1 << 17)) == 0 {}

    // Switch SYSCLK to PLL and confirm SCSS == 0b10.
    wr32(RCU_CFG0, (rd32(RCU_CFG0) & !0x03) | 0x02);
    while (rd32(RCU_CFG0) & 0x0C) != 0x08 {}

    // 5. Enable CoreDebug TRCENA and DWT->CYCCNT (`120 MHz` master timer).
    wr32(COREDEBUG_DEMCR, rd32(COREDEBUG_DEMCR) | (1 << 24));
    wr32(DWT_CYCCNT, 0);
    wr32(DWT_CTRL, rd32(DWT_CTRL) | 1);

    // 6. Configure interrupt priorities: USART2 = 0x00 (highest), SysTick = 0x20.
    wr8(NVIC_IP + USART2_IRQN, 0x00);
    wr8(SCB_SHPR + 11, 0x20); // SHPR[11] = SysTick (Exception 15 - 4)
    wr32(NVIC_ISER + (USART2_IRQN / 32) * 4, 1u32 << (USART2_IRQN % 32));

    // 7. Arm 500 ms hardware watchdog (`IWDG`: PR=1 (/8 = 5 kHz), RLR=2500).
    wr32(IWDG_CTL, 0x5555);
    while (rd32(IWDG_STAT) & 0x03) != 0 {}
    wr32(IWDG_PSC, 1);
    wr32(IWDG_RLD, 2500);
    wr32(IWDG_CTL, 0xAAAA);
    wr32(IWDG_CTL, 0xCCCC);
}

#[inline(never)]
fn spin_cycles(mut n: u32) {
    while n > 0 {
        n -= 1;
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        unsafe {
            core::arch::asm!("nop", options(nomem, nostack));
        }
    }
}
