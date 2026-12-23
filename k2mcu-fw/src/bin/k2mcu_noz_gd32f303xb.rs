//! `k2mcu_noz_gd32f303xb`: Freestanding `GD32F303CBT6` (`32 KiB` SRAM, `128 KiB` Flash)
//! toolhead step-generation MCU firmware (`noz0_130_G30`, `CRC-16/BUYPASS`, IRQ-driven `USART3`
//! `230,400` bridge, hardware `SPI0` LIS2DW, and `EXTI` fan tach / CS1237 DRDY).

#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]
#![deny(warnings)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod fw_target {
    use core::cell::UnsafeCell;
    use core::panic::PanicInfo;
    use k2mcu_core::{BoardProfile, McuEngine, NozzleBoardSpec};
    use k2mcu_fw::{
        dma0_ch5_irq_handler, dma0_ch6_irq_handler, enable_irqs, exti15_10_irq_handler,
        exti3_irq_handler, exti9_5_irq_handler, fault_cutoff_and_reset_tagged, gd32f303_boot_init,
        timer_isr_ack, usart2_init, usart2_irq_handler, usart3_irq_handler, Gd32F303Hal,
        PackedBootImageHeader, VectorTable, RESET_TAG_FAULT, RESET_TAG_PANIC,
    };

    const PROFILE: BoardProfile = BoardProfile::NozzleGd32f303xb;
    const NOZ_STACK_TOP: u32 = 0x2000_8000;
    const NOZ_MOVE_POOL: usize = 1_664; // +303 above stock 1,361 while preserving >= 6.6 KiB stack with 512B DMA rings

    #[used]
    #[link_section = ".k2mcu_vectors"]
    static VECTORS: VectorTable = VectorTable::new(
        NOZ_STACK_TOP,
        _k2mcu_reset,
        _k2mcu_timer_isr,
        _k2mcu_exti3_isr,
        _k2mcu_dma0_ch5_isr,
        _k2mcu_dma0_ch6_isr,
        _k2mcu_exti9_5_isr,
        _k2mcu_usart2_isr,
        _k2mcu_usart3_isr,
        _k2mcu_exti15_10_isr,
        _k2mcu_fault_trap,
    );

    #[used]
    #[link_section = ".k2mcu_hdr"]
    static BOOT_HEADER: PackedBootImageHeader = PackedBootImageHeader::new(*b"k2nz_001_001");

    struct SyncEngine(UnsafeCell<McuEngine<Gd32F303Hal<true>, NOZ_MOVE_POOL, NozzleBoardSpec>>);
    unsafe impl Sync for SyncEngine {}

    static G_ENGINE: SyncEngine = SyncEngine(UnsafeCell::new(McuEngine::new_zeroed(
        Gd32F303Hal::<true>::new(),
    )));

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_fault_trap() {
        fault_cutoff_and_reset_tagged(PROFILE, RESET_TAG_FAULT);
    }

    #[panic_handler]
    fn panic(_info: &PanicInfo) -> ! {
        unsafe { fault_cutoff_and_reset_tagged(PROFILE, RESET_TAG_PANIC) }
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_exti3_isr() {
        exti3_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_usart2_isr() {
        usart2_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_usart3_isr() {
        usart3_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_dma0_ch5_isr() {
        dma0_ch5_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_dma0_ch6_isr() {
        dma0_ch6_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_exti9_5_isr() {
        exti9_5_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_exti15_10_isr() {
        exti15_10_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_timer_isr() {
        timer_isr_ack();
        (*G_ENGINE.0.get()).on_timer_isr();
    }

    #[no_mangle]
    #[unsafe(naked)]
    pub unsafe extern "C" fn _k2mcu_reset() {
        core::arch::naked_asm!(
            "cpsid i",
            "ldr r0, ={sp_top}",
            "mov sp, r0",
            "bl _k2mcu_main",
            sp_top = const NOZ_STACK_TOP,
        );
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2mcu_main() -> ! {
        gd32f303_boot_init(PROFILE);
        usart2_init();
        let eng = G_ENGINE.0.get();
        (*eng).boot_init_board(PROFILE);
        enable_irqs();
        loop {
            (*eng).poll_background();
        }
    }
}

#[cfg(not(all(target_arch = "arm", target_os = "none")))]
fn main() {}
