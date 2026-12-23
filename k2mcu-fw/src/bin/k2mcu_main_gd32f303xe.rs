//! `k2mcu_main_gd32f303xe`: Freestanding `GD32F303RET6` (`64 KiB` SRAM, `512 KiB` Flash)
//! mainboard step-generation MCU firmware (`mcu0_140_G32`, `CRC-16/XMODEM`, zero `USART3` refs).

#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]
#![deny(warnings)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod fw_target {
    use core::cell::UnsafeCell;
    use core::panic::PanicInfo;
    use k2mcu_core::{BoardProfile, MainBoardSpec, McuEngine};
    use k2mcu_fw::{
        dma0_ch5_irq_handler, dma0_ch6_irq_handler, enable_irqs, exti15_10_irq_handler,
        exti3_irq_handler, exti9_5_irq_handler, fault_cutoff_and_reset_tagged, gd32f303_boot_init,
        timer_isr_ack, usart2_init, usart2_irq_handler, Gd32F303Hal, PackedBootImageHeader,
        VectorTable, RESET_TAG_FAULT, RESET_TAG_PANIC,
    };

    const PROFILE: BoardProfile = BoardProfile::MainGd32f303xe;
    const MAIN_STACK_TOP: u32 = 0x2001_0000;
    const MAIN_MOVE_POOL: usize = 4_096;

    #[used]
    #[link_section = ".k2mcu_vectors"]
    static VECTORS: VectorTable = VectorTable::new(
        MAIN_STACK_TOP,
        _k2mcu_reset,
        _k2mcu_timer_isr,
        _k2mcu_exti3_isr,
        _k2mcu_dma0_ch5_isr,
        _k2mcu_dma0_ch6_isr,
        _k2mcu_exti9_5_isr,
        _k2mcu_usart2_isr,
        _k2mcu_fault_trap, // Vector[55] (USART3) MUST stay trapped on mcu0 (PB10=Y-STEP, PB11=X-ENDSTOP)!
        _k2mcu_exti15_10_isr,
        _k2mcu_fault_trap,
    );

    #[used]
    #[link_section = ".k2mcu_hdr"]
    static BOOT_HEADER: PackedBootImageHeader = PackedBootImageHeader::new(*b"k2mc_001_001");

    struct SyncEngine(UnsafeCell<McuEngine<Gd32F303Hal<false>, MAIN_MOVE_POOL, MainBoardSpec>>);
    unsafe impl Sync for SyncEngine {}

    static G_ENGINE: SyncEngine = SyncEngine(UnsafeCell::new(McuEngine::new_zeroed(
        Gd32F303Hal::<false>::new(),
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
            sp_top = const MAIN_STACK_TOP,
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
