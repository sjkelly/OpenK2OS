//! `k2rfid_gd32e230`: Freestanding `GD32E230` (`ARM Cortex-M23`, `8 KiB` SRAM) side-spool
//! RFID reader firmware for Creality K2 Plus (`F008`, `0x11`, `rfd0_010_G21`).

#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_std)]
#![cfg_attr(all(target_arch = "arm", target_os = "none"), no_main)]
#![deny(warnings)]

#[cfg(all(target_arch = "arm", target_os = "none"))]
mod fw_target {
    use core::panic::PanicInfo;

    use k2rfid_core::{RfidScanner, FW_TAG};
    use k2rfid_fw::{
        enable_irqs, fault_safe_reset, feed_fwdgt, gd32e230_boot_init, notify_pin_is_high,
        set_notify_pin, timer5_irq_handler, usart0_irq_handler, Gd32E230RfidIo,
        PackedBootImageHeader, VectorTable,
    };

    const RFID_STACK_TOP: u32 = 0x2000_2000;

    #[used]
    #[link_section = ".k2rfid_vectors"]
    static VECTORS: VectorTable = VectorTable::new(
        RFID_STACK_TOP,
        _k2rfid_reset,
        _k2rfid_systick_isr,
        _k2rfid_timer5_isr,
        _k2rfid_usart0_isr,
        _k2rfid_fault_trap,
    );

    #[used]
    #[link_section = ".k2rfid_hdr"]
    static BOOT_HEADER: PackedBootImageHeader = PackedBootImageHeader::new(FW_TAG);

    #[no_mangle]
    pub unsafe extern "C" fn _k2rfid_fault_trap() {
        fault_safe_reset();
    }

    #[panic_handler]
    fn panic(_info: &PanicInfo) -> ! {
        unsafe { fault_safe_reset() }
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2rfid_systick_isr() {}

    #[no_mangle]
    pub unsafe extern "C" fn _k2rfid_timer5_isr() {
        timer5_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2rfid_usart0_isr() {
        usart0_irq_handler();
    }

    #[no_mangle]
    #[unsafe(naked)]
    pub unsafe extern "C" fn _k2rfid_reset() {
        core::arch::naked_asm!(
            "cpsid i",
            "ldr r0, ={sp_top}",
            "mov sp, r0",
            "bl _k2rfid_main",
            sp_top = const RFID_STACK_TOP,
        );
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2rfid_main() -> ! {
        gd32e230_boot_init();

        let mut io = Gd32E230RfidIo::new();
        let mut scanner = RfidScanner::new();

        enable_irqs();

        // Populate `fm175xx_ok` and `chip_version` (`0xA2`) immediately at boot before the first
        // `100 ms` scan wait so an early post-wake `0x0F` query sees healthy I2C telemetry at once.
        let _ = scanner.probe_chip(&mut io);
        io.diag.fm175xx_ok = scanner.fm175xx_ok;
        io.diag.chip_version = scanner.chip_version;
        io.diag.i2c_errors = scanner.i2c_errors;

        loop {
            feed_fwdgt();
            io.service_rs485();

            let new_rec = scanner.step(&mut io, || {
                feed_fwdgt();
            });
            io.diag.fm175xx_ok = scanner.fm175xx_ok;
            io.diag.chip_version = scanner.chip_version;
            io.diag.reads_ok = scanner.reads_ok;
            io.diag.i2c_errors = scanner.i2c_errors;

            if let Some(rec) = new_rec {
                io.proto.latch_tag(rec, scanner.last_meta);
                set_notify_pin(true);
                io.diag.pa6_high = notify_pin_is_high();
            }
        }
    }
}

#[cfg(not(all(target_arch = "arm", target_os = "none")))]
fn main() {}
