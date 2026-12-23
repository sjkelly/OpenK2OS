//! `k2belt_ch32v003`: Freestanding `WCH CH32V003` (`QingKe V2A`, `RV32EC`) auto belt tensioner
//! firmware binary for Creality K2 Plus (`F008`, `0x21` X / `0x22` Y, `bet0_023_C03`).

#![cfg_attr(target_arch = "riscv32", no_std)]
#![cfg_attr(target_arch = "riscv32", no_main)]
#![deny(warnings)]

#[cfg(target_arch = "riscv32")]
mod fw_target {
    use k2belt_core::{BeltAction, BeltFrameParser, BeltProtocol, FW_TAG};
    use k2belt_fw::{
        ch32v003_boot_init, cs1237_drdy_high, cs1237_read_27bit, enable_global_irqs, feed_iwdg,
        pop_rx_byte, stepper_is_busy, stepper_start, system_reset_to_bootloader,
        take_rx_idle_expired, ticks_50us, tim2_irq_handler, usart1_irq_handler,
        usart1_send_blocking, Ch32v003CalFlash, PackedBootImageHeader,
    };

    #[used]
    #[link_section = ".k2belt_hdr"]
    static BOOT_HEADER: PackedBootImageHeader = PackedBootImageHeader::new(FW_TAG);

    static mut G_PARSER: BeltFrameParser = BeltFrameParser::new(0);
    static mut G_PROTO: BeltProtocol = BeltProtocol::new(0);

    #[no_mangle]
    pub unsafe extern "C" fn _k2belt_rust_usart1_isr() {
        usart1_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2belt_rust_tim2_isr() {
        tim2_irq_handler();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2belt_rust_main() -> ! {
        let my_addr = ch32v003_boot_init();
        let parser = &mut *core::ptr::addr_of_mut!(G_PARSER);
        let proto = &mut *core::ptr::addr_of_mut!(G_PROTO);
        parser.set_addr(my_addr);
        proto.set_addr(my_addr);
        let mut flash = Ch32v003CalFlash::new();

        // Start with prev_drdy_high = true so if CS1237 is already asserting ~DRDY LOW at boot,
        // the very first loop iteration clocks out an immediate fresh reading.
        let mut prev_drdy_high = true;
        let mut last_adc_tick = ticks_50us();

        enable_global_irqs();

        loop {
            feed_iwdg();

            if take_rx_idle_expired() {
                parser.reset();
            }

            while let Some(b) = pop_rx_byte() {
                if let Some(frame) = parser.push_byte_stream(b) {
                    let action = proto.handle_frame(frame, &mut flash, stepper_is_busy());
                    match action {
                        BeltAction::None => {}
                        BeltAction::Reply { len } => {
                            usart1_send_blocking(proto.tx_slice(len));
                        }
                        BeltAction::ReplyAndMove {
                            len,
                            tighten,
                            edges,
                        } => {
                            usart1_send_blocking(proto.tx_slice(len));
                            stepper_start(tighten, edges);
                        }
                        BeltAction::EnterBootloader => {
                            system_reset_to_bootloader();
                        }
                    }
                }
            }

            // Non-blocking CS1237 10 Hz poll: read on HIGH->LOW ~DRDY transition,
            // or at most once per 150 ms (3000 * 50 us) if ~DRDY was already LOW.
            let drdy_high = cs1237_drdy_high();
            let now = ticks_50us();
            let do_read = (!drdy_high && prev_drdy_high)
                || (!drdy_high && now.wrapping_sub(last_adc_tick) >= 3_000);
            prev_drdy_high = drdy_high;
            if do_read {
                let sample = cs1237_read_27bit();
                proto.set_current_adc(sample);
                last_adc_tick = now;
                prev_drdy_high = cs1237_drdy_high();
            }
        }
    }
}

#[cfg(not(target_arch = "riscv32"))]
fn main() {}
