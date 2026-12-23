//! `k2belt_ch32v003`: Freestanding `WCH CH32V003` (`QingKe V2A`, `RV32EC`) auto belt tensioner
//! firmware binary for Creality K2 Plus (`F008`, `0x21` X / `0x22` Y, `bet0_023_C03`).

#![cfg_attr(target_arch = "riscv32", no_std)]
#![cfg_attr(target_arch = "riscv32", no_main)]
#![deny(warnings)]

#[cfg(target_arch = "riscv32")]
mod fw_target {
    use k2belt_core::{
        AdcTrimmedFilter, BeltAction, BeltFrameParser, BeltProtocol, BAUD_CODE_230400,
        CS1237_CFG_10HZ, CS1237_CFG_40HZ, FW_TAG,
    };
    use k2belt_fw::{
        ch32v003_boot_init, cs1237_drdy_high, cs1237_read_27bit, cs1237_rw_config,
        enable_global_irqs, feed_iwdg, pop_rx_byte, stepper_is_busy, stepper_start, stepper_stop,
        system_reset_to_bootloader, ticks_50us, tim2_irq_handler, usart1_irq_handler,
        usart1_send_blocking, usart1_set_baud, Ch32v003CalFlash, PackedBootImageHeader,
    };

    /// `4.0 ms` (`80 × 50 µs`) inter-frame idle reset for partial/corrupt RS-485 fragments.
    const RX_IDLE_RESET_TICKS: u32 = 80;
    /// `10.0 s` (`200,000 × 50 µs`) bus-silence deadman auto-revert to `230,400 bps`.
    const BAUD_DEADMAN_TICKS: u32 = 200_000;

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
        proto.set_cs1237_cfg(CS1237_CFG_10HZ);
        let mut flash = Ch32v003CalFlash::new();
        let mut adc_filter = AdcTrimmedFilter::new();

        // Start with prev_drdy_high = true so if CS1237 is already asserting ~DRDY LOW at boot,
        // the very first loop iteration begins the non-blocking 40 Hz config handshake immediately.
        let mut prev_drdy_high = true;
        let mut last_adc_tick = ticks_50us();
        let mut last_rx_tick = last_adc_tick;
        let mut last_valid_bus_tick = last_adc_tick;
        let mut active_baud = BAUD_CODE_230400;

        // Non-blocking CS1237 40 Hz (0x1C) config write + readback state machine (falls back to 10 Hz if unverified).
        let mut cfg_verified = false;
        let mut cfg_need_readback = false;
        let mut cfg_attempts: u8 = 0;

        enable_global_irqs();

        loop {
            feed_iwdg();
            let now = ticks_50us();

            // 1. Automatic 10.0 s deadman revert back to 230,400 bps if no valid 0xF7 frame seen.
            if active_baud != BAUD_CODE_230400
                && now.wrapping_sub(last_valid_bus_tick) >= BAUD_DEADMAN_TICKS
            {
                active_baud = BAUD_CODE_230400;
                proto.set_baud_code(BAUD_CODE_230400);
                usart1_set_baud(BAUD_CODE_230400);
                parser.reset();
            }

            // 2. Drain circular DMA1_Channel5 RX ring (zero per-byte IRQ overhead up to 1.25 Mbps!).
            let mut saw_rx = false;
            while let Some(b) = pop_rx_byte() {
                saw_rx = true;
                last_rx_tick = now;
                let mut switched_baud = false;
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
                        BeltAction::StopMove { len } => {
                            stepper_stop();
                            usart1_send_blocking(proto.tx_slice(len));
                        }
                        BeltAction::SetBaud {
                            reply_len,
                            baud_code,
                        } => {
                            if reply_len > 0 {
                                usart1_send_blocking(proto.tx_slice(reply_len));
                            }
                            active_baud = baud_code;
                            proto.set_baud_code(baud_code);
                            usart1_set_baud(baud_code);
                            switched_baud = true;
                        }
                        BeltAction::EnterBootloader => {
                            system_reset_to_bootloader();
                        }
                    }
                }
                if parser.take_saw_valid_bus_frame() {
                    last_valid_bus_tick = now;
                }
                if switched_baud {
                    parser.reset();
                    last_valid_bus_tick = ticks_50us();
                    break;
                }
            }
            if !saw_rx && now.wrapping_sub(last_rx_tick) >= RX_IDLE_RESET_TICKS {
                parser.reset();
            }

            // 3. Non-blocking CS1237 40 Hz promotion & trimmed-mean sampling on ~DRDY LOW.
            let drdy_high = cs1237_drdy_high();
            let now_adc = ticks_50us();
            let do_cs = (!drdy_high && prev_drdy_high)
                || (!drdy_high && now_adc.wrapping_sub(last_adc_tick) >= 1_000);
            prev_drdy_high = drdy_high;
            if do_cs {
                if !cfg_verified && cfg_attempts < 3 {
                    if !cfg_need_readback {
                        if cs1237_rw_config(true, CS1237_CFG_40HZ).is_some() {
                            cfg_need_readback = true;
                        }
                    } else if let Some(rb) = cs1237_rw_config(false, 0) {
                        if rb == CS1237_CFG_40HZ {
                            cfg_verified = true;
                            proto.set_cs1237_cfg(rb);
                        } else {
                            cfg_need_readback = false;
                            cfg_attempts += 1;
                        }
                    }
                } else {
                    let raw = cs1237_read_27bit();
                    let filtered = adc_filter.push(raw);
                    proto.set_adc_readings(raw, filtered);
                }
                last_adc_tick = now_adc;
                prev_drdy_high = cs1237_drdy_high();
            }
            // Note: Do NOT execute `wfi` on CH32V003 (`QingKe V2A`) while `DMA1_Channel5` RX is
            // active — WCH silicon suspends `DMA1` during `WFI` sleep (and `PFIC` sleep can race
            // `TIM2`), whereas staying awake at 48 MHz draws ~4 mA and guarantees 0 dropped bytes
            // up to 1.25 Mbps.
        }
    }
}

#[cfg(not(target_arch = "riscv32"))]
fn main() {}
