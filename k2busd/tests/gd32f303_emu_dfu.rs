//! End-to-end virtual binary tests executing the real cross-compiled ARM Cortex-M4
//! `k2mcu-main-gd32f303xe.bin` (`mcu0`) and `k2mcu-noz-gd32f303xb.bin` (`noz0`) images
//! inside `gd32_emu` (Thumb-2 CPU + GD32F303 SoC + dual-CRC `12 KiB` factory bootloader).

mod ch32_emu;
mod gd32_emu;

use ch32_emu::bootloader::{Variant as FocVariant, VirtualCh32Motor};
use ch32_emu::soc::PlantConfig;
use ch32_emu::{build_factory_flash_pages, load_k2foc_bin};
use gd32_emu::bootloader::{McuRunMode, VirtualGd32Mcu};
use gd32_emu::load_k2mcu_bin;
use gd32_emu::soc::{VirtualCs1237, VirtualFanTach, VirtualLis2dw, VirtualTmcUart, VirtualZEndstop};
use gd32_emu::thumb::StepOutcome;
use k2busd::dfu::{
    crc16_buypass, crc16_xmodem, flash_mcu_uart, probe_mcu_uart, DfuPort, McuFlashOpts, McuTarget,
};
use k2busd::proto::{build_frame, parse_frame, FUNC_RS485_ADDR, FUNC_VERSION};
use k2mcu_core::board::{
    MAIN_IDENTIFY_ZLIB, MAIN_INITIAL_PINS, NOZZLE_IDENTIFY_ZLIB, NOZZLE_INITIAL_PINS, PA0, PA12,
    PA15, PA4, PA5, PA6, PA7, PA9, PB0, PB1, PB10, PB11, PB13, PB14, PB15, PB2, PB3, PB4, PB5,
    PB6, PB7, PB8, PB9, PC1, PC12, PC4, PC6, PC7, PC8,
};
use k2mcu_core::proto::{
    check_frame, cmd, encode_frame, resp, vlq_decode_bytes, vlq_decode_i32, vlq_decode_u16,
    vlq_decode_u32, vlq_decode_u8, FrameCheck, MsgBuilder, MESSAGE_HEADER_SIZE, MESSAGE_MAX,
    MESSAGE_TRAILER_SIZE,
};

struct KlipperHostSession {
    seq: u8,
    rx_buf: Vec<u8>,
}

impl KlipperHostSession {
    fn new() -> Self {
        Self {
            seq: 0,
            rx_buf: Vec::new(),
        }
    }

    fn send_msg(&mut self, mcu: &mut VirtualGd32Mcu, msg: &MsgBuilder) {
        let mut frame = [0u8; MESSAGE_MAX];
        let payload = msg.as_payload().expect("valid MsgBuilder payload");
        let n = encode_frame(self.seq, payload, &mut frame).expect("encode Klipper frame");
        self.seq = (self.seq + 1) & 0x0F;
        mcu.send_host_bytes(&frame[..n]);
    }

    fn pump_frames(&mut self, mcu: &mut VirtualGd32Mcu, steps: usize, cycles_per_step: u32) -> Vec<Vec<u8>> {
        let out = mcu
            .run_steps(steps, cycles_per_step)
            .expect("GD32F303 emulator execution fault");
        let _ = out;
        self.rx_buf.extend(mcu.drain_host_rx());
        let mut payloads = Vec::new();
        let mut need_sync = false;
        loop {
            match check_frame(&mut need_sync, &self.rx_buf) {
                FrameCheck::Valid { len, .. } => {
                    let payload = self.rx_buf[MESSAGE_HEADER_SIZE..len - MESSAGE_TRAILER_SIZE].to_vec();
                    self.rx_buf.drain(..len);
                    if !payload.is_empty() {
                        payloads.push(payload);
                    }
                }
                FrameCheck::Discard(n) => {
                    self.rx_buf.drain(..n);
                }
                FrameCheck::NeedMore => break,
            }
        }
        payloads
    }

    /// Decode every Klipper response message ID inside a stream of frame payloads.
    fn find_resp<'a>(frames: &'a [Vec<u8>], resp_id: i32) -> Option<(&'a [u8], usize)> {
        for f in frames {
            let mut pos = 0usize;
            if let Some(id) = vlq_decode_i32(f, &mut pos) {
                if id == resp_id {
                    return Some((f.as_slice(), pos));
                }
            }
        }
        None
    }
}

#[test]
fn mcu0_dfu_boot_clocks_identify_stepgen_trsync_zalign_fancheck_tmcuart_adc_and_reset() {
    let bin = load_k2mcu_bin(McuTarget::Mcu0).expect("build/load k2mcu-main-gd32f303xe.bin");
    let mut mcu = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);

    // 1. Verify bootloader rejects wrong-CRC (BUYPASS instead of XMODEM) on mcu0!
    let mut bad_bin = bin.clone();
    {
        let mut masked = bad_bin.clone();
        masked[0x20C..0x212].fill(0);
        let wrong_crc = crc16_buypass(&masked);
        bad_bin[0x20C..0x20E].copy_from_slice(&wrong_crc.to_le_bytes());
    }
    // Hand-send sync + update + len + chunks of bad_bin to verify virtual bootloader rejects XMODEM mismatch.
    mcu.write_all(&[0x75]).unwrap();
    let mut ack = [0u8; 8];
    assert_eq!(mcu.read_some(&mut ack, 100).unwrap(), 1);
    assert_eq!(ack[0], 0x75);
    mcu.write_all(&[0x01, 0xFE]).unwrap();
    let _ = mcu.read_some(&mut ack, 100).unwrap();
    let len_le = (bad_bin.len() as u32).to_le_bytes();
    let mut len_pkt = [0u8; 5];
    len_pkt[..4].copy_from_slice(&len_le);
    len_pkt[4] = k2busd::dfu::ones_comp_sum(&len_le);
    mcu.write_all(&len_pkt).unwrap();
    let _ = mcu.read_some(&mut ack, 100).unwrap();
    for chunk in bad_bin.chunks(2048) {
        let mut pkt = chunk.to_vec();
        pkt.push(k2busd::dfu::ones_comp_sum(chunk));
        mcu.write_all(&pkt).unwrap();
        let _ = mcu.read_some(&mut ack, 100).unwrap();
    }
    assert!(
        mcu.last_crc_rejected,
        "mcu0 bootloader must reject BUYPASS CRC (requires CRC-16/XMODEM)"
    );
    mcu.enter_bootloader();

    // 2. Run real `k2busd::dfu::flash_mcu_uart` (`--execute`) against the virtual mcu0 bootloader!
    let opts = McuFlashOpts {
        target: McuTarget::Mcu0,
        wait_boot_ms: 100,
        allow_stock_rollback: false,
        enter_boot: false,
        dry_run: false,
    };
    let report = flash_mcu_uart(&mut mcu, &bin, &opts).expect("flash_mcu_uart mcu0");
    assert!(report.ok);
    assert!(report.app_started);
    assert_eq!(report.sector_size_bytes, 2048);
    assert_eq!(report.bytes_written, bin.len());
    assert_eq!(mcu.mode, McuRunMode::App);

    // 3. Boot real ARM Cortex-M4 binary and verify clocks, PMU, SWJ, DWT, IWDG, INITIAL_PINS, `starting`!
    let mut host = KlipperHostSession::new();
    let boot_frames = host.pump_frames(&mut mcu, 60_000, 10);
    assert_eq!(mcu.soc.scb_vtor, 0x0800_3000, "VTOR relocated to 0x08003000");
    assert!(mcu.soc.pll_120mhz_locked(), "120 MHz HXTAL/2*30 PLL locked");
    assert!(mcu.soc.apb2_120mhz_and_adc_10mhz(), "APB2 = 120 MHz, APB1 = 60 MHz, ADCCLK = 10.0 MHz");
    assert!(mcu.soc.irc8m_and_pmu_gated_off(), "IRC8M oscillator & PMU APB1 clock gated off post-PLL");
    assert!(mcu.soc.pmu_high_drive_active(), "GD32F303 PMU High-Drive engaged");
    assert!(mcu.soc.swj_jtag_disabled_swd_enabled(), "AFIO SWJ_CFG = 0b010");
    assert!(mcu.soc.dwt_cyccnt_active(), "CoreDebug TRCENA + DWT CYCCNT active");
    assert_eq!(mcu.soc.usart2_baud, 0x0030, "USART2 must boot at 1,250,000 bps (BRR = 0x0030 = 60 MHz / 48)");
    assert!(mcu.soc.iwdg_armed && mcu.soc.iwdg_feeds > 0, "500 ms IWDG armed and fed");
    for p in MAIN_INITIAL_PINS {
        assert_eq!(
            mcu.soc.gpio_octl(p.pin),
            p.high,
            "mcu0 INITIAL_PINS pin {} mismatch",
            p.pin
        );
    }
    assert!(mcu.soc.gpio_octl(PA12), "PA12 initial HIGH");
    assert!(mcu.soc.gpio_octl(PB0), "PB0 initial HIGH");
    assert!(!mcu.soc.gpio_octl(PC8), "PC8 heater safe-low initial pin");
    assert!(!mcu.soc.gpio_octl(PC12), "PC12 heater safe-low initial pin");
    assert!(
        KlipperHostSession::find_resp(&boot_frames, resp::STARTING).is_some(),
        "firmware must emit Klipper `starting` frame at boot"
    );

    // 4. Fetch full `identify` zlib dictionary over real USART2 ISR!
    let mut dict_zlib = Vec::new();
    loop {
        let mut req = MsgBuilder::new(cmd::IDENTIFY);
        req.push_u32(dict_zlib.len() as u32);
        req.push_u8(40);
        host.send_msg(&mut mcu, &req);
        let frames = host.pump_frames(&mut mcu, 35_000, 10);
        let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::IDENTIFY_RESPONSE)
            .expect("identify_response");
        let off = vlq_decode_u32(f, &mut pos).unwrap();
        let chunk = vlq_decode_bytes(f, &mut pos).unwrap();
        assert_eq!(off as usize, dict_zlib.len());
        if chunk.is_empty() {
            break;
        }
        dict_zlib.extend_from_slice(chunk);
    }
    assert_eq!(
        dict_zlib.as_slice(),
        MAIN_IDENTIFY_ZLIB,
        "emulated mcu0 identify zlib must match MAIN_IDENTIFY_ZLIB byte-for-byte"
    );

    // 5. Verify `get_config` (move_count == 4096) and `query_gpio_status` (reads OCTL)!
    host.send_msg(&mut mcu, &MsgBuilder::new(cmd::GET_CONFIG));
    let frames = host.pump_frames(&mut mcu, 25_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::CONFIG).expect("config resp");
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 0); // is_config = 0
    let _crc = vlq_decode_u32(f, &mut pos).unwrap();
    let is_shutdown = vlq_decode_u8(f, &mut pos).unwrap();
    let move_count = vlq_decode_u16(f, &mut pos).unwrap();
    assert_eq!(is_shutdown, 0);
    assert_eq!(move_count, 4096);
    assert!(
        mcu.soc.dma0_rx_bytes > 0 && mcu.soc.dma0_tx_bytes > 0,
        "USART2 host link must use DMA0_CH5 RX and DMA0_CH6 TX"
    );
    assert_eq!(
        mcu.soc.usart2_rxne_irqs, 0,
        "DMA0_CH5 must eliminate per-byte USART2 RXNE interrupts"
    );
    assert_eq!(
        mcu.soc.usart2_idle_irqs, 0,
        "EXTI3 wakeup must keep USART2 IDLEIE off so CPU never reads USART2_DATA"
    );
    assert!(
        mcu.soc.exti3_irqs > 0 && mcu.soc.dma0_ch6_irqs > 0,
        "EXTI3 PA3 start-bit wakeup & DMA0_CH6 TX complete IRQs must drive host framing"
    );

    let mut gq = MsgBuilder::new(cmd::QUERY_GPIO_STATUS);
    gq.push_u8(0);
    gq.push_u8(PA12);
    host.send_msg(&mut mcu, &gq);
    let frames = host.pump_frames(&mut mcu, 25_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::GPIO_STATUS)
        .unwrap_or_else(|| panic!("missing gpio_status! frames={frames:02x?} pc=0x{:08x} rx_buf={:02x?}", mcu.cpu.pc(), host.rx_buf));
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 0);
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 1);

    // 6. Configure peripherals: stepper (PB10/PB9 both_edge), endstop (PB11), trsync, heater DOs (PC8/PA9),
    //    ADC (PC3), ZAlign, FanCheck (PC6), TmcUart (PC1) and finalize_config!
    let mut cfg = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    cfg.push_u8(12);
    host.send_msg(&mut mcu, &cfg);
    host.pump_frames(&mut mcu, 20_000, 10);

    // oid 0: stepper PB10 step, PB9 dir, invert_step=-1, step_pulse_ticks=0 (both_edge!)
    let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
    cs.push_u8(0);
    cs.push_u8(PB10);
    cs.push_u8(k2mcu_core::board::PB9);
    cs.push_i32(-1);
    cs.push_u32(0);
    host.send_msg(&mut mcu, &cs);

    // oid 1: endstop PB11
    let mut ce = MsgBuilder::new(cmd::CONFIG_ENDSTOP);
    ce.push_u8(1);
    ce.push_u8(PB11);
    ce.push_i32(1);
    host.send_msg(&mut mcu, &ce);

    // oid 2: trsync
    let mut ct = MsgBuilder::new(cmd::CONFIG_TRSYNC);
    ct.push_u8(2);
    host.send_msg(&mut mcu, &ct);

    // oid 3: heater PC8 (value=1 ON, default=0 OFF on shutdown!)
    let mut ch = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
    ch.push_u8(3);
    ch.push_u8(PC8);
    ch.push_u8(1);
    ch.push_u8(0);
    ch.push_u32(0);
    host.send_msg(&mut mcu, &ch);

    // oid 4: safety enable PA9 (value=0 active, default=1 safe-high on shutdown!)
    let mut csa = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
    csa.push_u8(4);
    csa.push_u8(PA9);
    csa.push_u8(0);
    csa.push_u8(1);
    csa.push_u32(0);
    host.send_msg(&mut mcu, &csa);

    // oid 5: ADC PC4 (ch 14)
    let mut ca = MsgBuilder::new(cmd::CONFIG_ANALOG_IN);
    ca.push_u8(5);
    ca.push_u8(PC4);
    host.send_msg(&mut mcu, &ca);

    // oid 6: ZAlign
    let mut cz = MsgBuilder::new(cmd::CONFIG_Z_ALIGN);
    cz.push_u8(6);
    host.send_msg(&mut mcu, &cz);

    // oid 7: FanCheck (1 fan on PC6 + 4 unused pin/pullup pairs -> FANCHECK_MAX_FANS = 5)
    let mut cf = MsgBuilder::new(cmd::CONFIG_FANCHECK);
    cf.push_u8(7);
    cf.push_u8(1);
    cf.push_u8(PC6);
    cf.push_u8(1);
    for _ in 0..4 {
        cf.push_u8(0);
        cf.push_u8(0);
    }
    host.send_msg(&mut mcu, &cf);

    // oid 8: TmcUart on PC1 (single-wire half-duplex, bit_time = 2_000 ticks)
    let mut ctmc = MsgBuilder::new(cmd::CONFIG_TMCUART);
    ctmc.push_u8(8);
    ctmc.push_u8(PC1);
    ctmc.push_i32(1);
    ctmc.push_u8(PC1);
    ctmc.push_u32(2_000);
    host.send_msg(&mut mcu, &ctmc);

    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0x1234_5678);
    host.send_msg(&mut mcu, &fin);
    let cfg_frames = host.pump_frames(&mut mcu, 120_000, 10);
    assert!(
        KlipperHostSession::find_resp(&cfg_frames, resp::SHUTDOWN).is_none()
            && KlipperHostSession::find_resp(&cfg_frames, resp::IS_SHUTDOWN).is_none(),
        "unexpected shutdown during mcu0 config: {cfg_frames:02x?}"
    );

    // Verify heater PC8 was turned ON and PA9 LOW during configured runtime
    assert!(mcu.soc.gpio_octl(PC8));
    assert!(!mcu.soc.gpio_octl(PA9));

    // 7. Test real `queue_step` both-edge stepgen + `trsync`/`endstop` stop!
    mcu.soc.set_ext_input(PB11, true); // untriggered
    let now = mcu.soc.dwt_cyccnt;
    let mut st = MsgBuilder::new(cmd::TRSYNC_START);
    st.push_u8(2);
    st.push_u32(now.wrapping_add(300_000));
    st.push_u32(100_000);
    st.push_u8(4);
    host.send_msg(&mut mcu, &st);

    let mut sso = MsgBuilder::new(cmd::STEPPER_STOP_ON_TRIGGER);
    sso.push_u8(0);
    sso.push_u8(2);
    host.send_msg(&mut mcu, &sso);

    let mut eh = MsgBuilder::new(cmd::ENDSTOP_HOME);
    eh.push_u8(1);
    eh.push_u32(now.wrapping_add(250_000));
    eh.push_u32(10_000);
    eh.push_u8(2);
    eh.push_u32(25_000);
    eh.push_u8(0); // trigger when PB11 == LOW
    eh.push_u8(2);
    eh.push_u8(1);
    host.send_msg(&mut mcu, &eh);

    let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
    rsc.push_u8(0);
    rsc.push_u32(now.wrapping_add(250_000));
    host.send_msg(&mut mcu, &rsc);

    let mut snd = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
    snd.push_u8(0);
    snd.push_u8(1);
    host.send_msg(&mut mcu, &snd);

    let mut qs = MsgBuilder::new(cmd::QUEUE_STEP);
    qs.push_u8(0);
    qs.push_u32(20_000);
    qs.push_u16(50);
    qs.push_i16(0);
    host.send_msg(&mut mcu, &qs);

    let edges_before = mcu.soc.gpio_total_edges(PB10);
    let step_frames = host.pump_frames(&mut mcu, 120_000, 4);
    assert!(
        KlipperHostSession::find_resp(&step_frames, resp::SHUTDOWN).is_none(),
        "unexpected shutdown during stepgen: {step_frames:02x?}"
    );
    let edges_mid = mcu.soc.gpio_total_edges(PB10);
    assert!(
        edges_mid > edges_before,
        "stepper PB10 must emit real step edges (before={edges_before}, mid={edges_mid})"
    );

    // Trip endstop PB11 LOW and verify trsync stops stepper cleanly!
    mcu.soc.set_ext_input(PB11, false);
    let frames = host.pump_frames(&mut mcu, 80_000, 4);
    assert!(
        KlipperHostSession::find_resp(&frames, resp::TRSYNC_STATE).is_some(),
        "endstop trigger must emit trsync_state"
    );
    let edges_after_stop = mcu.soc.gpio_total_edges(PB10);
    host.pump_frames(&mut mcu, 40_000, 4);
    assert_eq!(
        mcu.soc.gpio_total_edges(PB10),
        edges_after_stop,
        "stepper must emit zero steps after trsync trigger"
    );

    // 8. Test `tmcuart_send` on PC1 against virtual TMC2208!
    let tmc_reply = vec![0x05u8, 0xFF, 0x00, 0x12, 0x34, 0x56, 0x78, 0x9A];
    mcu.soc.tmcuart = Some(VirtualTmcUart::new(PC1, 2_000, tmc_reply.clone()));
    let mut ts = MsgBuilder::new(cmd::TMCUART_SEND);
    ts.push_u8(8);
    ts.push_bytes(&[0x05, 0x00, 0x00, 0x48]);
    ts.push_u8(8);
    host.send_msg(&mut mcu, &ts);
    let frames = host.pump_frames(&mut mcu, 80_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::TMCUART_RESPONSE)
        .expect("tmcuart_response");
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 8);
    assert_eq!(vlq_decode_bytes(f, &mut pos).unwrap(), tmc_reply.as_slice());

    // 9. Test `z_align` 2-pass homing against virtual Z endstops!
    let z_step = k2mcu_core::board::PB6;
    let z_dir = k2mcu_core::board::PB5;
    let z_end = k2mcu_core::board::PA1;
    mcu.soc.z_endstops.push(VirtualZEndstop::new(z_step, z_dir, true, z_end, 4, true));
    let mut za_add = MsgBuilder::new(cmd::CONFIG_Z_ALIGN_ADD);
    za_add.push_u8(6);
    za_add.push_u8(0);
    za_add.push_u8(z_step);
    za_add.push_u8(z_dir);
    za_add.push_u8(1);
    za_add.push_u8(z_end);
    za_add.push_u8(1); // untriggered = HIGH
    host.send_msg(&mut mcu, &za_add);
    let mut za_go = MsgBuilder::new(cmd::QUERY_Z_ALIGN);
    za_go.push_u8(6);
    za_go.push_u8(1);        // enable
    za_go.push_u32(40_000);  // quick_speed (333 us/step)
    za_go.push_u32(60_000);  // slow_speed (500 us/step)
    za_go.push_u32(2);       // rising_dist
    za_go.push_u8(1);        // filter_cnt
    za_go.push_u32(100);     // safe_dist
    host.send_msg(&mut mcu, &za_go);
    let mut saw_z_align_done = false;
    for _ in 0..30 {
        let frames = host.pump_frames(&mut mcu, 30_000, 4);
        if let Some((f, mut pos)) = KlipperHostSession::find_resp(&frames, resp::Z_ALIGN_STATUS) {
            let _oid = vlq_decode_u8(f, &mut pos).unwrap();
            let flag = vlq_decode_i32(f, &mut pos).unwrap();
            if flag == 1 {
                saw_z_align_done = true;
                break;
            }
        }
    }
    assert!(saw_z_align_done, "z_align must complete 2-pass routine with flag=1");

    // 10. Test `fancheck` tachometer RPM on PC6!
    mcu.soc.fan_tachs.push(VirtualFanTach {
        pin: PC6,
        half_period_ticks: 150_000, // 400 Hz square wave -> ~12,000 RPM
    });
    let mut fq = MsgBuilder::new(cmd::QUERY_FANCHECK);
    fq.push_u8(7);
    fq.push_u8(1);
    host.send_msg(&mut mcu, &fq);
    let mut saw_fan_rpm = false;
    for _ in 0..60 {
        let frames = host.pump_frames(&mut mcu, 40_000, 4);
        if let Some((f, mut pos)) = KlipperHostSession::find_resp(&frames, resp::FAN_STATUS) {
            let _oid = vlq_decode_u8(f, &mut pos).unwrap();
            let f0 = vlq_decode_u32(f, &mut pos).unwrap();
            if f0 > 0 {
                saw_fan_rpm = true;
                break;
            }
        }
    }
    assert!(saw_fan_rpm, "fancheck must report non-zero measured RPM");

    // 11. Test HARD ADC out-of-range shutdown cutting heaters (`PC8=LOW`, `PA9=HIGH`)!
    mcu.soc.adc_channels[14] = 50; // Way below min_value = 500 -> thermistor short!
    let now2 = mcu.soc.dwt_cyccnt;
    let mut qa = MsgBuilder::new(cmd::QUERY_ANALOG_IN);
    qa.push_u8(5);
    qa.push_u32(now2.wrapping_add(200_000));
    qa.push_u32(10_000);
    qa.push_u8(2);
    qa.push_u32(40_000);
    qa.push_u16(500);
    qa.push_u16(3800);
    qa.push_u8(1);
    host.send_msg(&mut mcu, &qa);
    let frames = host.pump_frames(&mut mcu, 120_000, 4);
    assert!(
        KlipperHostSession::find_resp(&frames, resp::SHUTDOWN).is_some(),
        "ADC out-of-range must emit real Klipper shutdown frame"
    );
    assert!(!mcu.soc.gpio_octl(PC8), "ADC shutdown MUST cut heater PC8 LOW");
    assert!(mcu.soc.gpio_octl(PA9), "ADC shutdown MUST drive PA9 HIGH");

    // 12. Issue Klipper `reset` -> verify clean `SCB->AIRCR` reset back to `12 KiB` bootloader
    //     and re-probe via `k2busd::dfu::probe_mcu_uart(..., exit_to_app=true)`!
    host.send_msg(&mut mcu, &MsgBuilder::new(cmd::RESET));
    let out = mcu.run_steps(60_000, 10).expect("reset execution");
    assert_eq!(out, StepOutcome::SystemReset);
    assert_eq!(mcu.mode, McuRunMode::Bootloader);

    let probe = probe_mcu_uart(&mut mcu, McuTarget::Mcu0, 100, true).expect("post-reset probe");
    assert_eq!(probe.boot_version_ascii, "mcu0_140_G32-mcu0_022_000");
    assert_eq!(probe.sector_size_bytes, 2048);
    assert!(probe.exited_to_app);
    assert_eq!(mcu.mode, McuRunMode::App);
}

#[test]
fn noz0_dfu_boot_32k_sram_prtouch_cs1237_lis2dw_transparent_usart3_and_hardfault_cutoff() {
    let bin = load_k2mcu_bin(McuTarget::Noz0).expect("build/load k2mcu-noz-gd32f303xb.bin");
    let mut mcu = VirtualGd32Mcu::new(McuTarget::Noz0, McuRunMode::Bootloader);

    // 1. Verify bootloader rejects XMODEM CRC on `noz0` (requires CRC-16/BUYPASS)!
    let mut bad_bin = bin.clone();
    {
        let mut masked = bad_bin.clone();
        masked[0x20C..0x212].fill(0);
        let wrong_crc = crc16_xmodem(&masked);
        bad_bin[0x20C..0x20E].copy_from_slice(&wrong_crc.to_le_bytes());
    }
    mcu.write_all(&[0x75]).unwrap();
    let mut ack = [0u8; 8];
    let _ = mcu.read_some(&mut ack, 100).unwrap();
    mcu.write_all(&[0x01, 0xFE]).unwrap();
    let _ = mcu.read_some(&mut ack, 100).unwrap();
    let len_le = (bad_bin.len() as u32).to_le_bytes();
    let mut len_pkt = [0u8; 5];
    len_pkt[..4].copy_from_slice(&len_le);
    len_pkt[4] = k2busd::dfu::ones_comp_sum(&len_le);
    mcu.write_all(&len_pkt).unwrap();
    let _ = mcu.read_some(&mut ack, 100).unwrap();
    for chunk in bad_bin.chunks(2048) {
        let mut pkt = chunk.to_vec();
        pkt.push(k2busd::dfu::ones_comp_sum(chunk));
        mcu.write_all(&pkt).unwrap();
        let _ = mcu.read_some(&mut ack, 100).unwrap();
    }
    assert!(
        mcu.last_crc_rejected,
        "noz0 bootloader must reject XMODEM CRC (requires CRC-16/BUYPASS)"
    );
    mcu.enter_bootloader();

    // 2. Flash real cross-compiled `k2mcu-noz-gd32f303xb.bin` via `k2busd::dfu::flash_mcu_uart`!
    let opts = McuFlashOpts {
        target: McuTarget::Noz0,
        wait_boot_ms: 100,
        allow_stock_rollback: false,
        enter_boot: false,
        dry_run: false,
    };
    let report = flash_mcu_uart(&mut mcu, &bin, &opts).expect("flash_mcu_uart noz0");
    assert!(report.ok && report.app_started);
    assert_eq!(report.sector_size_bytes, 2048);

    // 3. Boot real `noz0` binary in strict `32 KiB` SRAM and verify INITIAL_PINS + `identify`!
    let mut host = KlipperHostSession::new();
    let boot_frames = host.pump_frames(&mut mcu, 60_000, 10);
    assert!(mcu.soc.pll_120mhz_locked());
    assert!(mcu.soc.apb2_120mhz_and_adc_10mhz());
    assert!(mcu.soc.irc8m_and_pmu_gated_off());
    assert_eq!(
        mcu.soc.rcu_apb2en & (1 << 5),
        0,
        "48-pin GD32F303CBT6 noz0 must keep unused GPIOD clock gated off"
    );
    assert!(mcu.soc.pmu_high_drive_active());
    assert!(mcu.soc.swj_jtag_disabled_swd_enabled());
    assert!(mcu.soc.dwt_cyccnt_active());
    for p in NOZZLE_INITIAL_PINS {
        assert_eq!(
            mcu.soc.gpio_octl(p.pin),
            p.high,
            "noz0 INITIAL_PINS pin {} mismatch",
            p.pin
        );
    }
    assert!(!mcu.soc.gpio_octl(PB1));
    assert!(!mcu.soc.gpio_octl(PB3));
    assert!(!mcu.soc.gpio_octl(PB6));
    assert!(!mcu.soc.gpio_octl(PB8));
    assert!(!mcu.soc.gpio_octl(PB15));
    assert!(KlipperHostSession::find_resp(&boot_frames, resp::STARTING).is_some());

    // Fetch full `nozzle_mcu` zlib dictionary
    let mut dict_zlib = Vec::new();
    loop {
        let mut req = MsgBuilder::new(cmd::IDENTIFY);
        req.push_u32(dict_zlib.len() as u32);
        req.push_u8(40);
        host.send_msg(&mut mcu, &req);
        let frames = host.pump_frames(&mut mcu, 35_000, 10);
        let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::IDENTIFY_RESPONSE)
            .expect("identify_response");
        let off = vlq_decode_u32(f, &mut pos).unwrap();
        let chunk = vlq_decode_bytes(f, &mut pos).unwrap();
        assert_eq!(off as usize, dict_zlib.len());
        if chunk.is_empty() {
            break;
        }
        dict_zlib.extend_from_slice(chunk);
    }
    assert_eq!(dict_zlib.as_slice(), NOZZLE_IDENTIFY_ZLIB);

    // Verify `move_count == 1664`
    host.send_msg(&mut mcu, &MsgBuilder::new(cmd::GET_CONFIG));
    let frames = host.pump_frames(&mut mcu, 25_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::CONFIG).expect("config");
    let _ = vlq_decode_u8(f, &mut pos).unwrap();
    let _ = vlq_decode_u32(f, &mut pos).unwrap();
    let _ = vlq_decode_u8(f, &mut pos).unwrap();
    assert_eq!(vlq_decode_u16(f, &mut pos).unwrap(), 1664);

    // 4. Configure `nozzle_mcu` peripherals:
    //    oid 0: hotend heater PB8 (value=1, default=0)
    //    oid 1: SPI (PA4 CS) + software SPI (PA6 MISO, PA7 MOSI, PA5 SCLK, mode=3)
    //    oid 2: LIS2DW attached to oid 1
    //    oid 3: transparent USART3 bridge (`022` extruder)
    //    oid 4: prtouch_pres (`PA15` swap, `PB13/PB14` CS1237)
    let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    alloc.push_u8(8);
    host.send_msg(&mut mcu, &alloc);

    let mut ch = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
    ch.push_u8(0);
    ch.push_u8(PB8);
    ch.push_u8(1);
    ch.push_u8(0);
    ch.push_u32(0);
    host.send_msg(&mut mcu, &ch);

    let mut cspi = MsgBuilder::new(cmd::CONFIG_SPI);
    cspi.push_u8(1);
    cspi.push_u8(PA4);
    cspi.push_u8(0);
    host.send_msg(&mut mcu, &cspi);

    let mut ssw = MsgBuilder::new(cmd::SPI_SET_SOFTWARE_BUS);
    ssw.push_u8(1);
    ssw.push_u8(PA6);
    ssw.push_u8(PA7);
    ssw.push_u8(PA5);
    ssw.push_u8(3);
    ssw.push_u32(5_000_000);
    host.send_msg(&mut mcu, &ssw);

    let mut clis = MsgBuilder::new(cmd::CONFIG_LIS2DW);
    clis.push_u8(2);
    clis.push_u8(1);
    host.send_msg(&mut mcu, &clis);

    let mut ctr = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
    ctr.push_u8(3);
    host.send_msg(&mut mcu, &ctr);

    let mut cpr = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
    cpr.push_u8(4);
    cpr.push_u8(0); // channel idx 0
    cpr.push_u8(PA15);
    cpr.push_u8(PB13);
    cpr.push_u8(PB14);
    host.send_msg(&mut mcu, &cpr);

    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0xABCD_EF01);
    host.send_msg(&mut mcu, &fin);
    host.pump_frames(&mut mcu, 90_000, 10);

    // 5. Verify LIS2DW `WHO_AM_I == 0x44` over real bit-banged ARM SPI!
    mcu.soc.lis2dw = Some(VirtualLis2dw::new(PA4, PA5, PA6, PA7));
    let mut xfer = MsgBuilder::new(cmd::SPI_TRANSFER);
    xfer.push_u8(1);
    xfer.push_bytes(&[0x8F, 0x00]); // Read reg 0x0F (WHO_AM_I)
    host.send_msg(&mut mcu, &xfer);
    let frames = host.pump_frames(&mut mcu, 60_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::SPI_TRANSFER_RESPONSE)
        .unwrap_or_else(|| panic!("missing spi resp! frames={frames:02x?} pc=0x{:08x} rx_buf={:02x?}", mcu.cpu.pc(), host.rx_buf));
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 1);
    let rdata = vlq_decode_bytes(f, &mut pos).unwrap();
    assert_eq!(rdata, &[0xFF, 0x44], "LIS2DW WHO_AM_I must be 0x44");
    assert!(
        mcu.soc.spi0_transfers >= 2,
        "PA5/PA6/PA7 SPI must auto-promote to hardware SPI0 peripheral (transfers={})",
        mcu.soc.spi0_transfers
    );

    // 6. Verify `transparent_send` over real GD32F303 `USART3` (`PB10/PB11`)!
    //    Send RS485 `022` version probe (`0xF7 0x85 0x03 0x00 0x0F ...`) and inject reply!
    let tx_022 = [0xF7u8, 0x85, 0x03, 0x00, 0x0F, 0x1A];
    let rx_022 = [0xF7u8, 0x85, 0x05, 0x00, 0x0F, b'O', b'K', 0x00];
    let mut tr = MsgBuilder::new(cmd::TRANSPARENT_SEND);
    tr.push_u8(3);
    tr.push_bytes(&tx_022);
    tr.push_u32(100); // 100 ms timeout
    host.send_msg(&mut mcu, &tr);
    host.pump_frames(&mut mcu, 80_000, 20);
    let sent_usart3: Vec<u8> = mcu.soc.aux_tx.drain(..).collect();
    assert_eq!(sent_usart3, tx_022, "USART3 must transmit exact transparent bytes");

    // Inject `022` reply bytes into USART3 RX -> verify `transparent_response`!
    mcu.soc.aux_rx.extend(rx_022);
    let frames = host.pump_frames(&mut mcu, 90_000, 20);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::TRANSPARENT_RESPONSE)
        .expect("transparent_response");
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 3);
    assert_eq!(vlq_decode_bytes(f, &mut pos).unwrap(), &rx_022);
    assert!(
        mcu.soc.usart3_irqs > 0,
        "noz0 transparent bridge must run interrupt-driven via USART3 IRQ 39"
    );

    // 7. Verify `prtouch_pres` CS1237 config write/readback + `lmt_dead` + `PA15` LOW trigger!
    let mut cs_samples = vec![10_000i32; 72];
    for k in 0..32 {
        cs_samples.push(10_000 + (k + 1) * 800); // Strong nozzle bed contact ramp!
    }
    mcu.soc.cs1237 = Some(VirtualCs1237::new(PB13, PB14, cs_samples));
    let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
    sp.push_u8(4);
    sp.push_u8(0x3C);    // cfg_regs
    sp.push_u32(20_000); // acq_tick
    sp.push_u8(0);       // ned_tftr
    sp.push_u8(0);       // ned_hftr
    sp.push_u8(0);       // ned_lftr
    sp.push_i32(2_000);  // min_hold
    sp.push_i32(50_000); // max_hold
    sp.push_i32(5_000);  // add_hold
    sp.push_u32(72);     // lmt_dead (samples)
    host.send_msg(&mut mcu, &sp);

    let mut triggered = false;
    for _ in 0..120 {
        host.pump_frames(&mut mcu, 25_000, 20);
        if !mcu.soc.gpio_octl(PA15) {
            triggered = true;
            break;
        }
    }
    assert_eq!(
        mcu.soc.cs1237.as_ref().unwrap().cfg_reg,
        0x3C,
        "CS1237 config register must be programmed to 0x3C"
    );
    assert!(triggered, "prtouch_pres must assert PA15 LOW on nozzle bed contact");

    let mut rp = MsgBuilder::new(cmd::READ_PRTOUCH_PRES);
    rp.push_u8(4);
    rp.push_u8(0);
    rp.push_u8(0);
    rp.push_u8(0);
    rp.push_u8(4);
    host.send_msg(&mut mcu, &rp);
    let frames = host.pump_frames(&mut mcu, 60_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::RESAULT_PRTOUCH_PRES)
        .expect("result_prtouch_pres");
    assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 4);
    let tri_chxs = vlq_decode_u8(f, &mut pos).unwrap();
    let _buf_len = vlq_decode_u8(f, &mut pos).unwrap();
    let _ch = vlq_decode_u8(f, &mut pos).unwrap();
    let _idx = vlq_decode_u8(f, &mut pos).unwrap();
    let sent = vlq_decode_u8(f, &mut pos).unwrap();
    let tbytes = vlq_decode_bytes(f, &mut pos).unwrap();
    let dbytes = vlq_decode_bytes(f, &mut pos).unwrap();
    assert_ne!(tri_chxs, 0, "tri_chxs must record triggered channel bitmask");
    assert_eq!(sent, 4);
    assert!(!tbytes.is_empty() && !dbytes.is_empty(), "delta-zip buffers must be populated");

    // 8. Inject HardFault (Exception 3) while hotend heater PB8 is ON ->
    //    verify `_k2mcu_fault_trap` cuts PB8 LOW, drives PB2 HIGH, and resets into bootloader!
    assert!(mcu.soc.gpio_octl(PB8), "hotend heater PB8 should be ON before HardFault");
    mcu.cpu.enter_exception(3, &mut mcu.soc).expect("inject HardFault");
    let out = mcu.run_steps(20_000, 10).expect("HardFault trap execution");
    assert_eq!(out, StepOutcome::SystemReset);
    assert!(!mcu.soc.gpio_octl(PB8), "HardFault trap MUST cut hotend heater PB8 LOW");
    assert!(mcu.soc.gpio_octl(PB2), "HardFault trap MUST force PB2 safe-high");
    assert_eq!(mcu.mode, McuRunMode::Bootloader);
}

#[test]
fn noz0_arm_transparent_usart3_bridges_live_riscv_k2foc_022_extruder() {
    // 1. Boot REAL cross-compiled ARM Cortex-M4 `k2mcu-noz-gd32f303xb.bin` in `gd32_emu`.
    let noz_bin = load_k2mcu_bin(McuTarget::Noz0).expect("load k2mcu-noz-gd32f303xb.bin");
    let mut noz = VirtualGd32Mcu::new(McuTarget::Noz0, McuRunMode::Bootloader);
    noz.boot_app_bin(&noz_bin).expect("boot ARM noz0 binary");
    let mut host = KlipperHostSession::new();
    let _ = host.pump_frames(&mut noz, 60_000, 10);

    // Configure `transparent` bridge (`oid = 0`) on `nozzle_mcu` (`USART3` `PB10`/`PB11`).
    let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    alloc.push_u8(2);
    host.send_msg(&mut noz, &alloc);
    let mut ctr = MsgBuilder::new(cmd::CONFIG_TRANSPARENT);
    ctr.push_u8(0);
    host.send_msg(&mut noz, &ctr);
    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0x0220_0220);
    host.send_msg(&mut noz, &fin);
    host.pump_frames(&mut noz, 60_000, 10);

    // 2. Boot REAL cross-compiled RISC-V RV32IMAFC `k2foc-022-extruder.bin` in `ch32_emu`.
    let foc_022_bin = load_k2foc_bin(FocVariant::Extruder022).expect("load k2foc-022-extruder.bin");
    let uuid = [0x4B, 0x32, 0x50, 0x0E, 0x22, 0x22, 0x22, 0x22];
    let (id_page, cal_page) = build_factory_flash_pages(FocVariant::Extruder022, 223.69, uuid);
    let mut motor = VirtualCh32Motor::new(
        FocVariant::Extruder022,
        PlantConfig::extruder_022(223.69),
        [0xAAAA_BBBB, 0xCCCC_DDDD, 0xEEEE_0022],
        id_page,
        cal_page,
        0x81,
    );
    motor.flash_app_preloaded(&foc_022_bin);
    motor.start_app().expect("boot RISC-V k2foc-022-extruder.bin");
    motor.step_app_ticks(260, 1_500);

    // Wake `022` RS485 listener via `0xFE 0x0E 0x01` routed through ARM `nozzle_mcu` `USART3`!
    let wake_frame = build_frame(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01]).unwrap();
    let mut tr_wake = MsgBuilder::new(cmd::TRANSPARENT_SEND);
    tr_wake.push_u8(0);
    tr_wake.push_bytes(&wake_frame);
    tr_wake.push_u32(10); // short 10 ms timeout (broadcast wake has no reply)
    host.send_msg(&mut noz, &tr_wake);
    host.pump_frames(&mut noz, 80_000, 20);
    let tx_wake: Vec<u8> = noz.soc.aux_tx.drain(..).collect();
    assert_eq!(tx_wake, wake_frame, "ARM USART3 must transmit exact wake frame");
    motor.cpu.waiting_for_irq = false;
    motor.soc.push_rs485_rx_bytes(&tx_wake);
    motor.step_app_ticks_with_idle_limit(36, 10_000, 2_500);
    // Advance ARM past the 10 ms wake timeout so transparent returns to Idle.
    for _ in 0..20 {
        let frames = host.pump_frames(&mut noz, 30_000, 10);
        if KlipperHostSession::find_resp(&frames, resp::TRANSPARENT_RESPONSE).is_some() {
            break;
        }
    }

    // 3. Send RS485 `FUNC_VERSION` (`0x0F`) via ARM `nozzle_mcu` `transparent_send` ->
    //    `USART3` -> RISC-V `k2foc-022-extruder.bin` -> `USART3` RX -> `transparent_response`!
    let ver_req = build_frame(0x81, &[0x00, FUNC_VERSION]).unwrap();
    let mut tr_ver = MsgBuilder::new(cmd::TRANSPARENT_SEND);
    tr_ver.push_u8(0);
    tr_ver.push_bytes(&ver_req);
    tr_ver.push_u32(100);
    host.send_msg(&mut noz, &tr_ver);
    host.pump_frames(&mut noz, 80_000, 20);
    let tx_ver: Vec<u8> = noz.soc.aux_tx.drain(..).collect();
    assert_eq!(tx_ver, ver_req, "ARM USART3 must emit exact 0x0F version frame");

    // Execute RISC-V `k2foc-022-extruder.bin` on those bytes and feed its real reply into ARM USART3!
    motor.reset_input().unwrap();
    motor.cpu.waiting_for_irq = false;
    motor.soc.push_rs485_rx_bytes(&tx_ver);
    motor.step_app_ticks_with_idle_limit(36, 10_000, 2_500);
    let mut foc_reply = [0u8; 64];
    let n = motor
        .read_some(&mut foc_reply, 200)
        .expect("read RISC-V 022 version reply");
    assert!(n >= 8, "RISC-V k2foc-022 must transmit valid 0xF7 version reply (got {n} B)");
    noz.soc.aux_rx.extend(&foc_reply[..n]);

    // Pump ARM `nozzle_mcu` until it emits `transparent_response` carrying the RISC-V reply!
    let mut bridged = None;
    for _ in 0..10 {
        let frames = host.pump_frames(&mut noz, 60_000, 20);
        if let Some((f, mut pos)) =
            KlipperHostSession::find_resp(&frames, resp::TRANSPARENT_RESPONSE)
        {
            assert_eq!(vlq_decode_u8(f, &mut pos).unwrap(), 0);
            bridged = Some(vlq_decode_bytes(f, &mut pos).unwrap().to_vec());
            break;
        }
    }
    let bridged = bridged.expect("ARM nozzle_mcu must return transparent_response from RISC-V 022");
    let parsed = parse_frame(&bridged).expect("parse bridged 0xF7 RS485 frame");
    assert_eq!(parsed.addr, 0x81);
    assert_eq!(parsed.func, FUNC_VERSION);
    let ver_str = String::from_utf8_lossy(&parsed.payload)
        .trim_end_matches('\0')
        .to_string();
    assert_eq!(
        ver_str, "k2foc_03_022",
        "ARM k2mcu-fw <-> RISC-V k2foc-fw end-to-end version bridge must return k2foc_03_022"
    );
}

#[test]
fn mcu0_enter_boot_klipper_warm_reflash_and_iwdg_watchdog_dfu_recovery() {
    let bin = load_k2mcu_bin(McuTarget::Mcu0).expect("load k2mcu-main-gd32f303xe.bin");
    let mut mcu = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    mcu.boot_app_bin(&bin).expect("boot live mcu0");

    // Advance live Klipper session past seq=0 (5 commands -> live receive_seq == 5)
    let mut host = KlipperHostSession::new();
    let _ = host.pump_frames(&mut mcu, 60_000, 10);
    for _ in 0..5 {
        host.send_msg(&mut mcu, &MsgBuilder::new(cmd::GET_CLOCK));
        let _ = host.pump_frames(&mut mcu, 25_000, 10);
    }
    assert_eq!(host.seq, 5);
    assert_eq!(mcu.mode, McuRunMode::App);

    // 1. Warm reflash directly from live Klipper app via `enter_boot: true` on the SAME descriptor!
    let opts = McuFlashOpts {
        target: McuTarget::Mcu0,
        wait_boot_ms: 100,
        allow_stock_rollback: false,
        enter_boot: true,
        dry_run: false,
    };
    let report = flash_mcu_uart(&mut mcu, &bin, &opts).expect("warm enter_boot flash_mcu_uart");
    assert!(report.ok && report.app_started);
    assert_eq!(mcu.uart_baud, 115_200, "enter_boot must switch descriptor to 115,200 DFU baud");
    assert_eq!(mcu.boot_jump_count, 2, "must have booted cleanly a second time after warm reflash");
    assert_eq!(mcu.mode, McuRunMode::App);

    // Boot newly flashed ARM image and verify `DEBUG_READ 0x4002_1024` reports `SWRSTF` (0x1000_0000)!
    let mut host2 = KlipperHostSession::new();
    let _ = host2.pump_frames(&mut mcu, 60_000, 10);
    let mut dr = MsgBuilder::new(cmd::DEBUG_READ);
    dr.push_u8(2);
    dr.push_u32(0x4002_1024);
    host2.send_msg(&mut mcu, &dr);
    let frames = host2.pump_frames(&mut mcu, 25_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::DEBUG_RESULT).expect("debug_result");
    let rstsck = vlq_decode_u32(f, &mut pos).unwrap();
    assert_ne!(
        rstsck & 0x1000_0000,
        0,
        "RCU_RSTSCK must record SWRSTF (0x1000_0000) after warm Klipper reset, got 0x{rstsck:08x}"
    );

    // 2. Simulate CPU hang (disable timer wakeups / skip watchdog feeds for > 500 ms) -> real IWDG auto-reset into bootloader!
    assert!(mcu.soc.iwdg_armed, "500 ms hardware IWDG must be armed");
    mcu.cpu.in_wfi = true;
    mcu.cpu.primask = 1; // Stuck with IRQs masked so main loop cannot feed IWDG
    mcu.soc.systick_ctrl &= !2;
    mcu.soc.systick_pending = false;
    mcu.soc.timer1_dmainten = 0;
    let out = mcu.run_steps(650, 100_000).expect("IWDG timeout step");
    assert_eq!(out, StepOutcome::SystemReset);
    assert!(mcu.soc.iwdg_reset_triggered, "IWDG must fire after 500 ms without feed");
    assert_eq!(mcu.mode, McuRunMode::Bootloader, "IWDG reset must land cleanly in 12 KiB bootloader");

    // Recover via `probe_mcu_uart(..., exit_to_app = true)` and verify `FWDGTRSTF` (0x2000_0000)!
    let probe = probe_mcu_uart(&mut mcu, McuTarget::Mcu0, 100, true).expect("post-IWDG DFU recovery");
    assert!(probe.exited_to_app && mcu.mode == McuRunMode::App);
    let mut host3 = KlipperHostSession::new();
    let _ = host3.pump_frames(&mut mcu, 60_000, 10);
    host3.send_msg(&mut mcu, &dr);
    let frames = host3.pump_frames(&mut mcu, 25_000, 10);
    let (f, mut pos) = KlipperHostSession::find_resp(&frames, resp::DEBUG_RESULT).expect("post-IWDG debug_result");
    let rstsck2 = vlq_decode_u32(f, &mut pos).unwrap();
    assert_ne!(
        rstsck2 & 0x2000_0000,
        0,
        "RCU_RSTSCK must record FWDGTRSTF (0x2000_0000) after IWDG reset, got 0x{rstsck2:08x}"
    );
}

#[test]
fn mcu0_and_noz0_mid_flash_corruption_stays_in_bootloader_and_recovers() {
    for target in [McuTarget::Mcu0, McuTarget::Noz0] {
        let bin = load_k2mcu_bin(target).expect("load k2mcu binary");
        let mut mcu = VirtualGd32Mcu::new(target, McuRunMode::Bootloader);

        // (a) Mid-flash bad sector 1's-complement checksum -> bootloader NAKs (0x1F 0xE0) and stays in bootloader!
        mcu.write_all(&[0x75]).unwrap();
        let mut rx = [0u8; 8];
        assert_eq!(mcu.read_some(&mut rx, 100).unwrap(), 1);
        mcu.write_all(&[0x01, 0xFE]).unwrap();
        let _ = mcu.read_some(&mut rx, 100).unwrap();
        let len_le = (bin.len() as u32).to_le_bytes();
        let len_pkt = [len_le[0], len_le[1], len_le[2], len_le[3], k2busd::dfu::ones_comp_sum(&len_le)];
        mcu.write_all(&len_pkt).unwrap();
        let _ = mcu.read_some(&mut rx, 100).unwrap();

        let first_chunk = &bin[..2048.min(bin.len())];
        let mut bad_pkt = first_chunk.to_vec();
        bad_pkt.push(k2busd::dfu::ones_comp_sum(first_chunk).wrapping_add(1)); // corrupt checksum!
        mcu.write_all(&bad_pkt).unwrap();
        let n = mcu.read_some(&mut rx, 100).unwrap();
        assert_eq!(&rx[..n], &[0x1F, 0xE0], "{target:?} must NAK corrupted mid-flash sector");
        assert_eq!(mcu.mode, McuRunMode::Bootloader);

        // (b) Valid per-sector checksums but 1-bit payload flip -> final CRC-16 rejects and refuses commit!
        mcu.enter_bootloader();
        let mut flipped = bin.clone();
        let flip_idx = flipped.len() - 17;
        flipped[flip_idx] ^= 0x01;
        mcu.write_all(&[0x75]).unwrap();
        let _ = mcu.read_some(&mut rx, 100).unwrap();
        mcu.write_all(&[0x01, 0xFE]).unwrap();
        let _ = mcu.read_some(&mut rx, 100).unwrap();
        mcu.write_all(&len_pkt).unwrap();
        let _ = mcu.read_some(&mut rx, 100).unwrap();
        let mut last_ack = Vec::new();
        for chunk in flipped.chunks(2048) {
            let mut pkt = chunk.to_vec();
            pkt.push(k2busd::dfu::ones_comp_sum(chunk));
            mcu.write_all(&pkt).unwrap();
            let k = mcu.read_some(&mut rx, 100).unwrap();
            last_ack = rx[..k].to_vec();
        }
        assert_eq!(last_ack, vec![0x1F, 0xE0], "{target:?} final CRC-16 must reject 1-bit flip");
        assert!(mcu.last_crc_rejected);
        assert_eq!(mcu.mode, McuRunMode::Bootloader);

        // (c) Clean retry via real `flash_mcu_uart` succeeds and boots real ARM firmware!
        let opts = McuFlashOpts {
            target,
            wait_boot_ms: 100,
            allow_stock_rollback: false,
            enter_boot: false,
            dry_run: false,
        };
        let rep = flash_mcu_uart(&mut mcu, &bin, &opts).expect("clean retry flash_mcu_uart");
        assert!(rep.ok && rep.app_started);
        assert_eq!(mcu.mode, McuRunMode::App);
        let mut host = KlipperHostSession::new();
        let frames = host.pump_frames(&mut mcu, 60_000, 10);
        assert!(KlipperHostSession::find_resp(&frames, resp::STARTING).is_some());
    }
}

#[test]
fn mcu0_high_speed_corexy_fast_path_and_stepper_too_far_in_past_diag() {
    let bin = load_k2mcu_bin(McuTarget::Mcu0).expect("load k2mcu-main-gd32f303xe.bin");
    let mut mcu = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    mcu.boot_app_bin(&bin).expect("boot mcu0");
    let mut host = KlipperHostSession::new();
    let _ = host.pump_frames(&mut mcu, 60_000, 10);

    // Configure 2 CoreXY steppers in exact K2 Plus 2-edge mode (`invert_step=1`, `step_pulse_ticks=240`)
    // plus bed heater PC8 ON (so we verify StepperTooFarInPast cuts PC8!).
    let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    alloc.push_u8(4);
    host.send_msg(&mut mcu, &alloc);

    for (oid, step_pin, dir_pin) in [(0u8, PB8, PB7), (1u8, PB10, PB9)] {
        let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs.push_u8(oid);
        cs.push_u8(step_pin);
        cs.push_u8(dir_pin);
        cs.push_i32(1);
        cs.push_u32(240);
        host.send_msg(&mut mcu, &cs);
    }
    let mut ch = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
    ch.push_u8(2);
    ch.push_u8(PC8);
    ch.push_u8(1);
    ch.push_u8(0);
    ch.push_u32(0);
    host.send_msg(&mut mcu, &ch);

    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0xC04E_0001);
    host.send_msg(&mut mcu, &fin);
    host.pump_frames(&mut mcu, 90_000, 10);
    assert!(mcu.soc.gpio_octl(PC8), "PC8 ON before burst");

    // 1. High-speed simultaneous CoreXY burst: 40 steps @ 12,000 ticks (10 kHz) on BOTH X & Y!
    let base_clk = mcu.soc.dwt_cyccnt.wrapping_add(400_000);
    for oid in [0u8, 1u8] {
        let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
        rsc.push_u8(oid);
        rsc.push_u32(base_clk);
        host.send_msg(&mut mcu, &rsc);
        let mut sd = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        sd.push_u8(oid);
        sd.push_u8(1);
        host.send_msg(&mut mcu, &sd);
        let mut qs = MsgBuilder::new(cmd::QUEUE_STEP);
        qs.push_u8(oid);
        qs.push_u32(12_000);
        qs.push_u16(40);
        qs.push_i16(0);
        host.send_msg(&mut mcu, &qs);
    }

    let x0 = mcu.soc.gpio_total_edges(PB8);
    let y0 = mcu.soc.gpio_total_edges(PB10);
    let frames = host.pump_frames(&mut mcu, 350_000, 4);
    assert!(
        KlipperHostSession::find_resp(&frames, resp::SHUTDOWN).is_none(),
        "10 kHz simultaneous CoreXY burst must not fault: {frames:02x?}"
    );
    assert_eq!(mcu.soc.gpio_total_edges(PB8) - x0, 80, "40 2-edge steps == 80 edges on PB8");
    assert_eq!(mcu.soc.gpio_total_edges(PB10) - y0, 80, "40 2-edge steps == 80 edges on PB10");

    // 2. Queue 2 back-to-back moves in the near future on stepper 1 (oid=1), let the ARM MCU
    //    parse both into its MovePool, then advance DWT->CYCCNT +6.7 ms (> 1 ms STEPPER_TOO_FAR_IN_PAST)
    //    so the move 1 -> move 2 transition triggers `StepperTooFarInPast` (reason 28), cuts PC8 LOW,
    //    and populates `last_stepper_diag` (`0xE000_ED30..3C`)!
    let future_clk = mcu.soc.dwt_cyccnt.wrapping_add(400_000);
    let mut rsc_p = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
    rsc_p.push_u8(1);
    rsc_p.push_u32(future_clk);
    host.send_msg(&mut mcu, &rsc_p);
    let mut q1 = MsgBuilder::new(cmd::QUEUE_STEP);
    q1.push_u8(1);
    q1.push_u32(20_000);
    q1.push_u16(1);
    q1.push_i16(0);
    host.send_msg(&mut mcu, &q1);
    let mut q2 = MsgBuilder::new(cmd::QUEUE_STEP);
    q2.push_u8(1);
    q2.push_u32(10_000);
    q2.push_u16(1);
    q2.push_i16(0);
    host.send_msg(&mut mcu, &q2);
    // Parse all 3 commands while still before `future_clk` (40,000 * 4 = 160,000 < 400,000 ticks)
    let _ = host.pump_frames(&mut mcu, 40_000, 4);
    // Jump clock +6.7 ms past `future_clk` -> move 1 -> move 2 transition faults with StepperTooFarInPast!
    mcu.soc.dwt_cyccnt = future_clk.wrapping_add(800_000);
    mcu.soc.systick_pending = true;

    let frames = host.pump_frames(&mut mcu, 120_000, 4);
    let (sf, mut spos) = KlipperHostSession::find_resp(&frames, resp::SHUTDOWN)
        .expect("deliberate -5 ms move must emit Klipper SHUTDOWN");
    let _sclk = vlq_decode_u32(sf, &mut spos).unwrap();
    let reason = vlq_decode_u16(sf, &mut spos).unwrap();
    assert_eq!(reason, 28, "ShutdownReason::StepperTooFarInPast == 28");
    assert!(!mcu.soc.gpio_octl(PC8), "StepperTooFarInPast shutdown MUST cut heater PC8 LOW");

    // Read all 4 diagnostic words while in shutdown!
    let mut diag = [0u32; 4];
    for (i, addr) in [0xE000_ED30u32, 0xE000_ED34, 0xE000_ED38, 0xE000_ED3C]
        .iter()
        .enumerate()
    {
        let mut dr = MsgBuilder::new(cmd::DEBUG_READ);
        dr.push_u8(2);
        dr.push_u32(*addr);
        host.send_msg(&mut mcu, &dr);
        let dframes = host.pump_frames(&mut mcu, 30_000, 10);
        let (df, mut dpos) = KlipperHostSession::find_resp(&dframes, resp::DEBUG_RESULT)
            .expect("DEBUG_READ must succeed while in shutdown");
        diag[i] = vlq_decode_u32(df, &mut dpos).unwrap();
    }
    assert_eq!(diag[0] & 0xFFFF, 1, "last_stepper_diag stepper_idx must be 1");
    assert_eq!((diag[0] >> 16) & 0xFFFF, 2, "remaining_count on 2-edge 1-step move == 2");
    assert!(
        (diag[3] as i32) < -120_000,
        "last_stepper_diag diff must be < -1 ms (-120,000), got {}",
        diag[3] as i32
    );
}

#[test]
fn dual_arm_cross_board_prtouch_pa15_to_pc7_hardware_stop_simulation() {
    // Boot BOTH real cross-compiled ARM Cortex-M4 binaries (`mcu0` + `noz0`) simultaneously
    // and physically couple `noz0:PA15` -> `mcu0:PC7` (exact K2 Plus PRTouch bed-probe wiring)!
    let main_bin = load_k2mcu_bin(McuTarget::Mcu0).expect("load mcu0 bin");
    let noz_bin = load_k2mcu_bin(McuTarget::Noz0).expect("load noz0 bin");
    let mut main = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    let mut noz = VirtualGd32Mcu::new(McuTarget::Noz0, McuRunMode::Bootloader);
    main.boot_app_bin(&main_bin).expect("boot mcu0");
    noz.boot_app_bin(&noz_bin).expect("boot noz0");

    let mut mh = KlipperHostSession::new();
    let mut nh = KlipperHostSession::new();
    let _ = mh.pump_frames(&mut main, 60_000, 10);
    let _ = nh.pump_frames(&mut noz, 60_000, 10);

    // Configure `mcu0`: oid 0 = Z stepper (PB6/PB5, both_edge), oid 1 = trsync,
    // oid 2 = endstop on PC7 (trigger LOW), oid 3 = prtouch_step watching Z + PC7!
    let mut ma = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    ma.push_u8(6);
    mh.send_msg(&mut main, &ma);
    let mut cs_z = MsgBuilder::new(cmd::CONFIG_STEPPER);
    cs_z.push_u8(0);
    cs_z.push_u8(PB6);
    cs_z.push_u8(PB5);
    cs_z.push_i32(-1);
    cs_z.push_u32(0);
    mh.send_msg(&mut main, &cs_z);
    let mut ct = MsgBuilder::new(cmd::CONFIG_TRSYNC);
    ct.push_u8(1);
    mh.send_msg(&mut main, &ct);
    let mut ce = MsgBuilder::new(cmd::CONFIG_ENDSTOP);
    ce.push_u8(2);
    ce.push_u8(PC7);
    ce.push_i32(1);
    mh.send_msg(&mut main, &ce);
    let mut cps = MsgBuilder::new(cmd::CONFIG_PRTOUCH_STEP);
    cps.push_u8(3);
    cps.push_u32(0);
    cps.push_u32(0);
    cps.push_u32(0);
    cps.push_u32(PC7 as u32);
    mh.send_msg(&mut main, &cps);
    let mut mfin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    mfin.push_u32(0x1111_2222);
    mh.send_msg(&mut main, &mfin);
    mh.pump_frames(&mut main, 90_000, 10);

    // Configure `noz0`: oid 0 = prtouch_pres driving `PA15` from `CS1237` (`PB13`/`PB14`)
    let mut na = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    na.push_u8(4);
    nh.send_msg(&mut noz, &na);
    let mut cpp = MsgBuilder::new(cmd::CONFIG_PRTOUCH_PRES);
    cpp.push_u8(0);
    cpp.push_u8(0);
    cpp.push_u8(PA15);
    cpp.push_u8(PB13);
    cpp.push_u8(PB14);
    nh.send_msg(&mut noz, &cpp);
    let mut nfin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    nfin.push_u32(0x3333_4444);
    nh.send_msg(&mut noz, &nfin);
    nh.pump_frames(&mut noz, 90_000, 10);

    // Prime CS1237 with baseline noise followed by realistic nozzle-bed contact ramp
    let mut cs_samples = vec![50_000i32; 68];
    for k in 0..40 {
        cs_samples.push(50_000 + (k + 1) * 700);
    }
    noz.soc.cs1237 = Some(VirtualCs1237::new(PB13, PB14, cs_samples));

    // Start `prtouch_pres` on `noz0` (drives PA15 HIGH initially, then pulls LOW on contact!)
    let mut sp = MsgBuilder::new(cmd::START_PRTOUCH_PRES);
    sp.push_u8(0);
    sp.push_u8(0x3C);
    sp.push_u32(25_000);
    sp.push_u8(1);       // ned_tftr
    sp.push_u8(1);       // ned_hftr
    sp.push_u8(1);       // ned_lftr
    sp.push_i32(2_000);  // min_hold
    sp.push_i32(50_000); // max_hold
    sp.push_i32(4_000);  // add_hold
    sp.push_u32(68);     // lmt_dead
    nh.send_msg(&mut noz, &sp);
    nh.pump_frames(&mut noz, 30_000, 10);
    assert!(noz.soc.gpio_octl(PA15), "noz0:PA15 must start HIGH before bed contact");
    main.soc.set_ext_input(PC7, noz.soc.gpio_octl(PA15));

    // Arm `trsync`, `endstop_home(PC7 LOW)`, `stepper_stop_on_trigger`, `prtouch_step`, and Z motion on `mcu0`!
    let now = main.soc.dwt_cyccnt;
    let mut ts = MsgBuilder::new(cmd::TRSYNC_START);
    ts.push_u8(1);
    ts.push_u32(now.wrapping_add(1_000_000));
    ts.push_u32(500_000);
    ts.push_u8(4);
    mh.send_msg(&mut main, &ts);
    let mut sso = MsgBuilder::new(cmd::STEPPER_STOP_ON_TRIGGER);
    sso.push_u8(0);
    sso.push_u8(1);
    mh.send_msg(&mut main, &sso);
    let mut eh = MsgBuilder::new(cmd::ENDSTOP_HOME);
    eh.push_u8(2);
    eh.push_u32(now.wrapping_add(100_000));
    eh.push_u32(10_000);
    eh.push_u8(1);
    eh.push_u32(20_000);
    eh.push_u8(0); // trigger on PC7 == LOW!
    eh.push_u8(1);
    eh.push_u8(1);
    mh.send_msg(&mut main, &eh);
    let mut sps = MsgBuilder::new(cmd::START_PRTOUCH_STEP);
    sps.push_u8(3);
    sps.push_u32(50_000);
    mh.send_msg(&mut main, &sps);
    let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
    rsc.push_u8(0);
    rsc.push_u32(now.wrapping_add(100_000));
    mh.send_msg(&mut main, &rsc);
    let mut sd = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
    sd.push_u8(0);
    sd.push_u8(1);
    mh.send_msg(&mut main, &sd);
    let mut qz = MsgBuilder::new(cmd::QUEUE_STEP);
    qz.push_u8(0);
    qz.push_u32(40_000);
    qz.push_u16(500); // long Z probe move that MUST be stopped early by noz0:PA15!
    qz.push_i16(0);
    mh.send_msg(&mut main, &qz);

    // Co-simulate BOTH ARM MCUs in lockstep, propagating `noz0:PA15` -> `mcu0:PC7`!
    let mut pa15_triggered = false;
    let mut mcu0_trsync_fired = false;
    for _ in 0..160 {
        nh.pump_frames(&mut noz, 25_000, 20);
        let pa15 = noz.soc.gpio_octl(PA15);
        main.soc.set_ext_input(PC7, pa15);
        if !pa15 {
            pa15_triggered = true;
        }
        let mframes = mh.pump_frames(&mut main, 25_000, 20);
        if KlipperHostSession::find_resp(&mframes, resp::TRSYNC_STATE).is_some() {
            mcu0_trsync_fired = true;
        }
        if pa15_triggered && mcu0_trsync_fired {
            break;
        }
    }
    assert!(pa15_triggered, "ARM noz0 must pull PA15 LOW on CS1237 bed contact");
    assert!(mcu0_trsync_fired, "ARM mcu0 must fire TRSYNC_STATE on PC7 LOW");

    // Verify Z stepper on `mcu0` stopped EARLY (< 500 steps) and emits ZERO further steps!
    let z_edges_at_stop = main.soc.gpio_total_edges(PB6);
    assert!(z_edges_at_stop > 0 && z_edges_at_stop < 500, "Z stepper must move then stop early (edges={z_edges_at_stop})");
    mh.pump_frames(&mut main, 60_000, 10);
    assert_eq!(main.soc.gpio_total_edges(PB6), z_edges_at_stop, "zero Z edges allowed after PA15->PC7 stop");

    // Read frozen `prtouch_step` Z trace from `mcu0` and `prtouch_pres` force trace from `noz0`!
    let mut rs = MsgBuilder::new(cmd::READ_PRTOUCH_STEP);
    rs.push_u8(3);
    rs.push_u8(0);
    rs.push_u8(8);
    mh.send_msg(&mut main, &rs);
    let mframes = mh.pump_frames(&mut main, 50_000, 10);
    assert!(
        KlipperHostSession::find_resp(&mframes, resp::RESAULT_PRTOUCH_STEP).is_some(),
        "mcu0 must return frozen delta-zip prtouch_step trace"
    );

    let mut rp = MsgBuilder::new(cmd::READ_PRTOUCH_PRES);
    rp.push_u8(0);
    rp.push_u8(0);
    rp.push_u8(0);
    rp.push_u8(0);
    rp.push_u8(8);
    nh.send_msg(&mut noz, &rp);
    let nframes = nh.pump_frames(&mut noz, 50_000, 10);
    let (pf, mut ppos) = KlipperHostSession::find_resp(&nframes, resp::RESAULT_PRTOUCH_PRES)
        .expect("noz0 must return delta-zip prtouch_pres trace");
    assert_eq!(vlq_decode_u8(pf, &mut ppos).unwrap(), 0);
    assert_ne!(vlq_decode_u8(pf, &mut ppos).unwrap(), 0, "tri_chxs must be non-zero");
    assert!(
        noz.soc.exti_irqs > 0 && main.soc.exti_irqs > 0,
        "both noz0 CS1237 DRDY (PB14) and mcu0 PRTouch swap (PC7) must fire hardware EXTI IRQs"
    );
}

#[test]
fn mcu0_optimized_unstep_500ns_timer1_and_high_rpm_exti_tachometer() {
    let bin = load_k2mcu_bin(McuTarget::Mcu0).expect("load k2mcu-main-gd32f303xe.bin");
    let mut mcu = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    mcu.boot_app_bin(&bin).expect("boot mcu0");
    let mut host = KlipperHostSession::new();
    let _ = host.pump_frames(&mut mcu, 60_000, 10);

    // Configure 2 CoreXY steppers with `step_pulse_ticks = 60` (`500 ns`, activates `SF_OPT_UNSTEP`
    // single-ISR stepping + `120 MHz TIMER1` hardware compare!) and 1 EXTI pulse counter on `PA12` (`IRQ 40`).
    let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    alloc.push_u8(4);
    host.send_msg(&mut mcu, &alloc);

    for (oid, step_pin, dir_pin) in [(0u8, PB8, PB7), (1u8, PB10, PB9)] {
        let mut cs = MsgBuilder::new(cmd::CONFIG_STEPPER);
        cs.push_u8(oid);
        cs.push_u8(step_pin);
        cs.push_u8(dir_pin);
        cs.push_i32(1);
        cs.push_u32(60); // 500 ns -> single-ISR SF_OPT_UNSTEP!
        host.send_msg(&mut mcu, &cs);
    }

    let mut cpc = MsgBuilder::new(cmd::CONFIG_COUNTER);
    cpc.push_u8(2);
    cpc.push_u8(PA12);
    cpc.push_u8(1);
    host.send_msg(&mut mcu, &cpc);

    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0x5000_0500);
    host.send_msg(&mut mcu, &fin);
    host.pump_frames(&mut mcu, 90_000, 10);

    // 1. 64 kHz (`800 mm/s` @ 80 steps/mm = 1,875 ticks/step) simultaneous CoreXY burst (50 steps each)!
    //    Verify `TIMER1` hardware compare fires and `SF_OPT_UNSTEP` halves timer ISRs vs 2-ISR mode!
    let t1_before = mcu.soc.timer1_irqs;
    let x0 = mcu.soc.gpio_total_edges(PB8);
    let y0 = mcu.soc.gpio_total_edges(PB10);
    let base_clk = mcu.soc.dwt_cyccnt.wrapping_add(250_000);
    for oid in [0u8, 1u8] {
        let mut rsc = MsgBuilder::new(cmd::RESET_STEP_CLOCK);
        rsc.push_u8(oid);
        rsc.push_u32(base_clk);
        host.send_msg(&mut mcu, &rsc);
        let mut sd = MsgBuilder::new(cmd::SET_NEXT_STEP_DIR);
        sd.push_u8(oid);
        sd.push_u8(1);
        host.send_msg(&mut mcu, &sd);
        let mut qs = MsgBuilder::new(cmd::QUEUE_STEP);
        qs.push_u8(oid);
        qs.push_u32(1_875); // 64 kHz!
        qs.push_u16(50);
        qs.push_i16(0);
        host.send_msg(&mut mcu, &qs);
    }
    let frames = host.pump_frames(&mut mcu, 260_000, 4);
    assert!(
        KlipperHostSession::find_resp(&frames, resp::SHUTDOWN).is_none(),
        "64 kHz simultaneous CoreXY burst with 500 ns SF_OPT_UNSTEP must not fault: {frames:02x?}"
    );
    assert_eq!(mcu.soc.gpio_total_edges(PB8) - x0, 100, "50 pulses = 100 edges on PB8");
    assert_eq!(mcu.soc.gpio_total_edges(PB10) - y0, 100, "50 pulses = 100 edges on PB10");
    let t1_irqs = mcu.soc.timer1_irqs - t1_before;
    assert!(
        t1_irqs >= 40 && t1_irqs <= 75,
        "SF_OPT_UNSTEP must service 50 simultaneous 64 kHz steps in ~50 TIMER1 IRQs (got {t1_irqs})"
    );

    // 2. High-RPM (`16,000 RPM` = `533.3 Hz` tach square wave -> 1,066.7 edges/s, far above old
    //    333 Hz Nyquist limit of 1.5 ms polling!) hardware EXTI12 pulse counter test on `PA12`!
    mcu.soc.fan_tachs.push(VirtualFanTach {
        pin: PA12,
        half_period_ticks: 112_500, // 120 MHz / (2 * 112,500) = 533.33 Hz = 16,000 RPM!
    });
    let exti_before = mcu.soc.exti_irqs;
    let qclk = mcu.soc.dwt_cyccnt.wrapping_add(50_000);
    let mut qc = MsgBuilder::new(cmd::QUERY_COUNTER);
    qc.push_u8(2);
    qc.push_u32(qclk);
    qc.push_u32(180_000); // poll_ticks = 1.5 ms (would alias badly without EXTI!)
    qc.push_u32(1_200_000); // sample_ticks = 10 ms (~10.67 edges per 10 ms!)
    host.send_msg(&mut mcu, &qc);

    let mut counts = Vec::new();
    for _ in 0..30 {
        let frames = host.pump_frames(&mut mcu, 60_000, 10);
        if let Some((f, mut pos)) = KlipperHostSession::find_resp(&frames, resp::COUNTER_STATE) {
            let _oid = vlq_decode_u8(f, &mut pos).unwrap();
            let _clk = vlq_decode_u32(f, &mut pos).unwrap();
            let cnt = vlq_decode_u32(f, &mut pos).unwrap();
            counts.push(cnt);
            if counts.len() >= 2 {
                break;
            }
        }
    }
    assert!(
        counts.len() >= 2,
        "must receive >= 2 counter_state reports from EXTI12 tachometer (got {counts:?})"
    );
    let delta = counts[1].wrapping_sub(counts[0]);
    assert!(
        (9..=12).contains(&delta),
        "16,000 RPM (533 Hz = 10.67 edges / 10 ms) EXTI12 counter must have zero aliasing (got delta={delta})"
    );
    assert!(
        mcu.soc.exti_irqs > exti_before,
        "PA12 tachometer must be counted in hardware EXTI15_10 ISR"
    );
}

#[test]
fn mcu0_and_noz0_hardware_timer_pwm_offload_and_shutdown_safety() {
    // 1. Verify `mcu0` hardware timer PWM on PA0 (TIMER4_CH0), PB4 (TIMER2_CH0 partial remap),
    //    PB0 (TIMER2_CH2), and PB14 (TIMER0_CH1_ON), while heater PC8 (max_duration > 0) stays GPIO!
    let main_bin = load_k2mcu_bin(McuTarget::Mcu0).expect("load mcu0 bin");
    let mut main = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    main.boot_app_bin(&main_bin).expect("boot mcu0");
    let mut mh = KlipperHostSession::new();
    let _ = mh.pump_frames(&mut main, 60_000, 10);

    let mut alloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    alloc.push_u8(6);
    mh.send_msg(&mut main, &alloc);
    for (oid, pin, init, def, md) in [
        (0u8, PA0, 0u8, 0u8, 0u32),
        (1, PB4, 0, 0, 0),
        (2, PB0, 1, 0, 0),
        (3, PB14, 1, 1, 0),
        (4, PC8, 0, 0, 120_000_000), // heater: max_duration != 0 -> MUST NOT use hw PWM!
    ] {
        let mut cdo = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cdo.push_u8(oid);
        cdo.push_u32(pin as u32);
        cdo.push_u8(init);
        cdo.push_u8(def);
        cdo.push_u32(md);
        mh.send_msg(&mut main, &cdo);
        let mut cyc = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        cyc.push_u8(oid);
        cyc.push_u32(1_200_000); // 100 Hz (cycle_time = 0.010 s)
        mh.send_msg(&mut main, &cyc);
    }
    let mut fin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    fin.push_u32(0x1122_3344);
    mh.send_msg(&mut main, &fin);
    mh.pump_frames(&mut main, 100_000, 10);

    // Check TIMER4 (PA0), TIMER2 (PB4 + PB0 with partial remap), TIMER0 (PB14 CH1N + POEN)!
    assert_ne!(main.soc.pwm_timers[3].ctl0 & 1, 0, "TIMER4 CEN active for PA0 exhaust fan");
    assert_ne!(main.soc.pwm_timers[3].chctl2 & 1, 0, "TIMER4 CH0EN active for PA0");
    assert_eq!((main.soc.afio_pcf0 >> 10) & 3, 2, "TIMER2 partial remap enabled for PB4");
    assert_ne!(main.soc.pwm_timers[1].ctl0 & 1, 0, "TIMER2 CEN active for PB4/PB0");
    assert_ne!(main.soc.pwm_timers[1].chctl2 & (1 | (1 << 8)), 0, "TIMER2 CH0EN & CH2EN active");
    assert_ne!(main.soc.pwm_timers[0].cchp & (1 << 15), 0, "TIMER0 POEN set for PB14");
    assert_ne!(main.soc.pwm_timers[0].chctl2 & (1 << 6), 0, "TIMER0 CH1NEN active for PB14");
    assert_eq!(main.soc.pwm_timers[0].chcv[1], main.soc.pwm_timers[0].car + 1, "PB14 initial HIGH = 100%");

    // Queue 50% duty on PA0 & PB14 -> verify exact half-period compare values!
    let t_cmd = main.soc.dwt_cyccnt.wrapping_add(100_000);
    for (oid, on) in [(0u8, 600_000u32), (3, 600_000)] {
        let mut qdo = MsgBuilder::new(cmd::QUEUE_DIGITAL_OUT);
        qdo.push_u8(oid);
        qdo.push_u32(t_cmd);
        qdo.push_u32(on);
        mh.send_msg(&mut main, &qdo);
    }
    mh.pump_frames(&mut main, 100_000, 10);
    let half = (main.soc.pwm_timers[3].car + 1) / 2;
    assert!(
        main.soc.pwm_timers[3].chcv[0].abs_diff(half) <= 1,
        "PA0 50% duty expected ~{half}, got {}",
        main.soc.pwm_timers[3].chcv[0]
    );
    assert!(
        main.soc.pwm_timers[0].chcv[1].abs_diff(half) <= 1,
        "PB14 50% duty expected ~{half}, got {}",
        main.soc.pwm_timers[0].chcv[1]
    );

    // Emergency shutdown MUST disable TIMER0 POEN & detach hardware timers cleanly!
    mh.send_msg(&mut main, &MsgBuilder::new(cmd::EMERGENCY_STOP));
    mh.pump_frames(&mut main, 60_000, 10);
    assert_eq!(main.soc.pwm_timers[0].cchp, 0, "EMERGENCY_STOP must clear TIMER0 POEN");
    assert_eq!(main.soc.pwm_timers[3].ctl0, 0, "EMERGENCY_STOP must stop TIMER4");
    assert!(!main.soc.gpio_octl(PA0), "PA0 returned to safe LOW default");
    assert!(main.soc.gpio_octl(PB14), "PB14 returned to safe HIGH (active-low OFF) default");

    // 2. Verify `noz0` hardware timer PWM on PB15 (TIMER0_CH2_ON, 25 kHz ultrasonic!) & PB7 (TIMER3_CH1)!
    let noz_bin = load_k2mcu_bin(McuTarget::Noz0).expect("load noz0 bin");
    let mut noz = VirtualGd32Mcu::new(McuTarget::Noz0, McuRunMode::Bootloader);
    noz.boot_app_bin(&noz_bin).expect("boot noz0");
    let mut nh = KlipperHostSession::new();
    let _ = nh.pump_frames(&mut noz, 60_000, 10);
    assert_eq!(noz.soc.usart2_baud, 0x0030, "noz0 USART2 must boot at 1,250,000 bps");

    let mut nalloc = MsgBuilder::new(cmd::ALLOCATE_OIDS);
    nalloc.push_u8(4);
    nh.send_msg(&mut noz, &nalloc);
    for (oid, pin, init, def, cyc_ticks) in [
        (0u8, PB15, 1u8, 1u8, 4_800u32),    // 25 kHz ultrasonic test on TIMER0_CH2_ON!
        (1, PB7, 0, 0, 1_200_000),          // 100 Hz on TIMER3_CH1!
    ] {
        let mut cdo = MsgBuilder::new(cmd::CONFIG_DIGITAL_OUT);
        cdo.push_u8(oid);
        cdo.push_u32(pin as u32);
        cdo.push_u8(init);
        cdo.push_u8(def);
        cdo.push_u32(0);
        nh.send_msg(&mut noz, &cdo);
        let mut cyc = MsgBuilder::new(cmd::SET_DIGITAL_OUT_PWM_CYCLE);
        cyc.push_u8(oid);
        cyc.push_u32(cyc_ticks);
        nh.send_msg(&mut noz, &cyc);
    }
    let mut nfin = MsgBuilder::new(cmd::FINALIZE_CONFIG);
    nfin.push_u32(0x5566_7788);
    nh.send_msg(&mut noz, &nfin);
    nh.pump_frames(&mut noz, 100_000, 10);

    assert_eq!(noz.soc.pwm_timers[0].psc, 0, "25 kHz PWM must use PSC=0 (120 MHz)");
    assert_eq!(noz.soc.pwm_timers[0].car, 4_799, "25 kHz PWM must use CAR=4799 (exact 25.000 kHz)");
    assert_ne!(noz.soc.pwm_timers[0].chctl2 & (1 << 10), 0, "TIMER0 CH2NEN active for PB15");
    assert_ne!(noz.soc.pwm_timers[0].cchp & (1 << 15), 0, "TIMER0 POEN set for PB15");
    assert_ne!(noz.soc.pwm_timers[2].ctl0 & 1, 0, "TIMER3 CEN active for PB7 hotend fan");
    assert_ne!(noz.soc.pwm_timers[2].chctl2 & (1 << 4), 0, "TIMER3 CH1EN active for PB7");

    // HardFault on `noz0` MUST clear TIMER0_CCHP = 0 immediately!
    noz.cpu.enter_exception(3, &mut noz.soc).expect("inject HardFault");
    let out = noz.run_steps(20_000, 10).expect("HardFault trap");
    assert_eq!(out, StepOutcome::SystemReset);
    assert_eq!(noz.soc.pwm_timers[0].cchp, 0, "HardFault trap MUST kill TIMER0 POEN");

    // 3. Verify 3-tier auto-baud cycle (`1.25M -> 625k -> 230.4k -> 1.25M`) when no host frame arrives!
    let mut ab = VirtualGd32Mcu::new(McuTarget::Mcu0, McuRunMode::Bootloader);
    ab.boot_app_bin(&main_bin).expect("boot mcu0 for auto-baud");
    let _ = ab.run_steps(60_000, 10).expect("boot run");
    assert_eq!(ab.soc.usart2_baud, 0x0030, "tier 0: 1,250,000 bps");
    for (expected_brr, label) in [
        (0x0060u32, "tier 1: 625,000 bps"),
        (0x0104u32, "tier 2: 230,400 bps"),
        (0x0030u32, "wrap back to tier 0: 1,250,000 bps"),
    ] {
        ab.soc.dwt_cyccnt = ab.soc.dwt_cyccnt.wrapping_add(25_000_000); // +208 ms (> 200 ms tier)
        ab.soc.systick_pending = true;
        let _ = ab.run_steps(20_000, 10).expect("baud cycle tick");
        assert_eq!(ab.soc.usart2_baud, expected_brr, "{label}");
    }
}
