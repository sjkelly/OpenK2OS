mod ch32_emu;

use std::time::{Duration, Instant};

use ch32_emu::bootloader::{McuMode, PtyVirtualMotorGuard, Variant, VirtualCh32Motor};
use ch32_emu::rv32::{BusFault, MemoryBus, Rv32Cpu, StepOutcome, CAUSE_ILLEGAL_INSN};
use ch32_emu::soc::PlantConfig;
use ch32_emu::{
    build_factory_flash_pages, build_synthetic_stock_rollback_bin, load_k2foc_bin,
};
use k2busd::dfu::{
    flash_axis_023, flash_extruder_022, inspect_dfu_image_with_opts, probe_axis_023_ex,
    probe_extruder_022_ex, Axis023FlashOpts, DfuPort, DfuVariant, Extruder022FlashOpts,
    InspectOpts, LinuxDfuPort,
};
use k2busd::proto::{
    build_frame, build_set_baud_payload, decode_k2foc_err_detail, find_reply, parse_frame,
    ParsedFrame, FUNC_DEV_UUID, FUNC_ERR_DETAIL, FUNC_GET, FUNC_PROTECTION, FUNC_RS485_ADDR,
    FUNC_SET_BAUD, FUNC_SYS_PARAM, FUNC_VERSION,
};

fn trimmed_ascii(b: &[u8]) -> String {
    let len = b.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1);
    String::from_utf8_lossy(&b[..len]).into_owned()
}

fn host_xfer_0x08_wait<P: DfuPort>(
    port: &mut P,
    addr: u8,
    payload: &[u8],
    expect_func: Option<u8>,
) -> Result<ParsedFrame, String> {
    let frame = build_frame(addr, payload)?;
    port.reset_input()?;
    port.write_all(&frame)?;
    let mut rx = Vec::new();
    let mut tmp = [0u8; 256];
    let deadline = Instant::now() + Duration::from_millis(800);
    while Instant::now() < deadline {
        if let (Some(f), _, _) = find_reply(&rx, addr, expect_func, Some(128)) {
            return parse_frame(&f);
        }
        let n = port.read_some(&mut tmp, 100)?;
        if n > 0 {
            rx.extend_from_slice(&tmp[..n]);
        } else {
            std::thread::sleep(Duration::from_millis(5));
        }
    }
    Err(format!(
        "timeout waiting for addr=0x{addr:02x} func={expect_func:?} (rx={:02x?})",
        rx
    ))
}

fn host_send_wake_0e<P: DfuPort>(port: &mut P) -> Result<(), String> {
    let frame = build_frame(0xFE, &[0x00, FUNC_RS485_ADDR, 0x01])?;
    port.reset_input()?;
    port.write_all(&frame)?;
    port.sleep_ms(30);
    Ok(())
}

struct DummyBus {
    mem: Vec<u8>,
    irq: Option<u32>,
}

impl MemoryBus for DummyBus {
    fn read_u8(&mut self, addr: u32) -> Result<u8, BusFault> {
        self.mem
            .get(addr as usize)
            .copied()
            .ok_or(BusFault::UnmappedRead(addr))
    }
    fn read_u16(&mut self, addr: u32) -> Result<u16, BusFault> {
        let i = addr as usize;
        if i + 1 >= self.mem.len() {
            return Err(BusFault::UnmappedRead(addr));
        }
        Ok(u16::from_le_bytes([self.mem[i], self.mem[i + 1]]))
    }
    fn read_u32(&mut self, addr: u32) -> Result<u32, BusFault> {
        let i = addr as usize;
        if i + 3 >= self.mem.len() {
            return Err(BusFault::UnmappedRead(addr));
        }
        Ok(u32::from_le_bytes([
            self.mem[i],
            self.mem[i + 1],
            self.mem[i + 2],
            self.mem[i + 3],
        ]))
    }
    fn write_u8(&mut self, addr: u32, val: u8) -> Result<(), BusFault> {
        let slot = self
            .mem
            .get_mut(addr as usize)
            .ok_or(BusFault::UnmappedWrite(addr))?;
        *slot = val;
        Ok(())
    }
    fn write_u16(&mut self, addr: u32, val: u16) -> Result<(), BusFault> {
        let i = addr as usize;
        if i + 1 >= self.mem.len() {
            return Err(BusFault::UnmappedWrite(addr));
        }
        self.mem[i..i + 2].copy_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn write_u32(&mut self, addr: u32, val: u32) -> Result<(), BusFault> {
        let i = addr as usize;
        if i + 3 >= self.mem.len() {
            return Err(BusFault::UnmappedWrite(addr));
        }
        self.mem[i..i + 4].copy_from_slice(&val.to_le_bytes());
        Ok(())
    }
    fn take_pending_irq(&mut self) -> Option<u32> {
        self.irq.take()
    }
}

#[test]
fn rv32_core_rvc_mul_fpu_and_mode3_irq_self_test() {
    let mut bus = DummyBus {
        mem: vec![0u8; 4096],
        irq: None,
    };
    let mut cpu = Rv32Cpu::new(0x100);

    // Put QingKe Mode-3 vector table at 0x200: slot #3 -> 0x300, slot #41 -> 0x400
    bus.write_u32(0x200 + 3 * 4, 0x300).unwrap();
    bus.write_u32(0x200 + 41 * 4, 0x400).unwrap();
    cpu.mtvec = 0x200 | 0x3;

    // Test CSR + MUL/DIV/REM + FPU + RVC sequence at 0x100:
    // 0x100: c.li a0, -5 (0x556d -> wait, encode cleanly in 32-bit RV32I+M+F + RVC!)
    // c.addi sp, -16 (0x1141)
    bus.write_u16(0x100, 0x1141).unwrap();
    // addi a0, x0, 12 (0x00c00513)
    bus.write_u32(0x102, 0x00C0_0513).unwrap();
    // addi a1, x0, 0 (0x00000593) -> divu a2, a0, a1 (div by zero => 0xFFFF_FFFF)
    bus.write_u32(0x106, 0x0000_0593).unwrap();
    bus.write_u32(0x10A, 0x02B5_5633).unwrap();
    // fcvt.s.w fa0, a0 (0xd0057553) ; fadd.s fa0, fa0, fa0 (0x00a57553) ; fmv.x.w a3, fa0 (0xe00506d3)
    bus.write_u32(0x10E, 0xD005_7553).unwrap();
    bus.write_u32(0x112, 0x00A5_7553).unwrap();
    bus.write_u32(0x116, 0xE005_06D3).unwrap();
    // c.li a4, 7 (0x471d) ; addi t0, x0, 0x88 (0x08800293) ; csrw gintenr(0x800), t0 (0x80029073)
    bus.write_u16(0x11A, 0x471D).unwrap();
    bus.write_u32(0x11C, 0x0880_0293).unwrap();
    bus.write_u32(0x120, 0x8002_9073).unwrap();
    // illegal instruction 0x0000 at 0x124
    bus.write_u16(0x124, 0x0000).unwrap();

    // IRQ #41 handler at 0x400: addi a5, x0, 41 (0x02900793) ; mret (0x30200073)
    bus.write_u32(0x400, 0x0290_0793).unwrap();
    bus.write_u32(0x404, 0x3020_0073).unwrap();

    cpu.x[2] = 0x1000;
    for _ in 0..10 {
        assert_eq!(cpu.step(&mut bus), StepOutcome::Ok);
    }
    assert_eq!(cpu.x[2], 0xFF0);
    assert_eq!(cpu.x[12], u32::MAX);
    assert_eq!(f32::from_bits(cpu.x[13]), 24.0);
    assert_eq!(cpu.x[14], 7);
    assert_eq!(cpu.mstatus & 0x88, 0x88);

    // Take Mode-3 IRQ #41
    bus.irq = Some(41);
    assert_eq!(cpu.step(&mut bus), StepOutcome::IrqTaken(41));
    assert_eq!(cpu.pc, 0x400);
    assert_eq!(cpu.step(&mut bus), StepOutcome::Ok);
    assert_eq!(cpu.step(&mut bus), StepOutcome::Ok);
    assert_eq!(cpu.x[15], 41);
    assert_eq!(cpu.pc, 0x124);

    // Trigger Mode-3 trap #3 on 0x0000 unimp
    match cpu.step(&mut bus) {
        StepOutcome::TrapTaken { cause, pc, .. } => {
            assert_eq!(cause, CAUSE_ILLEGAL_INSN);
            assert_eq!(pc, 0x124);
            assert_eq!(cpu.pc, 0x300);
        }
        other => panic!("expected TrapTaken, got {other:?}"),
    }
}

#[test]
fn virtual_023_axis_flash_boot_wake_err_detail_and_0x0b_stock_rollback() {
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let stock_023 = std::env::var("K2FOC_STOCK_023_BIN")
        .ok()
        .and_then(|p| std::fs::read(p).ok())
        .unwrap_or_else(build_synthetic_stock_rollback_bin);

    // Real K2 Plus Z (`0x83`) calibration from 192.168.1.146: elec_offset = -74.389648
    let uuid = [0x4B, 0x32, 0x50, 0x83, 0x01, 0x02, 0x03, 0x04];
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, -74.389648, uuid);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(-74.389648),
        [0x1122_3344, 0x5566_7788, 0x99AA_BBCC],
        id_page,
        cal_page,
        0x83,
    );

    let report = flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x83,
            dfu_addr: 0x85,
            chunk_size: 0,
            enter_boot: false,
            verify_wake: true,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("virtual 023 flash + wake verify");

    assert!(report.ok && report.app_started);
    assert_eq!(report.sector_size_bytes, 128);
    assert_eq!(report.chunks_sent, fw_023.len().div_ceil(128));
    assert_eq!(report.bytes_written, fw_023.len());
    assert_eq!(report.verified_version.as_deref(), Some("k2foc_03_023"));
    let detail = report
        .verified_err_detail
        .as_ref()
        .expect("0x13 err-detail decoded during verify_wake");
    assert!(detail.boot_confirmed);
    assert!(detail.flash_key_ok);
    assert_eq!(detail.raw_flash_key, 0x024b);
    assert!(detail.flash_csum_ok);
    assert_eq!(detail.expected_csum, detail.actual_csum);
    assert_eq!(detail.shunt_probe, "pending");
    assert_eq!(motor.mode, McuMode::AppRunning);
    assert_eq!(motor.soc.bootloader_magic_u16(), 0x5B25);
    assert!(!motor.soc.pb9_bridge_enabled(), "PB9 must stay LOW while PB5=HIGH");
    motor.assert_protected_flash_intact();

    // Check 0x12 UUID + 0x0C clean protection + 0x08 Vbus directly against running RV32 binary
    let uuid_rep = host_xfer_0x08_wait(&mut motor, 0x83, &[0x00, FUNC_DEV_UUID], Some(FUNC_DEV_UUID))
        .expect("0x12 dev_uuid");
    assert_eq!(uuid_rep.payload, uuid);

    let prot_rep = host_xfer_0x08_wait(&mut motor, 0x83, &[0x00, FUNC_PROTECTION, 0x0B], Some(FUNC_PROTECTION))
        .expect("0x0C protection");
    assert_eq!(prot_rep.status, 0);
    assert_eq!(&prot_rep.payload[..8], &[0u8; 8]);

    let vbus_rep = host_xfer_0x08_wait(&mut motor, 0x83, &[0x00, FUNC_GET, 0x12], Some(FUNC_GET))
        .expect("0x08 Vbus");
    let vbus = f32::from_le_bytes(vbus_rep.payload[..4].try_into().unwrap());
    assert!((23.5..=25.5).contains(&vbus), "unexpected Vbus {vbus}");

    // Prove reversible `0x0B 0x00` DFU re-entry + guarded stock rollback (`--allow-stock-rollback`)
    let stock_info = inspect_dfu_image_with_opts(
        &stock_023,
        InspectOpts {
            expected_variant: Some(DfuVariant::Axis023),
            allow_stock_rollback: true,
        },
    )
    .expect("inspect stock rollback bin");
    assert!(stock_info.is_stock_rollback || stock_info.version_tag.contains("023"));

    let rollback = flash_axis_023(
        &mut motor,
        &stock_023,
        &Axis023FlashOpts {
            runtime_addr: 0x83,
            dfu_addr: 0x85,
            chunk_size: 48,
            enter_boot: true,
            verify_wake: false,
            allow_stock_rollback: true,
            dry_run: false,
        },
    )
    .expect("stock rollback via 0x0B 0x00");
    assert!(rollback.ok && rollback.app_started);
    assert_eq!(motor.bootloader_entries, 2);
    motor.assert_protected_flash_intact();
}

#[test]
fn virtual_022_extruder_pty_flash_boot_shunt_probe_probation_and_rollback() {
    let fw_022 = load_k2foc_bin(Variant::Extruder022).expect("load k2foc-022-extruder");
    let stock_022 = std::env::var("K2FOC_STOCK_022_BIN")
        .ok()
        .and_then(|p| std::fs::read(p).ok())
        .unwrap_or_else(build_synthetic_stock_rollback_bin);

    let uuid = [0x4B, 0x32, 0x50, 0x0E, 0x22, 0x22, 0x22, 0x22];
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Extruder022, 223.69, uuid);
    let mut motor = VirtualCh32Motor::new(
        Variant::Extruder022,
        PlantConfig::extruder_022(223.69),
        [0xAAAA_BBBB, 0xCCCC_DDDD, 0xEEEE_0022],
        id_page,
        cal_page,
        0x81,
    );
    motor.flash_app_preloaded(&stock_022);

    let guard = PtyVirtualMotorGuard::spawn(motor).expect("openpty virtual 022 motor");
    let mut port = LinuxDfuPort::open(&guard.slave_path, 230_400).expect("open LinuxDfuPort PTY");

    // 1. Read-only pre-flash probe with --exit-to-app
    let probe = probe_extruder_022_ex(&mut port, true, 1000, true).expect("read-only 022 probe");
    assert!(probe.transparent_entered && probe.exited_to_app);
    assert_eq!(probe.sector_size_hex, "c03f");
    assert_eq!(probe.sector_size_bytes, 256);
    assert_eq!(guard.mcu.lock().unwrap().mode, McuMode::AppRunning);

    // 2. Simulate PE12 cold power cycle into bootloader and flash real k2foc-022-extruder.bin
    guard.mcu.lock().unwrap().cold_power_cycle();
    let flash_rep = flash_extruder_022(
        &mut port,
        &fw_022,
        &Extruder022FlashOpts {
            enter_transparent: true,
            wait_boot_ms: 1000,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash real 022 firmware over Linux PTY");
    assert!(flash_rep.ok && flash_rep.app_started);
    assert_eq!(flash_rep.sector_size_bytes, 256);
    assert_eq!(flash_rep.chunks_sent, fw_022.len().div_ceil(256));

    // 3. Advance >= 256 TIM1_UP ticks (`9 ms` of 28.571 kHz MCU runtime), then query version & 0x13 err-detail (`PB5=HIGH`)
    guard.mcu.lock().unwrap().step_app_ticks(260, 1_500);
    host_send_wake_0e(&mut port).unwrap();
    let ver_rep = host_xfer_0x08_wait(&mut port, 0x81, &[0x00, FUNC_VERSION], Some(FUNC_VERSION))
        .expect("022 version over PTY");
    assert_eq!(trimmed_ascii(&ver_rep.payload), "k2foc_03_022");

    let d0 = decode_k2foc_err_detail(
        &host_xfer_0x08_wait(&mut port, 0x81, &[0x00, FUNC_ERR_DETAIL], Some(FUNC_ERR_DETAIL))
            .expect("022 initial err-detail"),
    )
    .unwrap();
    assert_eq!(d0.shunt_probe, "pending");
    assert!(d0.boot_confirmed);
    assert!(!guard.mcu.lock().unwrap().soc.pb9_bridge_enabled());

    // 4. Enable PB5 = LOW -> real RV32 13.4 ms (384-tick) differential shunt probe passes against coupled RL model
    {
        let mut m = guard.mcu.lock().unwrap();
        m.soc.pb5_enable_low = true;
        m.step_app_ticks(420, 1_500);
        // Inject forward microsteps (`TIM3->CNT` + `EXTI9_5`) to graduate <=4.5V/<=0.85A probation
        m.soc.set_pb8_dir(true);
        m.step_app_ticks(10, 1_500);
        m.soc.inject_step_pulses(256);
        m.step_app_ticks(600, 1_500);
    }

    let d1 = decode_k2foc_err_detail(
        &host_xfer_0x08_wait(&mut port, 0x81, &[0x00, FUNC_ERR_DETAIL], Some(FUNC_ERR_DETAIL))
            .expect("022 post-probe err-detail"),
    )
    .unwrap();
    assert_eq!(d1.shunt_probe, "passed");
    assert_eq!(d1.error_code, 0, "unexpected 022 fault: {d1:?}");
    assert!(
        (1.6..=3.2).contains(&d1.measured_loop_r_ohm),
        "unexpected measured r_loop {} Ohm",
        d1.measured_loop_r_ohm
    );

    // 5. Pull PB5 = HIGH -> PB9 drops LOW within 1 PWM cycle (`<= 35 us`), then 0x0B 0x00 rollback!
    {
        let mut m = guard.mcu.lock().unwrap();
        m.soc.pb5_enable_low = false;
        m.step_app_ticks(4, 1_500);
        assert!(
            !m.soc.pb9_bridge_enabled(),
            "PB9 must drop LOW on PB5=HIGH cutoff"
        );
    }

    let _ = port.write_all(&build_frame(0x81, &[0x00, 0x0B, 0x00]).unwrap());
    std::thread::sleep(Duration::from_millis(60));
    assert_eq!(guard.mcu.lock().unwrap().mode, McuMode::Bootloader);

    let rb = flash_extruder_022(
        &mut port,
        &stock_022,
        &Extruder022FlashOpts {
            enter_transparent: true,
            wait_boot_ms: 1000,
            allow_stock_rollback: true,
            dry_run: false,
        },
    )
    .expect("022 stock rollback over Linux PTY");
    assert!(rb.ok && rb.app_started);
    guard.mcu.lock().unwrap().assert_protected_flash_intact();
}

#[test]
fn virtual_iwdg_boot_guard_and_comms_deadman_auto_dfu_recovers_without_swd() {
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, 296.36, [7; 8]);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(296.36),
        [0x1234_0001, 0x1234_0002, 0x1234_0003],
        id_page,
        cal_page,
        0x81,
    );

    flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 48,
            enter_boot: false,
            verify_wake: false, // Deliberately send zero RS485 frames!
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 023");

    // 1. Run past 256 TIM1_UP ticks with silent RS485: 0x2000_1EC0 MUST stay `0x8567`!
    assert!(!motor.step_app_ticks(400, 1_500));
    assert_eq!(motor.soc.bootloader_magic_u16(), 0x8567);
    assert_eq!(motor.mode, McuMode::AppRunning);

    // 2. Simulate main-loop hang -> IWDG (2.0 s) expires while 0x2000_1EC0 == 0x8567 -> bootloader!
    assert!(motor.step_idle_watchdog(65_000));
    assert_eq!(motor.mode, McuMode::Bootloader);
    let probe = probe_axis_023_ex(&mut motor, 0x81, false, 0x85, false)
        .expect("bootloader reachable without SWD after hung-CPU IWDG reset");
    assert!(!probe.chip_uid_hex.is_empty());

    // 3. Re-boot app cleanly and verify 45.0 s (`BOOT_COMMS_DEADMAN_TICKS`) auto-DFU fires cleanly!
    motor.start_app().expect("restart app from DFU");
    assert_eq!(motor.mode, McuMode::AppRunning);
    // Run full 45s deadman window (~1.29M TIM1_UP ticks; stop immediately once IWDG auto-DFU resets)
    let mut deadman_reset = false;
    for _ in 0..130 {
        if motor.step_app_ticks(10_000, 1_200) {
            deadman_reset = true;
            break;
        }
    }
    assert!(
        deadman_reset && motor.mode == McuMode::Bootloader,
        "45s comms deadman should trigger IWDG auto-DFU into bootloader"
    );
    probe_axis_023_ex(&mut motor, 0x81, false, 0x85, false)
        .expect("bootloader reachable after 45s comms-deadman auto-DFU");
}

#[test]
fn virtual_hardfault_trap_cuts_pb9_and_recovers_into_dfu() {
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, 296.36, [9; 8]);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(296.36),
        [0xAAAA_0001, 0xAAAA_0002, 0xAAAA_0003],
        id_page,
        cal_page,
        0x81,
    );

    flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 48,
            enter_boot: false,
            verify_wake: true,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 023");

    motor.soc.pb5_enable_low = true;
    motor.step_app_ticks(420, 1_500);
    assert!(
        motor.soc.pb9_bridge_enabled(),
        "PB9 should be energized once shunt probe passes"
    );

    // Inject Mode-3 illegal instruction trap -> `_k2foc_fault_trap` cuts PB9/TIM1, stamps 0x8567, fires IWDG!
    let _ = motor.cpu.trigger_trap(&mut motor.soc, CAUSE_ILLEGAL_INSN, 0x0000);
    let mut reset = false;
    for _ in 0..50 {
        let _ = motor.cpu.step(&mut motor.soc);
        if motor.step_idle_watchdog(20) {
            reset = true;
            break;
        }
    }
    assert!(!motor.soc.pb9_bridge_enabled(), "fault trap must drop PB9=LOW");
    assert_eq!(motor.soc.tim1_bdtr, 0, "fault trap must clear TIM1->BDTR.MOE");
    assert!(reset && motor.mode == McuMode::Bootloader);
    probe_axis_023_ex(&mut motor, 0x81, false, 0x85, false)
        .expect("recoverable via RS485 DFU after HardFault trap");
}

#[test]
fn virtual_cross_variant_shunt_gate_blocks_pb9_in_real_rv32_binary() {
    let fw_022 = load_k2foc_bin(Variant::Extruder022).expect("load k2foc-022-extruder");
    // Deliberately pair 022 firmware (20 mOhm) with a 023 board's 50 mOhm calibration page!
    let (id_page, cal_page_50mohm) = build_factory_flash_pages(Variant::Axis023, 100.0, [0x55; 8]);
    let mut motor = VirtualCh32Motor::new(
        Variant::Extruder022,
        PlantConfig::axis_023(100.0),
        [1, 2, 3],
        id_page,
        cal_page_50mohm,
        0x81,
    );

    flash_extruder_022(
        &mut motor,
        &fw_022,
        &Extruder022FlashOpts {
            enter_transparent: true,
            wait_boot_ms: 500,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 022 onto mismatched hardware");

    host_send_wake_0e(&mut motor).unwrap();
    motor.soc.pb5_enable_low = true;
    motor.step_app_ticks(64, 1_500);
    assert!(
        !motor.soc.pb9_bridge_enabled(),
        "real RV32 binary MUST keep PB9=LOW on 022 vs 0.05 Ohm shunt mismatch!"
    );

    let err_rep = host_xfer_0x08_wait(&mut motor, 0x81, &[0x00, FUNC_ERR_DETAIL], Some(FUNC_ERR_DETAIL))
        .expect("read 0x13 after shunt mismatch");
    let detail = decode_k2foc_err_detail(&err_rep).unwrap();
    assert_ne!(detail.error_code & (1 << 12), 0, "expected ERR_BIT_SHUNT_MISMATCH (bit 12), got {:?}", detail);

    // Still permits reversible 0x0B 0x00 DFU re-entry
    let _ = motor.write_all(&build_frame(0x81, &[0x00, 0x0B, 0x00]).unwrap());
    assert_eq!(motor.mode, McuMode::Bootloader);
}

#[test]
fn virtual_corrupted_mid_flash_transfer_stays_in_dfu_and_recovers() {
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, 296.36, [0x77; 8]);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(296.36),
        [0x10, 0x20, 0x30],
        id_page,
        cal_page,
        0x81,
    );

    struct CorruptChunkPort<'a> {
        inner: &'a mut VirtualCh32Motor,
        corrupt_chunk_index: Option<usize>,
        iap_writes_seen: usize,
    }

    impl<'a> DfuPort for CorruptChunkPort<'a> {
        fn write_all(&mut self, data: &[u8]) -> Result<(), String> {
            let mut owned = data.to_vec();
            if let Ok(parsed) = parse_frame(data) {
                if parsed.func == 0xF0 && parsed.payload.len() > 8 {
                    self.iap_writes_seen += 1;
                    if self.corrupt_chunk_index == Some(self.iap_writes_seen) && owned.len() > 10 {
                        owned[7] ^= 0xFF;
                        // Recompute frame CRC-8 so UART/RS485 accepts it as valid wire packet with corrupt flash byte
                        if let Ok(reframed) = build_frame(parsed.addr, &{
                            let mut p = vec![parsed.status, parsed.func];
                            p.extend_from_slice(&owned[5..owned.len() - 1]);
                            p
                        }) {
                            owned = reframed;
                        }
                    }
                }
            }
            self.inner.write_all(&owned)
        }
        fn read_some(&mut self, buf: &mut [u8], timeout_ms: u64) -> Result<usize, String> {
            self.inner.read_some(buf, timeout_ms)
        }
        fn reset_input(&mut self) -> Result<(), String> {
            self.inner.reset_input()
        }
        fn sleep_ms(&mut self, ms: u64) {
            self.inner.sleep_ms(ms);
        }
    }

    // Inject corruption into the 3rd flash data chunk
    let mut port = CorruptChunkPort {
        inner: &mut motor,
        corrupt_chunk_index: Some(3),
        iap_writes_seen: 0,
    };
    let err = flash_axis_023(
        &mut port,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 48,
            enter_boot: false,
            verify_wake: false,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect_err("corrupted transfer must fail cleanly");
    assert!(err.contains("rejected") || err.contains("failed"));
    assert_eq!(motor.mode, McuMode::Bootloader);
    assert_eq!(motor.app_boots, 0, "must never jump into corrupted flash");

    // Immediate clean retry without SWD succeeds!
    let rep = flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 48,
            enter_boot: false,
            verify_wake: true,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("clean retry after corrupt transfer succeeds");
    assert!(rep.ok && rep.app_started);
    assert_eq!(rep.verified_version.as_deref(), Some("k2foc_03_023"));
}

#[test]
fn virtual_real_rv32_standby_sleep_wfi_2p5s_iwdg_safe_rs485_and_exti5_wake() {
    // 1. Test real cross-compiled `k2foc-023-axis.bin`
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let uuid = [0x4B, 0x32, 0x50, 0x81, 0xAA, 0xBB, 0xCC, 0xDD];
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, 296.36, uuid);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(296.36),
        [0x2233_0001, 0x2233_0002, 0x2233_0003],
        id_page,
        cal_page,
        0x81,
    );

    let report = flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 128,
            enter_boot: false,
            verify_wake: true,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 023");
    assert!(report.ok && report.verified_err_detail.as_ref().unwrap().boot_confirmed);
    assert_eq!(
        motor.soc.pfic_sctlr,
        1 << 3,
        "PFIC_SCTLR must be WFITOWFE (SLEEPDEEP=0, SEVONPEND=0, WFITOWFE=1)"
    );
    assert_eq!(motor.soc.rcc_ctlr & 1, 0, "HSION must be powered off once 144 MHz PLL is live");
    assert_eq!(
        motor.soc.rcc_apb2pcenr & ((1 << 0) | (1 << 5)),
        0,
        "unused AFIOEN and IOPDEN must be clock-gated off post-init"
    );
    assert_eq!(
        motor.soc.pfic_vtfidr,
        39 | (41 << 8),
        "PFIC VTF ch0/ch1 must bind EXTI9_5 (39) and TIM1_UP (41)"
    );
    assert_ne!(motor.soc.pfic_vtfaddr[0] & 1, 0, "VTF ch0 must be enabled");
    assert_ne!(motor.soc.pfic_vtfaddr[1] & 1, 0, "VTF ch1 must be enabled");
    assert!(
        motor.cpu.vtf_dispatch_count > 0,
        "PFIC VTF hardware fast-vector path must dispatch real IRQs"
    );
    assert!(
        motor.soc.dma1_ch2_tx_bytes > 0,
        "USART3 RS-485 replies must transmit via DMA1_Channel2 (DMAT)"
    );
    assert_eq!(motor.soc.afio_exticr2 & 0x00F0, 0x0010, "PB5 must route to EXTI5");
    assert_eq!(motor.soc.afio_exticr3 & 0xF000, 0x1000, "PB11 must route to EXTI11");
    assert_ne!(motor.soc.exti_evenr & (1 << 11), 0, "PB11 EXTI11 Event must wake WFE on UART start bit");

    // 1a. Phase-1 144 MHz WFE standby during initial 250 ms quiet dwell (~42 ms -> RPTCR=63, 144 MHz, PC13 AIN)
    assert!(!motor.step_app_ticks(1_400, 1_500));
    assert_eq!(motor.soc.tim1_psc, 0);
    assert_eq!(motor.soc.tim1_rptcr, 63, "Phase-1 standby must set TIM1->RPTCR = 63 (892.9 Hz)");
    assert_eq!(motor.soc.hclk_hz(), 144_000_000);
    assert_eq!(motor.soc.usart3_brr, 313);
    assert_eq!(motor.soc.tim1_bdtr, 0, "standby must clear TIM1->BDTR.MOE");
    assert!(!motor.soc.pb9_bridge_enabled());
    assert_eq!((motor.soc.gpioc[1] >> 20) & 0xF, 0, "PC13 must park in GPIO_MODE_AIN (Hi-Z) in non-faulted standby");
    assert_eq!(motor.soc.rcc_apb2pcenr & (1 << 4), 0, "IOPCEN must be gated off when PC13 is parked");

    // 1b. Let 250 ms quiet dwell elapse (~8,000 x 35 us = 280 ms) -> Phase-2 6 MHz HSE deep standby!
    assert!(!motor.step_app_ticks(8_000, 1_500));
    assert_eq!(motor.soc.sysclk_hz(), 12_000_000, "deep standby must switch SYSCLK -> 12 MHz HSE");
    assert_eq!(motor.soc.hclk_hz(), 6_000_000, "deep standby must set HPRE=/2 (6 MHz HCLK)");
    assert_eq!(motor.soc.pclk1_hz(), 6_000_000, "deep standby must set PPRE1=/1 (6 MHz USART3)");
    assert_eq!(motor.soc.rcc_ctlr & ((1 << 24) | 1), 0, "deep standby must keep PLLON=0 and HSION=0");
    assert_eq!(motor.soc.usart3_brr, 26, "deep standby must set USART3->BRR = 26 (0x1A, 230,769 baud)");
    assert_eq!(motor.soc.tim1_psc, 7, "deep standby must set TIM1->PSC = 7 (750 kHz CK_CNT)");
    assert_eq!(motor.soc.tim1_rptcr, 3, "deep standby must set TIM1->RPTCR = 3 (13.44 ms @ 6 MHz)");
    assert_eq!(
        motor.soc.rcc_apb2pcenr & ((1 << 4) | (1 << 9) | (1 << 10) | (1 << 12)),
        0,
        "deep standby must gate IOPC/ADC1/ADC2/SPI1 APB2 clocks off"
    );

    let wfi_0 = motor.cpu.wfi_count;
    let insn_0 = motor.cpu.insn_count;
    let irq41_0 = motor.soc.tim1_up_irq_count;
    let spi_0 = motor.soc.spi1_tx_bytes;
    let adc_0 = motor.soc.adc_jswstart_count;
    let pll_off_0 = motor.soc.pll_off_ticks;
    let clk6_0 = motor.soc.clock_6mhz_ticks;

    // 70,000 x 35 us = 2.45 seconds simulated wall clock (> 2.0 s IWDG timeout!) at 6 MHz HSE!
    assert!(
        !motor.step_app_ticks(70_000, 1_500),
        "IWDG must NEVER reset during 2.45 s 6 MHz HSE WFE standby!"
    );
    assert_eq!(motor.mode, McuMode::AppRunning);

    let d_wfi = motor.cpu.wfi_count - wfi_0;
    let d_insn = motor.cpu.insn_count - insn_0;
    let d_irq41 = motor.soc.tim1_up_irq_count - irq41_0;
    let d_spi = motor.soc.spi1_tx_bytes - spi_0;
    let d_adc = motor.soc.adc_jswstart_count - adc_0;
    let d_pll_off = motor.soc.pll_off_ticks - pll_off_0;
    let d_clk6 = motor.soc.clock_6mhz_ticks - clk6_0;

    assert_eq!(d_pll_off, 70_000, "PLL must remain 100% OFF throughout 2.45 s soak");
    assert_eq!(d_clk6, 70_000, "HCLK must remain 100% at 6 MHz HSE throughout 2.45 s soak");
    assert!(
        d_wfi >= 170,
        "expected >= 170 real RV32 WFE sleep entries at 13.44 ms cadence in 2.45 s, got {d_wfi}"
    );
    assert!(
        (170..=195).contains(&d_irq41),
        "expected ~182 TIM1_UP IRQs (384x decimated vs 70,000), got {d_irq41}"
    );
    assert!(
        (36..=56).contains(&d_spi),
        "expected ~44 SPI1 bytes (~11 encoder reads at 4.65 Hz vs 280,000 active!), got {d_spi}"
    );
    assert!(
        (9..=15).contains(&d_adc),
        "expected ~11 ADC scans (vs 70,000 active!), got {d_adc}"
    );
    assert!(
        d_insn < 300_000,
        "expected < 300k instructions over 2.45 s at 6 MHz HSE, got {d_insn}"
    );
    assert_eq!(motor.soc.tim1_bdtr, 0);
    assert!(!motor.soc.pb9_bridge_enabled());
    assert!(!motor.soc.apb1_overclock_violation);
    assert!(!motor.soc.usart3_baud_violation);
    assert!(!motor.soc.periph_clock_gate_violation);
    assert_eq!(motor.soc.usart3_ue_glitch_count, 0);

    // RS-485 19-channel 82-byte 0x08 telemetry, 0x0C faults, 0x06 param write+apply, AND 0x06 0xFD
    // live clock diag ALL respond cleanly AT 6 MHz HSE via DMA1_CH2 without waking the 144 MHz PLL!
    let dma_tx_before = motor.soc.dma1_ch2_tx_bytes;
    let mut get19 = vec![0x00, FUNC_GET];
    get19.extend(0x00u8..=0x12u8);
    let get19_rep = host_xfer_0x08_wait(&mut motor, 0x81, &get19, Some(FUNC_GET))
        .expect("19-ch 82 B 0x08 telemetry during 6 MHz HSE WFE standby");
    assert_eq!(get19_rep.payload.len(), 19 * 4);
    assert!(
        motor.soc.dma1_ch2_tx_bytes >= dma_tx_before + 82,
        "82 B telemetry reply must be sent via DMA1_Channel2"
    );
    let vbus = f32::from_le_bytes(get19_rep.payload[18 * 4..19 * 4].try_into().unwrap());
    assert!((23.5..=25.5).contains(&vbus), "unexpected standby Vbus {vbus}");

    let prot_rep = host_xfer_0x08_wait(&mut motor, 0x81, &[0x00, FUNC_PROTECTION, 0x0B], Some(FUNC_PROTECTION))
        .expect("0x0C fault poll during 6 MHz HSE standby");
    assert_eq!(prot_rep.status, 0);
    assert_eq!(&prot_rep.payload[..8], &[0u8; 8]);

    let mut wr_kp = vec![0x00, FUNC_SYS_PARAM, 0x01, 0x46];
    wr_kp.extend_from_slice(&300.0_f32.to_le_bytes());
    let _ = host_xfer_0x08_wait(&mut motor, 0x81, &wr_kp, Some(FUNC_SYS_PARAM))
        .expect("0x06 param write during 6 MHz HSE standby");
    let _ = host_xfer_0x08_wait(&mut motor, 0x81, &[0x00, FUNC_SYS_PARAM, 0x03], Some(FUNC_SYS_PARAM))
        .expect("0x06 param apply during 6 MHz HSE standby");

    let fd_rep = host_xfer_0x08_wait(
        &mut motor,
        0x81,
        &[0x00, FUNC_SYS_PARAM, 0x02, 0xFD],
        Some(FUNC_SYS_PARAM),
    )
    .expect("0x06 0xFD live clock diag during 6 MHz HSE standby");
    let fd_val = u16::from_le_bytes([fd_rep.payload[0], fd_rep.payload[1]]);
    assert_eq!(
        fd_val & 0x00FB,
        0x00FB,
        "real RV32 0xFD diag must report standby+6MHz+SWS_HSE+PLLOFF+BRR26+APB2_GATED+HSIOFF_HPRE2, got 0x{fd_val:04x}"
    );
    assert_eq!(fd_val >> 8, 1);
    assert_eq!(motor.soc.hclk_hz(), 6_000_000, "RS-485 polls must keep HCLK at 6 MHz and PLL OFF!");
    assert_eq!(motor.soc.rcc_ctlr & (1 << 24), 0, "PLLON must stay 0 after RS-485 polls!");

    // Assert PB5 falling edge -> EXTI5 wakes via VTF directly out of 6 MHz HSE into 144 MHz PLL!
    let vtf_before_exti = motor.cpu.vtf_dispatch_count;
    motor.soc.set_pb5_enable_low(true);
    assert!(!motor.step_app_ticks(2, 1_500));
    assert!(motor.cpu.vtf_dispatch_count > vtf_before_exti);
    assert_eq!(motor.soc.hclk_hz(), 144_000_000, "PB5 EXTI5 wake must restore 144 MHz PLL");
    assert_eq!(motor.soc.pclk1_hz(), 72_000_000);
    assert_eq!(motor.soc.usart3_brr, 313);
    assert_eq!(
        motor.soc.rcc_apb2pcenr & ((1 << 4) | (1 << 9) | (1 << 10) | (1 << 12)),
        (1 << 4) | (1 << 9) | (1 << 10) | (1 << 12),
        "PB5 EXTI5 wake must ungate IOPC/ADC1/ADC2/SPI1 clocks"
    );
    assert_eq!(
        (motor.soc.gpioc[1] >> 20) & 0xF,
        0b0011,
        "PB5 EXTI5 wake must restore PC13 to OUT_PP_50MHZ"
    );
    assert_eq!(
        motor.soc.tim1_psc, 0,
        "PB5 EXTI5 wake must immediately restore TIM1->PSC = 0"
    );
    assert_eq!(
        motor.soc.tim1_rptcr, 1,
        "PB5 EXTI5 wake must immediately restore TIM1->RPTCR = 1 (28.571 kHz)"
    );
    assert_ne!(motor.soc.adc1_ctlr2 & 1, 0, "ADC1 ADON must be ON after EXTI5 wake");
    assert_ne!(motor.soc.adc2_ctlr2 & 1, 0, "ADC2 ADON must be ON after EXTI5 wake");

    // Startup shunt probe + closed-loop motion + ACTIVE-MODE WFE sleep proof after 6 MHz -> 144 MHz wake!
    assert!(!motor.step_app_ticks_with_idle_limit(1_400, 4_000, 4_000));
    assert!(motor.soc.pb9_bridge_enabled(), "PB9 must energize after wake + shunt probe");
    assert_ne!(motor.soc.tim1_bdtr & (1 << 15), 0, "TIM1->BDTR.MOE must re-enable");
    let active_wfi_0 = motor.cpu.wfi_count;
    let active_insn_0 = motor.cpu.insn_count;
    let active_irq_0 = motor.soc.tim1_up_irq_count;
    motor.soc.set_pb8_dir(true);
    motor.step_app_ticks_with_idle_limit(4, 4_000, 4_000);
    motor.soc.inject_step_pulses(128);
    assert!(!motor.step_app_ticks_with_idle_limit(600, 4_000, 4_000));
    let active_d_wfi = motor.cpu.wfi_count - active_wfi_0;
    let active_d_insn = motor.cpu.insn_count - active_insn_0;
    let active_d_irq = motor.soc.tim1_up_irq_count - active_irq_0;
    assert!(
        active_d_wfi >= 595,
        "active 28.571 kHz FOC mode must sleep in WFE between 35 us ticks (got {active_d_wfi}/604, irqs={active_d_irq}, insns/tick={})",
        active_d_insn / 604
    );
    assert_eq!(motor.soc.hclk_hz(), 144_000_000, "active WFE must stay at 144 MHz PLL");
    assert!(motor.soc.pb9_bridge_enabled(), "active WFE must keep PB9 energized");

    let d_active = decode_k2foc_err_detail(
        &host_xfer_0x08_wait(&mut motor, 0x81, &[0x00, FUNC_ERR_DETAIL], Some(FUNC_ERR_DETAIL))
            .expect("0x13 after active WFE + motion"),
    )
    .unwrap();
    assert_eq!(d_active.shunt_probe, "passed");
    assert_eq!(d_active.error_code, 0, "unexpected fault after standby wake & active WFE: {d_active:?}");

    // M84 (PB5 = HIGH) drops PB9 + MOE immediately (Phase 1 RPTCR=63), then re-enters 6 MHz HSE after 250 ms!
    motor.soc.set_pb5_enable_low(false);
    assert!(!motor.step_app_ticks(2, 1_500));
    assert!(!motor.soc.pb9_bridge_enabled());
    assert_eq!(motor.soc.tim1_bdtr, 0);
    assert_eq!(motor.soc.tim1_psc, 0);
    assert_eq!(motor.soc.tim1_rptcr, 63);
    assert_eq!(motor.soc.adc1_ctlr2 & 1, 0);
    assert!(!motor.step_app_ticks(8_500, 1_500));
    assert_eq!(motor.soc.hclk_hz(), 6_000_000);
    assert_eq!(motor.soc.tim1_psc, 7);
    assert_eq!(motor.soc.tim1_rptcr, 3);
    assert!(!motor.soc.apb1_overclock_violation);
    assert!(!motor.soc.usart3_baud_violation);
    assert!(!motor.soc.periph_clock_gate_violation);
    assert_eq!(motor.soc.usart3_ue_glitch_count, 0);

    // 1c. Verify reversible `0x0B 0x00` DFU bootloader re-entry directly FROM 6 MHz HSE standby!
    let _ = motor.write_all(&build_frame(0x81, &[0x00, 0x0B, 0x00]).unwrap());
    assert_eq!(
        motor.mode,
        McuMode::Bootloader,
        "0x0B 0x00 DFU re-entry must work cleanly directly from 6 MHz HSE standby!"
    );
    probe_axis_023_ex(&mut motor, 0x81, false, 0x85, false)
        .expect("bootloader reachable after 0x0B 0x00 from 6 MHz HSE standby");

    // 2. Also verify real cross-compiled `k2foc-022-extruder.bin` enters 6 MHz HSE, survives 2.3 s
    //    IWDG soak, replies via DMA1_CH2 at 6 MHz, wakes via EXTI5 VTF, and sleeps in active WFE!
    let fw_022 = load_k2foc_bin(Variant::Extruder022).expect("load k2foc-022-extruder");
    let (id_22, cal_22) = build_factory_flash_pages(Variant::Extruder022, 223.69, [0x22; 8]);
    let mut ext = VirtualCh32Motor::new(
        Variant::Extruder022,
        PlantConfig::extruder_022(223.69),
        [0x5555_0001, 0x5555_0002, 0x5555_0003],
        id_22,
        cal_22,
        0x81,
    );
    flash_extruder_022(
        &mut ext,
        &fw_022,
        &Extruder022FlashOpts {
            enter_transparent: true,
            wait_boot_ms: 500,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 022");
    ext.step_app_ticks(260, 1_500);
    let ver = host_xfer_0x08_wait(&mut ext, 0x81, &[0x00, FUNC_VERSION], Some(FUNC_VERSION))
        .expect("022 confirm boot");
    assert_eq!(trimmed_ascii(&ver.payload), "k2foc_03_022");
    assert!(!ext.step_app_ticks(9_200, 1_500));
    assert_eq!(ext.soc.hclk_hz(), 6_000_000, "022 extruder must enter 6 MHz HSE deep standby");
    assert_eq!(ext.soc.rcc_ctlr & ((1 << 24) | 1), 0);
    assert_eq!(ext.soc.tim1_psc, 7);
    assert_eq!(ext.soc.tim1_rptcr, 3);
    assert_eq!(ext.soc.usart3_brr, 26);
    assert_eq!(ext.soc.rcc_apb2pcenr & (1 << 4), 0);

    let wfi_22 = ext.cpu.wfi_count;
    assert!(
        !ext.step_app_ticks(66_000, 1_500),
        "022 extruder must survive 2.31 s 6 MHz HSE WFE standby without IWDG reset"
    );
    assert!(ext.cpu.wfi_count - wfi_22 >= 160);
    assert_eq!(ext.soc.hclk_hz(), 6_000_000);
    assert_eq!(ext.soc.tim1_psc, 7);
    assert_eq!(ext.soc.tim1_rptcr, 3);
    assert_eq!(ext.soc.tim1_bdtr, 0);
    let fd_22 = host_xfer_0x08_wait(
        &mut ext,
        0x81,
        &[0x00, FUNC_SYS_PARAM, 0x02, 0xFD],
        Some(FUNC_SYS_PARAM),
    )
    .expect("022 0xFD diag at 6 MHz HSE");
    let fd_22_val = u16::from_le_bytes([fd_22.payload[0], fd_22.payload[1]]);
    assert_eq!(fd_22_val & 0x00FB, 0x00FB);
    assert_eq!(ext.soc.hclk_hz(), 6_000_000);
    assert!(ext.soc.dma1_ch2_tx_bytes > 0);
    assert!(ext.cpu.vtf_dispatch_count > 0);

    ext.soc.set_pb5_enable_low(true);
    assert!(!ext.step_app_ticks_with_idle_limit(1_400, 4_000, 4_000));
    assert_eq!(ext.soc.hclk_hz(), 144_000_000);
    assert_eq!(ext.soc.usart3_brr, 313);
    assert_eq!(ext.soc.tim1_psc, 0);
    assert_eq!(ext.soc.tim1_rptcr, 1);
    assert!(ext.soc.pb9_bridge_enabled());
    let ext_active_wfi_0 = ext.cpu.wfi_count;
    assert!(!ext.step_app_ticks_with_idle_limit(300, 4_000, 4_000));
    assert!(ext.cpu.wfi_count - ext_active_wfi_0 >= 295);
    assert!(!ext.soc.apb1_overclock_violation);
    assert!(!ext.soc.usart3_baud_violation);
    assert!(!ext.soc.periph_clock_gate_violation);
    assert_eq!(ext.soc.usart3_ue_glitch_count, 0);
}

#[test]
fn virtual_real_rv32_dynamic_rs485_baud_625k_1p25m_standby_and_deadman_revert() {
    let fw_023 = load_k2foc_bin(Variant::Axis023).expect("load k2foc-023-axis");
    let uuid = [0x4B, 0x32, 0x50, 0x81, 0xDE, 0xAD, 0xBE, 0xEF];
    let (id_page, cal_page) = build_factory_flash_pages(Variant::Axis023, 296.36, uuid);
    let mut motor = VirtualCh32Motor::new(
        Variant::Axis023,
        PlantConfig::axis_023(296.36),
        [0x7788_0001, 0x7788_0002, 0x7788_0003],
        id_page,
        cal_page,
        0x81,
    );
    let report = flash_axis_023(
        &mut motor,
        &fw_023,
        &Axis023FlashOpts {
            runtime_addr: 0x81,
            dfu_addr: 0x85,
            chunk_size: 128,
            enter_boot: false,
            verify_wake: true,
            allow_stock_rollback: false,
            dry_run: false,
        },
    )
    .expect("flash 023");
    assert!(report.ok && report.app_started);
    assert_eq!(motor.soc.usart3_brr, 313, "boots at 230,400 (BRR=313)");

    // 1. Broadcast promote 230.4k -> 625k (`BRR=115` @ 72 MHz PCLK1)
    let bcast_625 = build_frame(0xFF, &build_set_baud_payload(625_000).unwrap()).unwrap();
    motor.write_all(&bcast_625).unwrap();
    assert_eq!(motor.soc.hclk_hz(), 144_000_000);
    assert_eq!(motor.soc.usart3_brr, 115, "625k active BRR must be 115");

    // 2. Let 250 ms quiet dwell elapse -> must enter 12 MHz HSE standby (`HPRE=/1`, `PLLON=0`,
    //    `BRR=19`, `TIM1 PSC=15`, `RPTCR=3`, exact 13.44 ms cadence) and reply cleanly!
    assert!(!motor.step_app_ticks(9_500, 1_500));
    assert_eq!(motor.soc.sysclk_hz(), 12_000_000);
    assert_eq!(motor.soc.hclk_hz(), 12_000_000, "625k deep standby must run at 12 MHz HSE");
    assert_eq!(motor.soc.pclk1_hz(), 12_000_000);
    assert_eq!(motor.soc.rcc_ctlr & ((1 << 24) | 1), 0, "PLLON=0 & HSION=0 in 12 MHz standby");
    assert_eq!(motor.soc.usart3_brr, 19, "625k 12 MHz HSE standby BRR must be 19");
    assert_eq!(motor.soc.tim1_psc, 15, "12 MHz HSE standby must set TIM1->PSC = 15");
    assert_eq!(motor.soc.tim1_rptcr, 3, "12 MHz HSE standby must keep RPTCR = 3 (13.44 ms)");

    let clk12_0 = motor.soc.clock_12mhz_ticks;
    assert!(!motor.step_app_ticks(30_000, 1_500));
    assert_eq!(motor.soc.clock_12mhz_ticks - clk12_0, 30_000);

    let fd_625 = host_xfer_0x08_wait(
        &mut motor,
        0x81,
        &[0x00, FUNC_SYS_PARAM, 0x02, 0xFD],
        Some(FUNC_SYS_PARAM),
    )
    .expect("0xFD diag during 12 MHz HSE standby at 625k");
    let fd_val = u16::from_le_bytes([fd_625.payload[0], fd_625.payload[1]]);
    assert_eq!(
        fd_val & 0x00FB,
        0x007B,
        "12 MHz HSE standby 0xFD must set b0,b1,b3,b4,b5,b6 with b7=0 (HPRE=/1), got 0x{fd_val:04x}"
    );
    assert_eq!(motor.soc.hclk_hz(), 12_000_000, "RS-485 poll must keep 12 MHz HSE");

    // 3. EXTI5 wake from 12 MHz HSE restores 144 MHz PLL & BRR=115!
    motor.soc.set_pb5_enable_low(true);
    assert!(!motor.step_app_ticks(4, 1_500));
    assert_eq!(motor.soc.hclk_hz(), 144_000_000);
    assert_eq!(motor.soc.usart3_brr, 115);
    motor.soc.set_pb5_enable_low(false);
    assert!(!motor.step_app_ticks(10, 1_500));

    // 4. Unicast promote 625k -> 1.25M (`BRR=58`): replies at old baud, switches BRR=58, stays in
    //    144 MHz WFE standby (does NOT drop to 6/12 MHz HSE while at 1.25M)!
    let rep_1250 = host_xfer_0x08_wait(
        &mut motor,
        0x81,
        &build_set_baud_payload(1_250_000).unwrap(),
        Some(FUNC_SET_BAUD),
    )
    .expect("unicast 0x0D -> 1.25M reply");
    assert_eq!(rep_1250.payload, vec![0x02]);
    assert_eq!(motor.soc.usart3_brr, 58, "1.25M active BRR must be 58");
    assert!(!motor.step_app_ticks(15_000, 1_500));
    assert_eq!(
        motor.soc.hclk_hz(),
        144_000_000,
        "1.25M must stay in 144 MHz WFE standby (never underclock PLL below 72 MHz PCLK1!)"
    );
    assert_eq!(motor.soc.usart3_brr, 58);

    // 5. Valid peer frame (0x82) refreshes the 10.0 s deadman; then >10.0 s silence (290,000 ticks)
    //    auto-reverts BRR back to 230.4k AND drops cleanly into 6 MHz HSE deep standby (`BRR=26`)!
    assert!(!motor.step_app_ticks(160_000, 1_500));
    assert_eq!(motor.soc.usart3_brr, 58, "still 1.25M at ~6.1 s");
    let peer_82 = build_frame(0x82, &[0x00, FUNC_VERSION]).unwrap();
    motor.write_all(&peer_82).unwrap();
    assert!(!motor.step_app_ticks(160_000, 1_500));
    assert_eq!(motor.soc.usart3_brr, 58, "valid peer 0x82 frame must refresh 10 s deadman!");
    assert!(!motor.step_app_ticks(140_000, 1_500));
    assert_eq!(motor.soc.hclk_hz(), 6_000_000, "post-deadman revert must drop into 6 MHz HSE!");
    assert_eq!(motor.soc.usart3_brr, 26, "post-deadman 6 MHz HSE BRR must be 26 (230.4k)!");
    let ver_back = host_xfer_0x08_wait(&mut motor, 0x81, &[0x00, FUNC_VERSION], Some(FUNC_VERSION))
        .expect("0x81 responds cleanly at 230.4k after 10 s deadman auto-revert");
    assert_eq!(trimmed_ascii(&ver_back.payload), "k2foc_03_023");

    assert!(!motor.soc.apb1_overclock_violation);
    assert!(!motor.soc.usart3_baud_violation);
    assert!(!motor.soc.periph_clock_gate_violation);
    assert_eq!(motor.soc.usart3_ue_glitch_count, 0);
}
