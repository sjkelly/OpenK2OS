//! Compile-time RFC 1950 zlib generator for `k2mcu-core` Klipper `identify` dictionaries.
//!
//! Uses a self-contained, deterministic pure-Rust LZ77 + fixed-Huffman DEFLATE + Adler-32
//! compressor (zero external build dependencies) so both `MainGd32f303xe` (`mcu0`) and
//! `NozzleGd32f303xb` (`noz0`) carry authentic ~3 KiB zlib dictionaries in Flash.

use std::env;
use std::fs;
use std::path::PathBuf;

fn build_dict_json(is_nozzle: bool) -> String {
    let mcu_name = if is_nozzle { "gd32f303xb" } else { "gd32f303xe" };
    let initial_pins = if is_nozzle {
        "!PB1,!PB3,!PB8,!PB15"
    } else {
        "!PB1,!PB2,!PB3,!PB4,!PA0,PB0,PA12,!PC8,!PC12"
    };
    let adc_err = if is_nozzle {
        "noz0 ADC out of range"
    } else {
        "mcu0 ADC out of range"
    };
    let pin_enum = if is_nozzle {
        r#"{"ADC_TEMPERATURE":254,"PA0":[0,16],"PB0":[16,16],"PC0":[32,16]}"#
    } else {
        r#"{"ADC_TEMPERATURE":254,"PA0":[0,16],"PB0":[16,16],"PC0":[32,16],"PD0":[48,16]}"#
    };
    let version = if is_nozzle {
        "k2mcu-fw-0.1.2-noz0-gd32f303xb-k2nz_001_002"
    } else {
        "k2mcu-fw-0.1.2-mcu0-gd32f303xe-k2mc_001_002"
    };

    format!(
        concat!(
            r#"{{"build_versions":"rustc k2mcu-fw thumbv7em-none-eabi","#,
            r#""commands":{{"#,
            r#""allocate_oids count=%c":8,"#,
            r#""buttons_ack oid=%c count=%c":68,"#,
            r#""buttons_add oid=%c pos=%c pin=%u pull_up=%c":70,"#,
            r#""buttons_query oid=%c clock=%u rest_ticks=%u retransmit_count=%c invert=%c":69,"#,
            r#""clear_shutdown":2,"#,
            r#""config_analog_in oid=%c pin=%u":51,"#,
            r#""config_buttons oid=%c button_count=%c":71,"#,
            r#""config_counter oid=%c pin=%u pull_up=%c":67,"#,
            r#""config_digital_out oid=%c pin=%u value=%c default_value=%c max_duration=%u":24,"#,
            r#""config_endstop oid=%c pin=%c pull_up=%c":33,"#,
            r#""config_fancheck oid=%c fan_num=%c fan0_pin=%c pull_up0=%c fan1_pin=%c pull_up1=%c fan2_pin=%c pull_up2=%c fan3_pin=%c pull_up3=%c fan4_pin=%c pull_up4=%c":19,"#,
            r#""config_lis2dw oid=%c spi_oid=%c":63,"#,
            r#""config_prtouch_apax oid=%c oid_estp=%c":40,"#,
            r#""config_prtouch_pres oid=%c idx=%c swp_pin=%u clk_pin=%u sdo_pin=%u":49,"#,
            r#""config_prtouch_step oid=%c oid_xstp=%u oid_ystp=%u oid_zstp=%u swp_pin=%u":45,"#,
            r#""config_spi oid=%c pin=%u cs_active_high=%c":57,"#,
            r#""config_spi_shutdown oid=%c spi_oid=%c shutdown_msg=%*s":52,"#,
            r#""config_spi_without_cs oid=%c":56,"#,
            r#""config_stepper oid=%c step_pin=%c dir_pin=%c invert_step=%c step_pulse_ticks=%u":30,"#,
            r#""config_thermocouple oid=%c spi_oid=%c thermocouple_type=%c":59,"#,
            r#""config_tmcuart oid=%c rx_pin=%u pull_up=%c tx_pin=%u bit_time=%u":65,"#,
            r#""config_transparent oid=%c":74,"#,
            r#""config_trsync oid=%c":37,"#,
            r#""config_z_align oid=%c":17,"#,
            r#""config_z_align_add oid=%c z_indx=%c zs_pin=%c zd_pin=%c zd_up=%c zes_pin=%c zes_untrig=%c":16,"#,
            r#""cont_prtouch_step oid=%c":41,"#,
            r#""debug_nop":9,"#,
            r#""debug_ping data=%*s":10,"#,
            r#""debug_read order=%c addr=%u":12,"#,
            r#""debug_write order=%c addr=%u val=%u":11,"#,
            r#""emergency_stop":3,"#,
            r#""endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c":32,"#,
            r#""endstop_query_state oid=%c":31,"#,
            r#""finalize_config crc=%u":6,"#,
            r#""get_clock":5,"#,
            r#""get_config":7,"#,
            r#""get_uptime":4,"#,
            r#""identify offset=%u count=%c":1,"#,
            r#""query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u min_value=%hu max_value=%hu range_check_count=%c":50,"#,
            r#""query_counter oid=%c clock=%u poll_ticks=%u sample_ticks=%u":66,"#,
            r#""query_fancheck oid=%c which_fan=%c":18,"#,
            r#""query_finetuning oid=%c enable=%c speed=%u maxDist=%u filterCnt=%c":13,"#,
            r#""query_gpio_status oid=%c gpio_pin=%c":75,"#,
            r#""query_lis2dw oid=%c clock=%u rest_ticks=%u":62,"#,
            r#""query_lis2dw_status oid=%c":61,"#,
            r#""query_thermocouple oid=%c clock=%u rest_ticks=%u min_value=%u max_value=%u max_invalid_count=%c":58,"#,
            r#""query_z_align oid=%c enable=%c quickSpeed=%u slowSpeed=%u risingDist=%u filterCnt=%c safeDist=%u":14,"#,
            r#""queue_digital_out oid=%c clock=%u on_ticks=%u":22,"#,
            r#""queue_step oid=%c interval=%u count=%hu add=%hi":29,"#,
            r#""read_prtouch_pres oid=%c is_src=%c ch=%c idx=%c len=%c":46,"#,
            r#""read_prtouch_step oid=%c idx=%c len=%c":42,"#,
            r#""reset":72,"#,
            r#""reset_step_clock oid=%c clock=%u":27,"#,
            r#""set_digital_out pin=%u value=%c":20,"#,
            r#""set_digital_out_pwm_cycle oid=%c cycle_ticks=%u":23,"#,
            r#""set_next_step_dir oid=%c dir=%c":28,"#,
            r#""spi_send oid=%c data=%*s":53,"#,
            r#""spi_set_bus oid=%c spi_bus=%u mode=%u rate=%u":55,"#,
            r#""spi_set_software_bus oid=%c miso_pin=%u mosi_pin=%u sclk_pin=%u mode=%u rate=%u":60,"#,
            r#""spi_transfer oid=%c data=%*s":54,"#,
            r#""start_prtouch_apax oid=%c cfg_regs=%c acq_tick=%u":39,"#,
            r#""start_prtouch_pres oid=%c cfg_regs=%c acq_tick=%u ned_tftr=%c ned_hftr=%c ned_lftr=%u min_hold=%i max_hold=%i add_hold=%i lmt_dead=%u":48,"#,
            r#""start_prtouch_step oid=%c aqc_tick=%u":44,"#,
            r#""stepper_get_position oid=%c":26,"#,
            r#""stepper_stop_on_trigger oid=%c trsync_oid=%c":25,"#,
            r#""stop_prtouch_apax oid=%c":38,"#,
            r#""stop_prtouch_pres oid=%c sta_swap=%c":47,"#,
            r#""stop_prtouch_step oid=%c":43,"#,
            r#""tmcuart_send oid=%c write=%*s read=%c":64,"#,
            r#""transparent_send oid=%c write=%*s timeout_ms=%u":73,"#,
            r#""trsync_set_timeout oid=%c clock=%u":35,"#,
            r#""trsync_start oid=%c report_clock=%u report_ticks=%u expire_reason=%c":36,"#,
            r#""trsync_trigger oid=%c reason=%c":34,"#,
            r#""update_digital_out oid=%c value=%c":21,"#,
            r#""z_align_force_stop oid=%c":15"#,
            r#"}},"#,
            r#""config":{{"#,
            r#""ADC_MAX":4095,"#,
            r#""CLOCK_FREQ":120000000,"#,
            r#""INITIAL_PINS":"{initial_pins}","#,
            r#""MCU":"{mcu_name}","#,
            r#""RECEIVE_WINDOW":384,"#,
            r#""RESERVE_PINS_serial":"PA2,PA3","#,
            r#""SERIAL_BAUD":1250000,"#,
            r#""STATS_SUMSQ_BASE":256,"#,
            r#""STEPPER_BOTH_EDGE":1"#,
            r#"}},"#,
            r#""enumerations":{{"#,
            r#""pin":{pin_enum},"#,
            r#""static_string_id":{{"#,
            r#""Already finalized":12,"#,
            r#""Can not set soft pwm cycle ticks while updates pending":24,"#,
            r#""Can't add signal that is already active":29,"#,
            r#""Can't assign oid":10,"#,
            r#""Can't reset time when stepper active":26,"#,
            r#""Command parser error":6,"#,
            r#""Command request":7,"#,
            r#""Invalid buttons retransmit count":35,"#,
            r#""Invalid command":4,"#,
            r#""Invalid count parameter":27,"#,
            r#""Invalid move request size":13,"#,
            r#""Invalid oid type":11,"#,
            r#""Invalid spi config":31,"#,
            r#""Invalid thermocouple chip type":33,"#,
            r#""Max of 8 buttons":37,"#,
            r#""Message encode error":5,"#,
            r#""Missed scheduling of next digital out event":25,"#,
            r#""Move queue overflow":14,"#,
            r#""Not a valid ADC pin":44,"#,
            r#""Not an input pin":40,"#,
            r#""Rescheduled timer in the past":43,"#,
            r#""Scheduled digital out event will exceed max_duration":23,"#,
            r#""Set button past maximum button count":36,"#,
            r#""Shutdown cleared when not shutdown":2,"#,
            r#""Stepper too far in past":28,"#,
            r#""The fan number is more than USR_EXTRAS_FAN_MAX":21,"#,
            r#""The stepper number is more than USR_EXTRAS_Z_ALIGN_STEPPER_NUM":19,"#,
            r#""Thermocouple reader fault":32,"#,
            r#""alloc_chunk failed":16,"#,
            r#""alloc_chunks failed":15,"#,
            r#""args[1] is invalid":20,"#,
            r#""config_reset only available when shutdown":8,"#,
            r#""data is too long":38,"#,
            r#""gpio initialize fail":42,"#,
            r#""{adc_err}":30,"#,
            r#""not an output pin":41,"#,
            r#""oids already allocated":9,"#,
            r#""query_finetuning speed and distance are invalid":17,"#,
            r#""query_z_align speed and distance are invalid":18,"#,
            r#""sentinel timer called":3,"#,
            r#""tmcuart data too large":34,"#,
            r#""update_digital_out not valid with active queue":22,"#,
            r#""watchdog initialize fail":39"#,
            r#"}},"#,
            r#""thermocouple_type":{{"MAX31855":0,"MAX31856":1,"MAX31865":2,"MAX6675":3}}"#,
            r#"}},"#,
            r#""output":{{}},"#,
            r#""responses":{{"#,
            r#""ack_prtouch oid=%c err=%c expar0=%u expar1=%u":95,"#,
            r#""analog_in_state oid=%c next_clock=%u value=%hu":-29,"#,
            r#""buttons_state oid=%c ack_count=%c state=%*s":-22,"#,
            r#""clock clock=%u":83,"#,
            r#""config is_config=%c crc=%u is_shutdown=%c move_count=%hu":84,"#,
            r#""counter_state oid=%c next_clock=%u count=%u count_clock=%u":-23,"#,
            r#""debug_result val=%u":87,"#,
            r#""endstop_state oid=%c homing=%c next_clock=%u pin_value=%c":92,"#,
            r#""fakeshutdown clock=%u static_string_id=%hu":77,"#,
            r#""fan_status oid=%c fan0_speed=%u fan1_speed=%u fan2_speed=%u fan3_speed=%u fan4_speed=%u":90,"#,
            r#""finetuning_status oid=%c flag=%i steps=%u":88,"#,
            r#""gpio_status oid=%c status=%c":-20,"#,
            r#""identify_response offset=%u data=%.*s":0,"#,
            r#""is_shutdown static_string_id=%hu":78,"#,
            r#""lis2dw_data oid=%c sequence=%hu data=%*s":-25,"#,
            r#""lis2dw_status oid=%c clock=%u query_ticks=%u next_sequence=%hu buffered=%c fifo=%c limit_count=%hu":-26,"#,
            r#""pong data=%*s":86,"#,
            r#""resault_prtouch_apax oid=%c ch=%c len=%c ticks=%.*s datas=%.*s espds=%.*s":94,"#,
            r#""resault_prtouch_pres oid=%c tri_chxs=%c buf_len=%c ch=%c idx=%c len=%c ticks=%.*s datas=%.*s":-30,"#,
            r#""resault_prtouch_step oid=%c buf_len=%c idx=%c len=%c ticks=%.*s datas=%.*s":-31,"#,
            r#""resault_prtouch_step_cnt oid=%c cnt_x=%i cnt_y=%i cnt_z=%i":-32,"#,
            r#""shutdown clock=%u static_string_id=%hu":79,"#,
            r#""spi_transfer_response oid=%c response=%*s":-28,"#,
            r#""starting":76,"#,
            r#""stats count=%u sum=%u sumsq=%u":81,"#,
            r#""stepper_position oid=%c pos=%i":91,"#,
            r#""thermocouple_result oid=%c next_clock=%u value=%u fault=%c":-27,"#,
            r#""tmcuart_response oid=%c read=%*s":-24,"#,
            r#""transparent_response oid=%c read=%*s":-21,"#,
            r#""trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u":93,"#,
            r#""uptime high=%u clock=%u":82,"#,
            r#""z_align_status oid=%c flag=%i deltaError1=%i":89"#,
            r#"}},"#,
            r#""version":"{version}"}}"#
        ),
        initial_pins = initial_pins,
        mcu_name = mcu_name,
        pin_enum = pin_enum,
        adc_err = adc_err,
        version = version,
    )
}

// --- Pure-Rust RFC 1950 zlib (LZ77 + fixed Huffman DEFLATE, zero dependencies) ---

struct BitWriter {
    bytes: Vec<u8>,
    cur: u32,
    nbits: u8,
}

impl BitWriter {
    fn new() -> Self {
        Self {
            bytes: Vec::new(),
            cur: 0,
            nbits: 0,
        }
    }

    fn write_bits_lsb(&mut self, val: u32, count: u8) {
        self.cur |= val << self.nbits;
        self.nbits += count;
        while self.nbits >= 8 {
            self.bytes.push((self.cur & 0xFF) as u8);
            self.cur >>= 8;
            self.nbits -= 8;
        }
    }

    fn write_bits_msb(&mut self, val: u32, count: u8) {
        for i in (0..count).rev() {
            self.write_bits_lsb((val >> i) & 1, 1);
        }
    }

    fn write_fixed_litlen(&mut self, sym: u16) {
        match sym {
            0..=143 => self.write_bits_msb(0b0011_0000 + (sym as u32), 8),
            144..=255 => self.write_bits_msb(0b1_1001_0000 + ((sym - 144) as u32), 9),
            256..=279 => self.write_bits_msb((sym - 256) as u32, 7),
            280..=287 => self.write_bits_msb(0b1100_0000 + ((sym - 280) as u32), 8),
            _ => unreachable!(),
        }
    }

    fn finish(mut self) -> Vec<u8> {
        if self.nbits > 0 {
            self.bytes.push((self.cur & 0xFF) as u8);
        }
        self.bytes
    }
}

const LEN_BASE: [u16; 29] = [
    3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27, 31, 35, 43, 51, 59, 67, 83, 99, 115, 131,
    163, 195, 227, 258,
];
const LEN_EXTRA: [u8; 29] = [
    0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0,
];
const DIST_BASE: [u16; 30] = [
    1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129, 193, 257, 385, 513, 769, 1025, 1537,
    2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577,
];
const DIST_EXTRA: [u8; 30] = [
    0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13,
    13,
];

fn encode_length(bw: &mut BitWriter, length: usize) {
    let len = length as u16;
    for i in (0..LEN_BASE.len()).rev() {
        if len >= LEN_BASE[i] {
            bw.write_fixed_litlen(257 + i as u16);
            if LEN_EXTRA[i] > 0 {
                bw.write_bits_lsb((len - LEN_BASE[i]) as u32, LEN_EXTRA[i]);
            }
            return;
        }
    }
    unreachable!();
}

fn encode_dist(bw: &mut BitWriter, dist: usize) {
    let d = dist as u16;
    for i in (0..DIST_BASE.len()).rev() {
        if d >= DIST_BASE[i] {
            bw.write_bits_msb(i as u32, 5);
            if DIST_EXTRA[i] > 0 {
                bw.write_bits_lsb((d - DIST_BASE[i]) as u32, DIST_EXTRA[i]);
            }
            return;
        }
    }
    unreachable!();
}

fn adler32(data: &[u8]) -> u32 {
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &b in data {
        s1 = (s1 + b as u32) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    (s2 << 16) | s1
}

fn zlib_compress_fixed(data: &[u8]) -> Vec<u8> {
    let mut bw = BitWriter::new();
    // BFINAL=1, BTYPE=01 (fixed Huffman)
    bw.write_bits_lsb(1, 1);
    bw.write_bits_lsb(1, 2);

    let mut pos = 0usize;
    while pos < data.len() {
        let mut best_len = 0usize;
        let mut best_dist = 0usize;
        let win_start = pos.saturating_sub(32768);
        let max_match = (data.len() - pos).min(258);
        if max_match >= 3 {
            let mut scan = pos;
            while scan > win_start {
                scan -= 1;
                if data[scan] == data[pos]
                    && data[scan + 1] == data[pos + 1]
                    && data[scan + 2] == data[pos + 2]
                {
                    let mut l = 3usize;
                    while l < max_match && data[scan + l] == data[pos + l] {
                        l += 1;
                    }
                    if l > best_len {
                        best_len = l;
                        best_dist = pos - scan;
                        if best_len == max_match {
                            break;
                        }
                    }
                }
            }
        }
        if best_len >= 3 {
            encode_length(&mut bw, best_len);
            encode_dist(&mut bw, best_dist);
            pos += best_len;
        } else {
            bw.write_fixed_litlen(data[pos] as u16);
            pos += 1;
        }
    }
    bw.write_fixed_litlen(256); // End of block
    let deflated = bw.finish();

    let mut out = Vec::with_capacity(2 + deflated.len() + 4);
    out.push(0x78); // CMF: deflate, 32K window
    out.push(0x9C); // FLG: default level, FCHECK valid ((0x789C % 31) == 0)
    out.extend_from_slice(&deflated);
    out.extend_from_slice(&adler32(data).to_be_bytes());
    out
}

fn format_byte_array(name: &str, data: &[u8]) -> String {
    let mut s = format!("pub const {name}: &[u8] = &[\n");
    for chunk in data.chunks(16) {
        s.push_str("    ");
        for b in chunk {
            s.push_str(&format!("0x{b:02x}, "));
        }
        s.push('\n');
    }
    s.push_str("];\n");
    s
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("OUT_DIR"));

    let main_json = build_dict_json(false);
    let noz_json = build_dict_json(true);
    let main_zlib = zlib_compress_fixed(main_json.as_bytes());
    let noz_zlib = zlib_compress_fixed(noz_json.as_bytes());

    let mut code = String::new();
    code.push_str(&format_byte_array("MAIN_IDENTIFY_ZLIB", &main_zlib));
    code.push_str(&format_byte_array("NOZZLE_IDENTIFY_ZLIB", &noz_zlib));
    code.push_str(&format!(
        "pub const MAIN_IDENTIFY_JSON_LEN: usize = {};\n",
        main_json.len()
    ));
    code.push_str(&format!(
        "pub const NOZZLE_IDENTIFY_JSON_LEN: usize = {};\n",
        noz_json.len()
    ));
    fs::write(out_dir.join("identify_dicts.rs"), code).expect("write identify_dicts.rs");
}
