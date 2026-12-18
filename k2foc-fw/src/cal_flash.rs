//! Read-only factory calibration (`0x0802_2C00`, `key = 0x024B`) and factory production
//! `dev_uuid` (`0x0802_2B00`, `magic = 0x5A5A` with `U_ID` fallback) decoders, plus the
//! `+0x200` (`0x0000_3200` / `0x0800_3200`) packed bootloader image header.

use k2foc_core::{
    abs_f32, BoardSpec, ELEC_RAD_PER_ENCODER_COUNT, FACTORY_CAL_FLASH_KEY,
};

use crate::pac::{
    ChipIo, FACTORY_IDENTITY_FLASH_ADDR, FACTORY_PARAM_FLASH_ADDR, UID_BASE_ADDR,
};

/// Packed `#pragma pack(1)` image metadata header at file offset `+0x200` (`0x0800_3200`).
///
/// Exact layout across all Creality K2 `C30` / `C03` / `G32` / `G30` RS485 & UART images:
/// - `[0x00..0x0C)`: `12`-byte ASCII version tag (returned verbatim by RS485 `opcode 0x0F`),
/// - `[0x0C..0x0E)`: `u16` little-endian image checksum tag (stamped post-objcopy),
/// - `[0x0E..0x12)`: `u32` little-endian unaligned exact `.bin` byte length (stamped post-objcopy),
/// - `[0x12..0x20)`: `14` zero padding bytes before code resumes at `+0x220`.
#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct PackedBootImageHeader {
    pub version_tag: [u8; 12],
    pub image_crc16_le: [u8; 2],
    pub image_len_le: [u8; 4],
    pub reserved_zero: [u8; 14],
}

impl PackedBootImageHeader {
    pub const fn new(version_tag: [u8; 12]) -> Self {
        Self {
            version_tag,
            image_crc16_le: [0u8; 2],
            image_len_le: [0u8; 4],
            reserved_zero: [0u8; 14],
        }
    }
}

// Exact byte offsets inside `0x0802_2C00` (verified from `FlashManager::RegisterParam` `0x68b0..0x7650`):
pub const CAL_OFF_PARAM_VERSION_U16: u32 = 0x000; // ID 0x00 = 0x024B
pub const CAL_OFF_BOOT_KEY_U16: u32 = 0x002; // ID 0x01 = 0x5B25
/// `ID 0x09` (`+0x018`): stored in `15-bit` `MT6826S` encoder counts (`0..655.36`, e.g. `482.09` on K2 Plus Y!),
/// NOT electrical degrees (`GetElecAngleRad` `0x0beea..0x0bf14`: `counts * (50 * 2*pi / 32768)`).
pub const CAL_OFF_ELEC_OFFSET_COUNTS_F32: u32 = 0x018;
pub const CAL_OFF_ELEC_OFFSET_DEG_F32: u32 = CAL_OFF_ELEC_OFFSET_COUNTS_F32; // Alias kept for test readability
pub const CAL_OFF_PHASE_INVERT_I16: u32 = 0x01C; // ID 0x0A (0 = normal, 1 = invert)
pub const CAL_OFF_STALL_MODE_U16: u32 = 0x020; // ID 0x0C
pub const CAL_OFF_STALL_CUR_A_F32: u32 = 0x022; // ID 0x0D
pub const CAL_OFF_STALL_POS_ERR_F32: u32 = 0x026; // ID 0x0E
pub const CAL_OFF_MOTION_DIR_F32: u32 = 0x02E; // ID 0x15 (+1.0 or -1.0)
pub const CAL_OFF_ELEC_ERR_DEG_F32: u32 = 0x036; // ID 0x19
pub const CAL_OFF_AMP_GAIN_F32: u32 = 0x03E; // ID 0x1C (20.0 V/V)
pub const CAL_OFF_R_SHUNT_OHM_F32: u32 = 0x042; // ID 0x1E (0.05 on 021/023, 0.02 on 022!)
pub const CAL_OFF_MOTOR_R_F32: u32 = 0x046; // ID 0x29
pub const CAL_OFF_MOTOR_L_F32: u32 = 0x04A; // ID 0x2A
pub const CAL_OFF_MOTOR_KE_F32: u32 = 0x04E; // ID 0x2B
pub const CAL_OFF_FLASH_CHECKSUM_U16: u32 = 0x100; // ID 0xE1 (u16 sum of halfwords excl 0x100)
pub const CAL_TOTAL_BYTES: u32 = 0x106; // 262 bytes across 77 registered params

// Factory production identity block at `0x0802_2B00`:
pub const ID_MAGIC_5A5A: u16 = 0x5A5A;
pub const ID_OFF_DEV_UUID_8B: u32 = 0x00C;
pub const ID_OFF_BYTESUM_U16: u32 = 0x08E;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoadedCalibration {
    pub valid_flash_page: bool,
    pub stored_shunt_mismatch: bool,
    /// Raw `ID 0x09` value stored in `0x0802_2C18` (`MT6826S` `15-bit` encoder counts, `0..655.36`).
    pub elec_offset_counts: f32,
    pub elec_offset_rad: f32,
    pub elec_offset_err_deg: f32,
    pub phase_order_invert: bool,
    pub motion_dir: f32,
    pub stored_r_shunt_ohm: f32,
    pub stored_amp_gain_v_v: f32,
    pub raw_flash_key: u16,
    pub expected_csum: u16,
    pub actual_csum: u16,
    pub dev_uuid: [u8; 8],
}

#[inline]
fn read_f32_le<IO: ChipIo>(io: &IO, addr: u32) -> f32 {
    // Factory calibration page `0x0802_2C00` is `#pragma pack(1)` (`0x02E`, `0x036`, `0x03E`,
    // `0x042` are 2-byte aligned, NOT 4-byte aligned). Assemble from two aligned `read_u16`
    // loads so QingKe V4F (`CH32V303`) never executes a misaligned `lw` / `flw` (`mcause = 4`).
    let lo = io.read_u16(addr) as u32;
    let hi = io.read_u16(addr + 2) as u32;
    f32::from_bits(lo | (hi << 16))
}

/// Read the `8-byte` `dev_uuid` from `0x0802_2B0C` when the `0x5A5A` magic + `0x8E`-byte sum
/// validate; otherwise deterministically fold the `CH32V303` `96-bit` silicon `U_ID` at
/// `0x1FFF_F7E8..0x1FFF_F7F4` so fresh bench chips still report a unique 8-byte UUID!
pub fn read_factory_or_uid_uuid<IO: ChipIo>(io: &IO) -> [u8; 8] {
    let magic = io.read_u16(FACTORY_IDENTITY_FLASH_ADDR);
    if magic == ID_MAGIC_5A5A {
        let mut sum: u16 = 0;
        let mut off = 0u32;
        while off < ID_OFF_BYTESUM_U16 {
            sum = sum.wrapping_add(io.read_u8(FACTORY_IDENTITY_FLASH_ADDR + off) as u16);
            off += 1;
        }
        let expected = io.read_u16(FACTORY_IDENTITY_FLASH_ADDR + ID_OFF_BYTESUM_U16);
        if sum == expected {
            let mut uuid = [0u8; 8];
            let mut i = 0usize;
            while i < 8 {
                uuid[i] = io.read_u8(FACTORY_IDENTITY_FLASH_ADDR + ID_OFF_DEV_UUID_8B + (i as u32));
                i += 1;
            }
            if uuid != [0xFF; 8] && uuid != [0x00; 8] {
                return uuid;
            }
        }
    }

    // Matches stock `mot0_023`/`mot0_022` (`0x04834` + `0x0f3a6..0x0f3ca`) verbatim:
    // copies raw `[U_ID[0], U_ID[1]]` little-endian bytes when `0x0802_2B00` is blank.
    let lo = io.read_u32(UID_BASE_ADDR).to_le_bytes();
    let hi = io.read_u32(UID_BASE_ADDR + 4).to_le_bytes();
    [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2], hi[3]]
}

/// Compute the `u16` halfword checksum over `0x0802_2C00 .. 0x0802_2D06` excluding `+0x100`
/// (`ID 0xE1` `flash_checksum`), matching `mot2_002_081` `FlashManager` (`0xa2d8..0xa3c6`).
pub fn compute_cal_page_halfword_checksum<IO: ChipIo>(io: &IO) -> u16 {
    let mut acc: u16 = 0;
    let mut off = 0u32;
    while off < CAL_TOTAL_BYTES {
        if off != CAL_OFF_FLASH_CHECKSUM_U16 {
            acc = acc.wrapping_add(io.read_u16(FACTORY_PARAM_FLASH_ADDR + off));
        }
        off += 2;
    }
    acc
}

/// Decode factory calibration from `0x0802_2C00` without ever writing or unlocking Flash.
///
/// Also cross-checks stored `driver_board_R_of_current_sample_ohm` (`+0x042`) against
/// `spec.r_shunt_ohm` (`0.05 Ω` on `021/023` vs `0.02 Ω` on `022`): if a `50 mΩ` build is
/// booted on a `20 mΩ` extruder board (or vice versa), `stored_shunt_mismatch = true` prevents
/// `PB9` from ever energizing the power stage!
pub fn load_factory_calibration<IO: ChipIo>(io: &IO, spec: &BoardSpec) -> LoadedCalibration {
    let dev_uuid = read_factory_or_uid_uuid(io);
    let key = io.read_u16(FACTORY_PARAM_FLASH_ADDR + CAL_OFF_PARAM_VERSION_U16);
    if key != FACTORY_CAL_FLASH_KEY {
        return LoadedCalibration {
            valid_flash_page: false,
            stored_shunt_mismatch: false,
            elec_offset_counts: 0.0,
            elec_offset_rad: 0.0,
            elec_offset_err_deg: 99.0,
            phase_order_invert: matches!(
                spec.variant,
                k2foc_core::BoardVariant::ExtruderPancake022
            ),
            motion_dir: 1.0,
            stored_r_shunt_ohm: spec.r_shunt_ohm,
            stored_amp_gain_v_v: spec.amp_gain_v_v,
            raw_flash_key: key,
            expected_csum: 0,
            actual_csum: 0,
            dev_uuid,
        };
    }

    let expected_csum = io.read_u16(FACTORY_PARAM_FLASH_ADDR + CAL_OFF_FLASH_CHECKSUM_U16);
    let actual_csum = compute_cal_page_halfword_checksum(io);
    let csum_ok = expected_csum == actual_csum;

    let raw_offset_counts =
        read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_ELEC_OFFSET_COUNTS_F32);
    let raw_err_deg = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_ELEC_ERR_DEG_F32);
    let raw_phase_inv = io.read_u16(FACTORY_PARAM_FLASH_ADDR + CAL_OFF_PHASE_INVERT_I16) as i16;
    let raw_dir = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_MOTION_DIR_F32);
    let raw_shunt = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_R_SHUNT_OHM_F32);
    let raw_gain = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_AMP_GAIN_F32);

    let finite_ok = raw_offset_counts.is_finite()
        && raw_err_deg.is_finite()
        && abs_f32(raw_offset_counts) <= 720.0
        && abs_f32(raw_err_deg) <= 15.0;

    let stored_shunt = if raw_shunt.is_finite() && raw_shunt > 0.005 && raw_shunt < 0.50 {
        raw_shunt
    } else {
        spec.r_shunt_ohm
    };
    let stored_gain = if raw_gain.is_finite() && raw_gain > 1.0 && raw_gain < 200.0 {
        raw_gain
    } else {
        spec.amp_gain_v_v
    };
    let shunt_mismatch = abs_f32(stored_shunt - spec.r_shunt_ohm) > 0.008;
    let motion_dir = if raw_dir.is_finite() && raw_dir < -0.5 {
        -1.0
    } else {
        1.0
    };
    let elec_offset_counts = if finite_ok { raw_offset_counts } else { 0.0 };

    LoadedCalibration {
        valid_flash_page: csum_ok && finite_ok,
        stored_shunt_mismatch: shunt_mismatch,
        elec_offset_counts,
        elec_offset_rad: elec_offset_counts * ELEC_RAD_PER_ENCODER_COUNT,
        elec_offset_err_deg: if raw_err_deg.is_finite() {
            raw_err_deg
        } else {
            99.0
        },
        phase_order_invert: raw_phase_inv != 0,
        motion_dir,
        stored_r_shunt_ohm: stored_shunt,
        stored_amp_gain_v_v: stored_gain,
        raw_flash_key: key,
        expected_csum,
        actual_csum,
        dev_uuid,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pac::SimCh32v303Io;
    use k2foc_core::BoardVariant;

    #[test]
    fn packed_header_uid_fallback_and_corrupt_cal_page_edges() {
        let hdr = PackedBootImageHeader::new(*b"k2foc_03_023");
        let tag = hdr.version_tag;
        assert_eq!(&tag, b"k2foc_03_023");

        // 1. Blank flash (no `0x5A5A`, no `0x024B`): falls back to 96-bit silicon `U_ID` & safe variant defaults
        let mut io = SimCh32v303Io::new();
        io.flash_identity_2b00 = [0xFF; 256];
        io.flash_cal_2c00 = [0xFF; 1024];
        let spec_022 = BoardSpec::for_variant(BoardVariant::ExtruderPancake022);
        let cal_blank = load_factory_calibration(&io, &spec_022);
        assert!(!cal_blank.valid_flash_page);
        assert!(!cal_blank.stored_shunt_mismatch);
        assert!(cal_blank.phase_order_invert);
        assert_ne!(cal_blank.dev_uuid, [0xFF; 8]);
        assert_ne!(cal_blank.dev_uuid, [0x00; 8]);

        // 2. Identity block with `0x5A5A` magic but corrupt byte-sum also falls back cleanly to `U_ID`
        io.flash_identity_2b00[0..2].copy_from_slice(&ID_MAGIC_5A5A.to_le_bytes());
        io.flash_identity_2b00[12..20].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        io.flash_identity_2b00[0x8E..0x90].copy_from_slice(&0xDEADu16.to_le_bytes());
        assert_eq!(read_factory_or_uid_uuid(&io), cal_blank.dev_uuid);

        // 3. Calibration page with `0x024B` key, negative `motion_dir = -1.0`, NaN `err_deg` & out-of-range gain/shunt
        let spec_023 = BoardSpec::for_variant(BoardVariant::Nema17Axis023);
        io.flash_identity_2b00.fill(0);
        io.flash_identity_2b00[0..2].copy_from_slice(&ID_MAGIC_5A5A.to_le_bytes());
        io.flash_identity_2b00[0x0C..0x14].copy_from_slice(&[9, 8, 7, 6, 5, 4, 3, 2]);
        let bsum: u16 = io.flash_identity_2b00[..0x8E]
            .iter()
            .fold(0u16, |a, &b| a.wrapping_add(b as u16));
        io.flash_identity_2b00[0x8E..0x90].copy_from_slice(&bsum.to_le_bytes());

        io.flash_cal_2c00.fill(0);
        io.flash_cal_2c00[0..2].copy_from_slice(&FACTORY_CAL_FLASH_KEY.to_le_bytes());
        io.flash_cal_2c00[0x18..0x1C].copy_from_slice(&210.0f32.to_le_bytes());
        io.flash_cal_2c00[0x1C..0x1E].copy_from_slice(&1u16.to_le_bytes());
        io.flash_cal_2c00[0x2E..0x32].copy_from_slice(&(-1.0f32).to_le_bytes());
        io.flash_cal_2c00[0x36..0x3A].copy_from_slice(&f32::NAN.to_le_bytes());
        io.flash_cal_2c00[0x3E..0x42].copy_from_slice(&0.0f32.to_le_bytes());
        io.flash_cal_2c00[0x42..0x46].copy_from_slice(&9.9f32.to_le_bytes());
        let cal_nan = load_factory_calibration(&io, &spec_023);
        assert!(!cal_nan.valid_flash_page);
        assert_eq!(cal_nan.motion_dir, -1.0);
        assert_eq!(cal_nan.elec_offset_counts, 0.0);
        assert_eq!(cal_nan.elec_offset_err_deg, 99.0);
        assert_eq!(cal_nan.stored_amp_gain_v_v, spec_023.amp_gain_v_v);
        assert_eq!(cal_nan.stored_r_shunt_ohm, spec_023.r_shunt_ohm);
        assert_eq!(cal_nan.dev_uuid, [9, 8, 7, 6, 5, 4, 3, 2]);

        // 4. Valid `0x5A5A` + valid byte-sum with all-zero UUID falls back to raw `[U_ID[0], U_ID[1]]`;
        //    real K2 Plus `Y = +482.09` (> 360) and `Z = -74.39` (< 0) MT6826S count offsets validate cleanly!
        io.flash_identity_2b00.fill(0);
        io.flash_identity_2b00[0..2].copy_from_slice(&ID_MAGIC_5A5A.to_le_bytes());
        let zsum: u16 = io.flash_identity_2b00[..0x8E]
            .iter()
            .fold(0u16, |a, &b| a.wrapping_add(b as u16));
        io.flash_identity_2b00[0x8E..0x90].copy_from_slice(&zsum.to_le_bytes());
        assert_eq!(read_factory_or_uid_uuid(&io), cal_blank.dev_uuid);

        for counts in [482.0904_f32, -74.3902_f32, 223.6904_f32] {
            io.flash_cal_2c00.fill(0);
            io.flash_cal_2c00[0..2].copy_from_slice(&FACTORY_CAL_FLASH_KEY.to_le_bytes());
            io.flash_cal_2c00[0x18..0x1C].copy_from_slice(&counts.to_le_bytes());
            io.flash_cal_2c00[0x2E..0x32].copy_from_slice(&1.0f32.to_le_bytes());
            io.flash_cal_2c00[0x36..0x3A].copy_from_slice(&0.18f32.to_le_bytes());
            io.flash_cal_2c00[0x3E..0x42].copy_from_slice(&20.0f32.to_le_bytes());
            io.flash_cal_2c00[0x42..0x46].copy_from_slice(&0.05f32.to_le_bytes());
            let cs = compute_cal_page_halfword_checksum(&io);
            io.flash_cal_2c00[0x100..0x102].copy_from_slice(&cs.to_le_bytes());
            let cal_real = load_factory_calibration(&io, &spec_023);
            assert!(cal_real.valid_flash_page);
            assert!((cal_real.elec_offset_rad - counts * ELEC_RAD_PER_ENCODER_COUNT).abs() < 1.0e-5);
        }
    }
}
