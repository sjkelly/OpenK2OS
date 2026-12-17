//! Read-only factory calibration (`0x0802_2C00`, `key = 0x024B`) and factory production
//! `dev_uuid` (`0x0802_2B00`, `magic = 0x5A5A` with `U_ID` fallback) decoders, plus the
//! `+0x200` (`0x0000_3200` / `0x0800_3200`) packed bootloader image header.

use core::f32::consts::PI;

use k2foc_core::{abs_f32, BoardSpec, FACTORY_CAL_FLASH_KEY};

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
pub const CAL_OFF_ELEC_OFFSET_DEG_F32: u32 = 0x018; // ID 0x09 (degrees 0..360!)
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
    pub elec_offset_deg: f32,
    pub elec_offset_rad: f32,
    pub elec_offset_err_deg: f32,
    pub phase_order_invert: bool,
    pub motion_dir: f32,
    pub stored_r_shunt_ohm: f32,
    pub stored_amp_gain_v_v: f32,
    pub dev_uuid: [u8; 8],
}

#[inline]
fn read_f32_le<IO: ChipIo>(io: &IO, addr: u32) -> f32 {
    f32::from_bits(io.read_u32(addr))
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

    let w0 = io.read_u32(UID_BASE_ADDR);
    let w1 = io.read_u32(UID_BASE_ADDR + 4);
    let w2 = io.read_u32(UID_BASE_ADDR + 8);
    let lo = (w0 ^ w2.rotate_left(13)).to_le_bytes();
    let hi = (w1 ^ w2.rotate_right(7)).to_le_bytes();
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
            elec_offset_deg: 0.0,
            elec_offset_rad: 0.0,
            elec_offset_err_deg: 99.0,
            phase_order_invert: matches!(
                spec.variant,
                k2foc_core::BoardVariant::ExtruderPancake022
            ),
            motion_dir: 1.0,
            stored_r_shunt_ohm: spec.r_shunt_ohm,
            stored_amp_gain_v_v: spec.amp_gain_v_v,
            dev_uuid,
        };
    }

    let expected_csum = io.read_u16(FACTORY_PARAM_FLASH_ADDR + CAL_OFF_FLASH_CHECKSUM_U16);
    let actual_csum = compute_cal_page_halfword_checksum(io);
    let csum_ok = expected_csum == actual_csum;

    let raw_offset_deg = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_ELEC_OFFSET_DEG_F32);
    let raw_err_deg = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_ELEC_ERR_DEG_F32);
    let raw_phase_inv = io.read_u16(FACTORY_PARAM_FLASH_ADDR + CAL_OFF_PHASE_INVERT_I16) as i16;
    let raw_dir = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_MOTION_DIR_F32);
    let raw_shunt = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_R_SHUNT_OHM_F32);
    let raw_gain = read_f32_le(io, FACTORY_PARAM_FLASH_ADDR + CAL_OFF_AMP_GAIN_F32);

    let finite_ok = raw_offset_deg.is_finite()
        && raw_err_deg.is_finite()
        && abs_f32(raw_offset_deg) <= 720.0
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
    let elec_offset_deg = if finite_ok { raw_offset_deg } else { 0.0 };

    LoadedCalibration {
        valid_flash_page: csum_ok && finite_ok,
        stored_shunt_mismatch: shunt_mismatch,
        elec_offset_deg,
        elec_offset_rad: elec_offset_deg * (PI / 180.0),
        elec_offset_err_deg: if raw_err_deg.is_finite() {
            raw_err_deg
        } else {
            99.0
        },
        phase_order_invert: raw_phase_inv != 0,
        motion_dir,
        stored_r_shunt_ohm: stored_shunt,
        stored_amp_gain_v_v: stored_gain,
        dev_uuid,
    }
}
