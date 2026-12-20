#![allow(dead_code)]

pub mod bootloader;
pub mod rv32;
pub mod soc;

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

use bootloader::Variant;
use k2busd::dfu::crc16_buypass;

static RV32_BUILD_ONCE: OnceLock<Result<(), String>> = OnceLock::new();

fn workspace_root() -> PathBuf {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .expect("k2busd parent is workspace root")
        .to_path_buf()
}

fn ensure_rv32_binaries_built() -> Result<(), String> {
    RV32_BUILD_ONCE
        .get_or_init(|| {
            let root = workspace_root();
            let out = Command::new("cargo")
                .current_dir(&root)
                .env_remove("RUSTFLAGS")
                .env_remove("CARGO_ENCODED_RUSTFLAGS")
                .env_remove("CARGO_BUILD_RUSTFLAGS")
                .env_remove("RUSTC_WRAPPER")
                .env_remove("RUSTC_WORKSPACE_WRAPPER")
                .env_remove("CARGO_LLVM_COV")
                .env_remove("LLVM_PROFILE_FILE")
                .env_remove("CARGO_TARGET_RISCV32IMAFC_UNKNOWN_NONE_ELF_RUSTFLAGS")
                .args([
                    "build",
                    "--release",
                    "--offline",
                    "-p",
                    "k2foc-fw",
                    "--target",
                    "riscv32imafc-unknown-none-elf",
                ])
                .output()
                .map_err(|e| format!("failed to spawn cargo build for k2foc-fw: {e}"))?;
            if !out.status.success() {
                return Err(format!(
                    "cargo build -p k2foc-fw --target riscv32imafc-unknown-none-elf failed:\n{}\n{}",
                    String::from_utf8_lossy(&out.stdout),
                    String::from_utf8_lossy(&out.stderr)
                ));
            }
            Ok(())
        })
        .clone()
}

fn elf32_to_stamped_k2foc_bin(elf_bytes: &[u8]) -> Result<Vec<u8>, String> {
    if elf_bytes.len() < 52 || &elf_bytes[0..4] != b"\x7FELF" || elf_bytes[4] != 1 {
        return Err("invalid 32-bit ELF header".into());
    }
    let e_phoff = u32::from_le_bytes(elf_bytes[28..32].try_into().unwrap()) as usize;
    let e_phentsize = u16::from_le_bytes(elf_bytes[42..44].try_into().unwrap()) as usize;
    let e_phnum = u16::from_le_bytes(elf_bytes[44..46].try_into().unwrap()) as usize;

    let mut segs: Vec<(usize, &[u8])> = Vec::new();
    let mut min_lma = usize::MAX;
    let mut max_end = 0usize;

    for i in 0..e_phnum {
        let off = e_phoff + i * e_phentsize;
        if off + 32 > elf_bytes.len() {
            return Err("ELF program header out of bounds".into());
        }
        let ph = &elf_bytes[off..off + 32];
        let p_type = u32::from_le_bytes(ph[0..4].try_into().unwrap());
        let p_offset = u32::from_le_bytes(ph[4..8].try_into().unwrap()) as usize;
        let p_paddr = u32::from_le_bytes(ph[12..16].try_into().unwrap()) as usize;
        let p_filesz = u32::from_le_bytes(ph[16..20].try_into().unwrap()) as usize;
        if p_type == 1 && p_filesz > 0 && p_paddr >= 0x0000_3000 {
            if p_offset + p_filesz > elf_bytes.len() {
                return Err("ELF segment data out of bounds".into());
            }
            min_lma = min_lma.min(p_paddr);
            max_end = max_end.max(p_paddr + p_filesz);
            segs.push((p_paddr, &elf_bytes[p_offset..p_offset + p_filesz]));
        }
    }

    if min_lma != 0x0000_3000 || max_end <= min_lma + 0x220 {
        return Err(format!(
            "unexpected flash LMA bounds 0x{min_lma:08x}..0x{max_end:08x}"
        ));
    }

    let mut bin = vec![0u8; max_end - min_lma];
    for (paddr, data) in segs {
        let dst = paddr - min_lma;
        bin[dst..dst + data.len()].copy_from_slice(data);
    }

    // Stamp CRC-16/BUYPASS & exact byte length at +0x20C..+0x212 (zeroing those 6 bytes first).
    bin[0x20C..0x212].fill(0);
    let crc = crc16_buypass(&bin);
    let len = bin.len() as u32;
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    Ok(bin)
}

pub fn load_k2foc_bin(variant: Variant) -> Result<Vec<u8>, String> {
    let (bin_name, elf_name) = match variant {
        Variant::Axis023 => ("k2foc-023-axis.bin", "k2foc_023_axis"),
        Variant::Extruder022 => ("k2foc-022-extruder.bin", "k2foc_022_extruder"),
    };

    if let Ok(dir) = std::env::var("K2FOC_FW_DIR") {
        for cand in [
            Path::new(&dir).join(bin_name),
            Path::new(&dir).join("share/k2foc").join(bin_name),
        ] {
            if cand.is_file() {
                return fs::read(&cand)
                    .map_err(|e| format!("failed to read {}: {e}", cand.display()));
            }
        }
    }

    ensure_rv32_binaries_built()?;
    let elf_path = workspace_root()
        .join("target/riscv32imafc-unknown-none-elf/release")
        .join(elf_name);
    let elf_bytes = fs::read(&elf_path)
        .map_err(|e| format!("failed to read {}: {e}", elf_path.display()))?;
    elf32_to_stamped_k2foc_bin(&elf_bytes)
}

pub fn build_factory_flash_pages(
    variant: Variant,
    elec_offset_counts: f32,
    dev_uuid: [u8; 8],
) -> ([u8; 256], [u8; 1024]) {
    let mut id = [0xFFu8; 256];
    id[0..2].copy_from_slice(&0x5A5Au16.to_le_bytes());
    id[0x0C..0x14].copy_from_slice(&dev_uuid);
    id[0x02..0x0C].fill(0);
    id[0x14..0x8E].fill(0);
    let byte_sum: u16 = id[0..0x8E].iter().map(|&b| b as u16).sum();
    id[0x8E..0x90].copy_from_slice(&byte_sum.to_le_bytes());

    let mut cal = [0xFFu8; 1024];
    cal[0..0x106].fill(0);
    fn put_u16(cal: &mut [u8], off: usize, v: u16) {
        cal[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }
    fn put_f32(cal: &mut [u8], off: usize, v: f32) {
        cal[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    put_u16(&mut cal, 0x000, 0x024B);
    put_u16(&mut cal, 0x002, 0x5B25);
    put_f32(&mut cal, 0x018, elec_offset_counts);
    put_u16(
        &mut cal,
        0x01C,
        if variant == Variant::Extruder022 { 1 } else { 0 },
    );
    put_f32(&mut cal, 0x02E, 1.0); // motion_dir
    put_f32(&mut cal, 0x036, 0.15); // elec_offset_err_deg
    put_f32(&mut cal, 0x03E, 20.0); // amp_gain
    match variant {
        Variant::Axis023 => {
            put_f32(&mut cal, 0x042, 0.05);
            put_f32(&mut cal, 0x046, 0.78);
            put_f32(&mut cal, 0x04A, 0.0014);
            put_f32(&mut cal, 0x04E, 0.098676);
        }
        Variant::Extruder022 => {
            put_f32(&mut cal, 0x042, 0.02);
            put_f32(&mut cal, 0x046, 2.00);
            put_f32(&mut cal, 0x04A, 0.0016);
            put_f32(&mut cal, 0x04E, 0.045);
        }
    }

    let mut csum: u16 = 0;
    for off in (0..0x106).step_by(2) {
        if off != 0x100 {
            let w = u16::from_le_bytes([cal[off], cal[off + 1]]);
            csum = csum.wrapping_add(w);
        }
    }
    put_u16(&mut cal, 0x100, csum);

    (id, cal)
}

pub fn build_synthetic_stock_rollback_bin() -> Vec<u8> {
    let mut bin = vec![0x13u8; 4096]; // NOPs (`0x00000013`)
    for chunk in bin.chunks_exact_mut(4) {
        chunk.copy_from_slice(&0x0000_0013u32.to_le_bytes());
    }
    // Reset jump without k2foc's `12xNOP + EBREAK` signature
    let jump_to_main: u32 = 0x2200_006F; // jal x0, +0x220
    bin[0..4].copy_from_slice(&jump_to_main.to_le_bytes());
    for &slot in &[0usize, 3, 14, 39, 41, 45] {
        let off = 0x038 + slot * 4;
        bin[off..off + 4].copy_from_slice(&0x0000_3220u32.to_le_bytes());
    }

    // Header +0x200: stock-style version tag (no "022"/"023", no "k2foc")
    bin[0x200..0x220].fill(0);
    bin[0x200..0x20C].copy_from_slice(b"mot2_002_081");

    // Compute CRC-16/BUYPASS over bytes with [0x20C..0x212] zeroed, then stamp CRC + length.
    let crc = crc16_buypass(&bin);
    let len = bin.len() as u32;
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    bin
}
