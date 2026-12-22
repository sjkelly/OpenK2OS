#![allow(dead_code)]

pub mod bootloader;
pub mod soc;
pub mod thumb;

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::OnceLock;

use k2busd::dfu::McuTarget;

static ARM_BUILD_ONCE: OnceLock<Result<(), String>> = OnceLock::new();

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("k2busd parent is workspace root")
        .to_path_buf()
}

fn ensure_arm_binaries_built() -> Result<(), String> {
    ARM_BUILD_ONCE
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
                .env(
                    "CARGO_TARGET_THUMBV7EM_NONE_EABI_RUSTFLAGS",
                    "-C target-cpu=cortex-m4",
                )
                .args([
                    "build",
                    "--release",
                    "--offline",
                    "-p",
                    "k2mcu-fw",
                    "--target",
                    "thumbv7em-none-eabi",
                ])
                .output()
                .map_err(|e| format!("failed to spawn cargo build for k2mcu-fw: {e}"))?;
            if !out.status.success() {
                return Err(format!(
                    "cargo build -p k2mcu-fw --target thumbv7em-none-eabi failed:\n{}\n{}",
                    String::from_utf8_lossy(&out.stdout),
                    String::from_utf8_lossy(&out.stderr)
                ));
            }
            Ok(())
        })
        .clone()
}

fn elf32_to_stamped_k2mcu_bin(elf_bytes: &[u8], target: McuTarget) -> Result<Vec<u8>, String> {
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
        if p_type == 1 && p_filesz > 0 && p_paddr >= 0x0800_3000 {
            if p_offset + p_filesz > elf_bytes.len() {
                return Err("ELF segment data out of bounds".into());
            }
            min_lma = min_lma.min(p_paddr);
            max_end = max_end.max(p_paddr + p_filesz);
            segs.push((p_paddr, &elf_bytes[p_offset..p_offset + p_filesz]));
        }
    }

    if min_lma != 0x0800_3000 || max_end <= min_lma + 0x220 {
        return Err(format!(
            "unexpected GD32F303 flash LMA bounds 0x{min_lma:08x}..0x{max_end:08x}"
        ));
    }

    let mut bin = vec![0u8; max_end - min_lma];
    for (paddr, data) in segs {
        let dst = paddr - min_lma;
        bin[dst..dst + data.len()].copy_from_slice(data);
    }

    bin[0x20C..0x212].fill(0);
    let crc = target.compute_crc16(&bin);
    let len = bin.len() as u32;
    bin[0x20C..0x20E].copy_from_slice(&crc.to_le_bytes());
    bin[0x20E..0x212].copy_from_slice(&len.to_le_bytes());
    Ok(bin)
}

/// Load a stamped `k2mcu-main-gd32f303xe.bin` (`Mcu0`) or `k2mcu-noz-gd32f303xb.bin` (`Noz0`)
/// from `K2MCU_FW_DIR` (in Nix checks) or build it on-the-fly from the workspace.
pub fn load_k2mcu_bin(target: McuTarget) -> Result<Vec<u8>, String> {
    let (bin_name, elf_name) = match target {
        McuTarget::Mcu0 => ("k2mcu-main-gd32f303xe.bin", "k2mcu_main_gd32f303xe"),
        McuTarget::Noz0 => ("k2mcu-noz-gd32f303xb.bin", "k2mcu_noz_gd32f303xb"),
    };

    if let Ok(dir) = std::env::var("K2MCU_FW_DIR") {
        for cand in [
            Path::new(&dir).join(bin_name),
            Path::new(&dir).join("share/k2mcu").join(bin_name),
        ] {
            if cand.is_file() {
                return fs::read(&cand)
                    .map_err(|e| format!("failed to read {}: {e}", cand.display()));
            }
        }
    }

    ensure_arm_binaries_built()?;
    let elf_path = workspace_root()
        .join("target/thumbv7em-none-eabi/release")
        .join(elf_name);
    let elf_bytes = fs::read(&elf_path)
        .map_err(|e| format!("failed to read {}: {e}", elf_path.display()))?;
    elf32_to_stamped_k2mcu_bin(&elf_bytes, target)
}
