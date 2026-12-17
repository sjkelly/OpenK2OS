//! `k2foc_023_axis`: Freestanding `CH32V303CBT6` (`QingKe V4F`) 2-phase FOC firmware binary
//! for Creality K2 / K2 Plus NEMA17 axis servos (`X`, `Y`, `Z`, `Z1` — `021/023` PCBs, **`50 mΩ` shunts**).

#![cfg_attr(target_arch = "riscv32", no_std)]
#![cfg_attr(target_arch = "riscv32", no_main)]
#![deny(warnings)]

#[cfg(target_arch = "riscv32")]
mod fw_target {
    use core::cell::UnsafeCell;
    use k2foc_core::BoardVariant;
    use k2foc_fw::{
        riscv_rt::enable_global_irqs, FocFirmwareNode, PackedBootImageHeader, RealCh32v303Io,
    };

    #[used]
    #[link_section = ".k2foc_hdr"]
    static BOOT_HEADER: PackedBootImageHeader = PackedBootImageHeader::new(*b"k2foc_03_023");

    struct SyncNode(UnsafeCell<FocFirmwareNode<RealCh32v303Io>>);
    unsafe impl Sync for SyncNode {}

    static G_NODE: SyncNode = SyncNode(UnsafeCell::new(FocFirmwareNode::new_const(
        RealCh32v303Io::new(),
        BoardVariant::Nema17Axis023,
        *b"k2foc_03_023",
    )));

    #[no_mangle]
    pub unsafe extern "C" fn _k2foc_rust_exti9_5_isr() {
        (*G_NODE.0.get()).on_dir_exti8_irq();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2foc_rust_tim1_up_isr() {
        let _ = (*G_NODE.0.get()).on_tim1_up_foc_isr_28k57();
    }

    #[no_mangle]
    pub unsafe extern "C" fn _k2foc_rust_main() -> ! {
        let node_ptr = G_NODE.0.get();
        {
            // Drop `&mut` BEFORE enabling global IRQs (`MIE = 1`) so zero aliasing ever occurs!
            let node = &mut *node_ptr;
            node.boot_init();
        }
        enable_global_irqs();
        loop {
            FocFirmwareNode::poll_background_from_raw_ptr(node_ptr);
        }
    }
}

#[cfg(not(target_arch = "riscv32"))]
fn main() {}
