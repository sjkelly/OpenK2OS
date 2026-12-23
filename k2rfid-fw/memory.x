/* GigaDevice GD32E230 (ARM Cortex-M23 / ARMv8-M Baseline) Side-Spool RFID Reader (`rfd0_010_G21`)
 * - Preserves 12 KiB factory RS-485 bootloader at 0x0800_0000..0x0800_2FFF untouched.
 * - Places Cortex-M23 vector table at 0x0800_3000..0x0800_31FF (`SCB->VTOR = 0x0800_3000`).
 * - Places Creality `#pragma pack(1)` 32-byte header at +0x200 (`0x0800_3200..0x0800_321F`).
 * - Resumes executable `.text` at +0x220 (`0x0800_3220`) within a conservative 48 KiB ceiling.
 * - Uses 8 KiB SRAM (`0x2000_0000..0x2000_2000`) with >= 3 KiB stack headroom.
 */

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08003000, LENGTH = 48K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 8K
}

ENTRY(_k2rfid_reset)

_stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  .init ORIGIN(FLASH) : ALIGN(4)
  {
    _svectors = .;
    KEEP(*(.k2rfid_vectors))
    . = ORIGIN(FLASH) + 0x200;
    KEEP(*(.k2rfid_hdr))
    . = ORIGIN(FLASH) + 0x220;
  } > FLASH

  .text : ALIGN(4)
  {
    *(.text .text.*)
    . = ALIGN(4);
  } > FLASH

  .rodata : ALIGN(4)
  {
    *(.rodata .rodata.*)
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  _sidata = LOADADDR(.data);

  .data : ALIGN(4)
  {
    _sdata = .;
    *(.data .data.*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH

  .bss (NOLOAD) : ALIGN(4)
  {
    _sbss = .;
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /DISCARD/ :
  {
    *(.ARM.exidx .ARM.exidx.*)
    *(.ARM.extab .ARM.extab.*)
    *(.eh_frame)
    *(.eh_frame_hdr)
    *(.comment)
  }
}

ASSERT((_etext + (_edata - _sdata)) <= (ORIGIN(FLASH) + LENGTH(FLASH)),
       "k2rfid-fw image exceeds 48 KiB FLASH ceiling");
ASSERT(_ebss <= (_stack_top - 3072),
       "k2rfid-fw SRAM .data+.bss leaves less than 3 KiB for stack");
