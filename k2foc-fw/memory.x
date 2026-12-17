/* WCH CH32V303CBT6 (QingKe V4F RV32IMAFC) application linker script
 * - Preserves 12 KiB factory RS485 bootloader at 0x0800_0000..0x0800_2FFF (alias 0x0000_0000..0x0000_2FFF).
 * - Links application on QingKe V4F zero-wait I-Code alias 0x0000_3000..0x0002_0FFF (120 KiB max),
 *   leaving a 6.75 KiB guard band below 0x0802_2B00 (factory dev_uuid page) and 0x0802_2C00 (0x024B calibration page).
 * - Places application .data/.bss/stack in 0x2000_2000..0x2000_5000 (12 KiB, matching stock
 *   `mot0_023`/`mot0_022` `sp = 0x2000_5000` 20 KiB SRAM ceiling), keeping 0x2000_1EC0
 *   (bootloader RAM handoff boot_key = 0x8567 / 0x5B25) completely isolated from .bss/.data zeroing.
 */

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00003000, LENGTH = 120K
  RAM   (rwx) : ORIGIN = 0x20002000, LENGTH = 12K
}

ENTRY(_k2foc_entry)

_stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  /* +0x000..+0x220 fixed bootloader-compatible header & QingKe V4 Mode-3 vector table */
  .init ORIGIN(FLASH) : ALIGN(4)
  {
    _stext = .;
    KEEP(*(.init.entry))
    . = ORIGIN(FLASH) + 0x038;
    _svectors = .;
    KEEP(*(.init.vectors))
    . = ORIGIN(FLASH) + 0x200;
    KEEP(*(.k2foc_hdr))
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
    *(.srodata .srodata.*)
    . = ALIGN(4);
    _etext = .;
  } > FLASH

  _sidata = LOADADDR(.data);

  .data : ALIGN(4)
  {
    _sdata = .;
    *(.data .data.*)
    *(.sdata .sdata.*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH

  .bss (NOLOAD) : ALIGN(4)
  {
    _sbss = .;
    *(.bss .bss.*)
    *(.sbss .sbss.*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > RAM

  /DISCARD/ :
  {
    *(.eh_frame)
    *(.eh_frame_hdr)
    *(.comment)
    *(.riscv.attributes)
  }
}

ASSERT((_etext + (_edata - _sdata)) <= (ORIGIN(FLASH) + LENGTH(FLASH)),
       "k2foc-fw image exceeds 120 KiB FLASH ceiling (must never approach 0x0802_2B00/0x0802_2C00)");
ASSERT(_ebss <= (_stack_top - 4096),
       "k2foc-fw SRAM .data+.bss leaves less than 4 KiB for ISR + main stack");
