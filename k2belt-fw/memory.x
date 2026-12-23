/* WCH CH32V003 (QingKe V2A RV32EC) Auto Belt Tensioner (`bet0_023_C03`) Linker Script
 * - Preserves 8 KiB factory RS-485 bootloader at 0x0800_0000..0x0800_1FFF (alias 0x0000_0000..0x0000_1FFF).
 * - Links application on zero-wait I-Code alias 0x0000_2000..0x0000_3BFF (strict 7 KiB = 7,168 B max)
 *   so the image NEVER overlaps or erases the factory strain-gauge calibration page at 0x0800_3C00!
 * - Places .data/.bss/stack inside the 2 KiB SRAM (0x2000_0000..0x2000_0800) with >= 1 KiB stack headroom.
 */

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x00002000, LENGTH = 7K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 2K
}

ENTRY(_k2belt_entry)

_stack_top = ORIGIN(RAM) + LENGTH(RAM);

SECTIONS
{
  /* +0x000..+0x220: Entry jump + QingKe V2A Mode-3 vector table (39 entries) + +0x200 header */
  .init ORIGIN(FLASH) : ALIGN(4)
  {
    _stext = .;
    _svectors = .;
    KEEP(*(.init.entry))
    . = ORIGIN(FLASH) + 0x004;
    KEEP(*(.init.vectors))
    . = ORIGIN(FLASH) + 0x200;
    KEEP(*(.k2belt_hdr))
    . = ORIGIN(FLASH) + 0x220;
  } > FLASH

  .text : ALIGN(4)
  {
    *(.text._k2belt_rt)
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
       "k2belt-fw image exceeds 7 KiB (7,168 B) wall protecting factory cal page 0x0800_3C00");
ASSERT(_ebss <= (_stack_top - 1024),
       "k2belt-fw SRAM .data+.bss leaves less than 1 KiB for ISR + main stack");
