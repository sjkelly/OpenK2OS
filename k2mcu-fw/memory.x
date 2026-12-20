/* GigaDevice GD32F303RET6 (mcu) & GD32F303CBT6 (nozzle_mcu) application linker script.
 * - Preserves 12 KiB factory UART bootloader at 0x0800_0000..0x0800_2FFF untouched.
 * - Places Cortex-M4 vector table at 0x0800_3000..0x0800_31FF (SCB->VTOR = 0x0800_3000).
 * - Places Creality `#pragma pack(1)` 18-byte bootloader header at +0x200 (0x0800_3200..0x0800_321F).
 * - Resumes executable `.text` at +0x220 (0x0800_3220) within GD32F303 zero-wait Bank 0 (`<= 96 KiB`).
 * - Per-board MSP & SRAM ceiling (64 KiB on `mcu0`, 32 KiB on `noz0`) are verified by `verify-gd32f303-fw.py`.
 */

MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08003000, LENGTH = 96K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 64K
}

ENTRY(_k2mcu_reset)

SECTIONS
{
  /* +0x000..+0x220: Cortex-M4 Vector Table + Creality +0x200 Bootloader Header */
  .init ORIGIN(FLASH) : ALIGN(4)
  {
    _svectors = .;
    KEEP(*(.k2mcu_vectors))
    . = ORIGIN(FLASH) + 0x200;
    KEEP(*(.k2mcu_hdr))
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
       "k2mcu-fw image exceeds 96 KiB zero-wait Bank 0 FLASH ceiling");
