/* Minimal STM32H723 memory map for pre-Nucleo footprint verification.
 * Not a boot script: no startup/reset/vector handling. */
MEMORY
{
  ITCM  (rx)  : ORIGIN = 0x00000000, LENGTH = 64K
  DTCM  (rw)  : ORIGIN = 0x20000000, LENGTH = 128K
  AXI   (rw)  : ORIGIN = 0x24000000, LENGTH = 320K
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
}

SECTIONS
{
  .itcm_text : ALIGN(4) {
    KEEP(*(.itcm_text))
    KEEP(*(.itcm_text.*))
  } > ITCM

  .dtcm_data : ALIGN(4) {
    KEEP(*(.dtcm_data))
    KEEP(*(.dtcm_data.*))
  } > DTCM

  .axi_data : ALIGN(4) {
    KEEP(*(.axi_data))
    KEEP(*(.axi_data.*))
  } > AXI

  .text : ALIGN(4) {
    *(.text)
    *(.text.*)
    *(.rodata)
    *(.rodata.*)
  } > FLASH

  .data : ALIGN(4) { *(.data) *(.data.*) } > DTCM
  .bss  : ALIGN(4) { *(.bss) *(.bss.*) *(COMMON) } > DTCM
}
