ENTRY(Reset_Handler)
MEMORY {
 FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 62K
 SETTINGS (r) : ORIGIN = 0x0800F800, LENGTH = 2K
 RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
_settings_start = ORIGIN(SETTINGS);
ASSERT(ORIGIN(FLASH)+LENGTH(FLASH) <= _settings_start, "Firmware overlaps PID storage")
SECTIONS {
 .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
 .text : {
   *(.text*) *(.rodata*) *(.glue_7*) KEEP(*(.init)) KEEP(*(.fini))
   . = ALIGN(4);
 } > FLASH
 .ARM.extab : { *(.ARM.extab*) } > FLASH
 .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH
 .preinit_array (READONLY) : {
   __preinit_array_start = .; KEEP(*(.preinit_array*)) __preinit_array_end = .;
 } > FLASH
 .init_array (READONLY) : {
   __init_array_start = .; KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array)) __init_array_end = .;
 } > FLASH
 .fini_array (READONLY) : {
   __fini_array_start = .; KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array)) __fini_array_end = .;
 } > FLASH
 _sidata = LOADADDR(.data);
 .data : {
   . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .;
 } > RAM AT> FLASH
 .bss (NOLOAD) : {
   . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .;
 } > RAM
 end = .;
 _end = .;
 ASSERT(_estack - _end >= 4096, "Keep at least 4 KiB for stack/heap")
}
