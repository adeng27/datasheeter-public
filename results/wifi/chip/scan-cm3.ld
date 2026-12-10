/* R11 chip image: linked at CPU address 0 (wsoc.cpu.ram_view_base, wsoc.cpu.boot_from_ram0).
   Image and .bss must stay below SCAN_IMG_MAX (include/scan-cm3.h), where the receive buffers start. */
MEMORY { ram (rwx) : ORIGIN = 0x00000000, LENGTH = 0x00030000 }
ENTRY(scan_reset)
SECTIONS {
    .text : {
        KEEP(*(.vectors))
        *(.text.reset)
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > ram
    .data : { *(.data*) . = ALIGN(4); } > ram
    .bss  : { __bss_start__ = .; *(.bss*) *(COMMON) . = ALIGN(4); __bss_end__ = .; } > ram
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
ASSERT(__bss_end__ <= 0x00030000, "R11 chip image + bss overlap the receive buffers")
