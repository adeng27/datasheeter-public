/* R6 chip image: linked at CPU address 0 (wsoc.cpu.ram_view_base, wsoc.cpu.boot_from_ram0).
   One RAM region; the image must stay below HELLO_STACK_TOP (include/hello-cm3.h). */
MEMORY { ram (rwx) : ORIGIN = 0x00000000, LENGTH = 0x00070000 }
ENTRY(hello_reset)
SECTIONS {
    .text : {
        KEEP(*(.vectors))
        *(.text.reset)
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > ram
    .data : { *(.data*) . = ALIGN(4); } > ram
    .bss  : { *(.bss*) *(COMMON) . = ALIGN(4); } > ram
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
