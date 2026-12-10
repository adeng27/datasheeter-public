/* R5 BT-CPU image: linked at BTL_LOAD (include/bt-launch.h), entered at offset 0 by Launch_RAM.
   Code and constants only: the program keeps its state in the BTL_AREA words, so any .data or
   .bss would be a bug (the asserts below fail the link). */
MEMORY { ram (rwx) : ORIGIN = 0x00218000, LENGTH = 0x800 }
ENTRY(btl_entry)
SECTIONS {
    .text : {
        KEEP(*(.entry))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > ram
    .data : { *(.data*) } > ram
    .bss  : { *(.bss*) *(COMMON) } > ram
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "bt-launch: no .data/.bss allowed")
ASSERT(btl_entry == 0x00218000, "bt-launch: entry must be at the load address")
