/* R8/R9/R11 BT-CPU scanner: linked at BSC_LOAD (include/bt-scan.h), entered at offset 0 by Launch_RAM.
   Code and constants only: state lives in the BSC_AREA words and buffers, so any .data or .bss
   would be a bug (the asserts below fail the link). */
MEMORY { ram (rwx) : ORIGIN = 0x00218000, LENGTH = 0xC00 }
ENTRY(bsc_entry)
SECTIONS {
    .text : {
        KEEP(*(.entry))
        . = ALIGN(4);
        KEEP(*(.aaconst))
        *(.text*)
        *(.rodata*)
        . = ALIGN(4);
    } > ram
    .data : { *(.data*) } > ram
    .bss  : { *(.bss*) *(COMMON) } > ram
    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) *(.comment) }
}
ASSERT(SIZEOF(.data) == 0 && SIZEOF(.bss) == 0, "bt-scan: no .data/.bss allowed")
ASSERT(bsc_entry == 0x00218000, "bt-scan: entry must be at the load address")
ASSERT(bsc_kaa == 0x00218008, "bt-scan: the AA constants must be at BSC_K_OFF (include/bt-scan.h)")
