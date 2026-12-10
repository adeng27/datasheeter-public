#ifndef __HELLO_CM3_H__
#define __HELLO_CM3_H__
// Shared layout of the R6 "hello" program that runs on the WLAN chip's Cortex-M3
// (device/code/chip/hello-cm3.c) and of the result area the host reads back over the
// backplane (device/code/tests/r6-hello.c).  Plain numbers only: this header is included
// by the chip build (no host headers there).
//
// Every value here is our choice.  Constraints from facts:
//   - the image is linked at CPU address 0 and loaded at backplane 0 (wsoc.cpu.boot_from_ram0,
//     wsoc.cpu.ram_view_base, wsoc.ram.base);
//   - everything stays inside RAM 0..0x80000 (wsoc.ram.size) and away from the last RAM word
//     (wsoc.ram.nvram_tail: the vendor NVRAM length token at ramsize - 4).

#define HELLO_STACK_TOP     0x00070000u   // our choice: initial SP (vector word 0), RAM, well above the image
#define HELLO_AREA          0x00078000u   // our choice: result area, above the stack, below RAM top
#define HELLO_AREA_SIZE     0x40u         // our choice

// word offsets inside the result area
#define HELLO_OFF_MARKER    0x00u   // written by the reset handler's first store
#define HELLO_OFF_ENTRY_SP  0x04u   // SP as the reset handler found it (before it sets SP itself)
#define HELLO_OFF_DONE      0x08u   // written once the text is in place
#define HELLO_OFF_COUNTER   0x0Cu   // incremented forever after DONE
#define HELLO_OFF_FAULT     0x10u   // a fault handler writes HELLO_FAULT_TAG | IPSR here
#define HELLO_OFF_TEXT      0x20u   // text buffer
#define HELLO_TEXT_SIZE     0x10u   // 11 characters + NUL, padded to 16

#define HELLO_MARKER        0x4D334F4Bu   // our choice: "KO3M" little-endian; not 0, not all-ones
#define HELLO_DONE          0xD0E5D0E5u   // our choice
#define HELLO_FAULT_TAG     0xFA170000u   // our choice

// the text is stored in the image XOR-ed with this key and decoded at run time, so the
// image bytes never contain it (R6.image control)
#define HELLO_TEXT_KEY      0x5Au         // our choice
#define HELLO_TEXT          "hello world"
#define HELLO_TEXT_LEN      11

#endif
