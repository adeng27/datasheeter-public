// R6 chip-side program: runs on the WLAN chip's ARM Cortex-M3 (wsoc.cpu.type: ARMv7-M,
// Thumb-2 only), linked at address 0 (chip/cm3.ld) and loaded by the host at backplane 0.
//
//   1. reset handler: first store is HELLO_MARKER to the result area (no stack needed), then
//      it records the SP it found (shows whether the core took SP from vector word 0), sets
//      SP itself (wsoc.cpu.fw_initial_sp: the vendor image's word 0 is 0, so do not rely on
//      it), and calls hello_main;
//   2. hello_main decodes "hello world" from XOR-ed bytes into the text buffer, writes
//      HELLO_DONE, then increments the counter word forever.
//
// Built with -mthumb -mcpu=cortex-m3 -ffreestanding -nostdlib (device/code/Makefile).
#include "hello-cm3.h"

typedef unsigned int u32;
typedef unsigned char u8;

#define AREA_W(off) (*(volatile u32 *)(HELLO_AREA + (off)))

void hello_reset(void);
void hello_fault(void);
void hello_main(void);

// the text, XOR-ed with HELLO_TEXT_KEY at compile time (the plain text is never stored)
#define K(c) ((u8)((c) ^ HELLO_TEXT_KEY))
static const u8 enc_text[HELLO_TEXT_LEN] = {
    K('h'), K('e'), K('l'), K('l'), K('o'), K(' '), K('w'), K('o'), K('r'), K('l'), K('d')
};

// ARMv7-M vector table at address 0: word 0 initial SP, word 1 reset (Thumb, odd), then
// NMI, HardFault, MemManage, BusFault, UsageFault.
__attribute__((section(".vectors"), used))
void (*const hello_vectors[7])(void) = {
    (void (*)(void))HELLO_STACK_TOP,
    hello_reset,
    hello_fault, hello_fault, hello_fault, hello_fault, hello_fault,
};

__attribute__((naked, noreturn, section(".text.reset")))
void hello_reset(void) {
    asm volatile(
        "mov  r2, sp\n"             // SP as the core set it at reset (no memory touched yet)
        "ldr  r0, =%c0\n"
        "ldr  r1, =%c1\n"
        "str  r1, [r0]\n"           // first store: reset-entry marker
        "str  r2, [r0, %2]\n"      // entry SP
        "ldr  r1, =%c3\n"
        "mov  sp, r1\n"             // our own SP
        "cpsid i\n"
        "bl   hello_main\n"
        "1: b 1b\n"
        :
        : "i"(HELLO_AREA + HELLO_OFF_MARKER), "i"(HELLO_MARKER), "i"(HELLO_OFF_ENTRY_SP - HELLO_OFF_MARKER),
          "i"(HELLO_STACK_TOP));
}

void hello_fault(void) {
    u32 ipsr;
    asm volatile("mrs %0, ipsr" : "=r"(ipsr));
    AREA_W(HELLO_OFF_FAULT) = HELLO_FAULT_TAG | (ipsr & 0x1FFu);
    for(;;)
        ;
}

void hello_main(void) {
    // read the encoded bytes through a volatile pointer so the compiler cannot fold the
    // decode into stores of the plain text (which would put it in the image's literals)
    const volatile u8 *e = enc_text;
    volatile u8 *t = (volatile u8 *)(HELLO_AREA + HELLO_OFF_TEXT);
    for(u32 i = 0; i < HELLO_TEXT_LEN; i++)
        t[i] = e[i] ^ HELLO_TEXT_KEY;
    t[HELLO_TEXT_LEN] = 0;
    AREA_W(HELLO_OFF_DONE) = HELLO_DONE;
    volatile u32 *c = &AREA_W(HELLO_OFF_COUNTER);
    for(;;)
        *c = *c + 1;
}
