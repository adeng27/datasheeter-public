// R4: minimal bare-metal reader for the BCM2835 RNG.
//
// Self-contained: the only include is libpi's rpi.h, the host layer's basic
// MMIO (GET32/PUT32) and UART console (printk) helpers.  No timer, no verdict
// harness, no generated fact headers; the constants below are copied from
// device/facts/rng.toml with the fact ids that back them.
//
// Register accesses, in order (device/docs/rng-datasheet.md, "Minimal reader"):
//   1. write CTRL   <- 0x1          enable the generator (RBGEN, bit 0)
//   2. read  STATUS                 until bits 31:24 (the available-word count) = n > 0
//   3. read  DATA   n times         each read pops one word (n words are available)
//      repeat 2-3 until NWORDS words are read
//   4. write CTRL   <- 0x0          leave the block disabled (cleanup, not needed to read)
// At program start, cold or soft, the block reads CTRL 0, STATUS 0x40000,
// count 0 (R1, R3), and CTRL <- 0x1 alone gives words from that state (R2
// enable_ctrl_only), so STATUS is never written.
#include "rpi.h"

#define RNG_BASE     0x20104000u   // rng.base.arm_addr
#define RNG_CTRL     (RNG_BASE + 0x0) // rng.ctrl.offset
#define RNG_STATUS   (RNG_BASE + 0x4) // rng.status.offset
#define RNG_DATA     (RNG_BASE + 0x8) // rng.data.offset
#define CTRL_RBGEN   0x1u          // rng.ctrl.rbgen.mask
#define STATUS_COUNT(st) ((st) >> 24) // rng.status.rnd_val.shift / .mask 0xFF000000

#define NWORDS       1024u         // from the check: at least 1024 printed words
#define MAX_POLLS    50000000u     // our choice: ~80 s of STATUS reads (R2: ~0.62 M reads/s)

static uint32_t words[NWORDS];

void notmain(void) {
    printk("R4 reader: RNG at %x\n", RNG_BASE);

    PUT32(RNG_CTRL, CTRL_RBGEN);
    printk("R4 WRITE CTRL(+0x0) <- %x\n", CTRL_RBGEN);

    unsigned got = 0, polls = 0, empty = 0, maxcnt = 0, batches = 0;
    uint32_t first_status = 0;
    unsigned first_polls = 0;
    while(got < NWORDS && polls < MAX_POLLS) {
        uint32_t st = GET32(RNG_STATUS);
        unsigned n = STATUS_COUNT(st);
        polls++;
        if(!n) {
            empty++;
            continue;
        }
        if(!batches) {
            first_status = st;
            first_polls = polls;
        }
        batches++;
        if(n > maxcnt)
            maxcnt = n;
        for(unsigned i = 0; i < n && got < NWORDS; i++)
            words[got++] = GET32(RNG_DATA);
    }

    PUT32(RNG_CTRL, 0);
    printk("R4 WRITE CTRL(+0x0) <- 0\n");

    unsigned repeats = 0;
    for(unsigned i = 0; i < got; i++) {
        printk("W %d %x\n", i, words[i]);
        if(i && words[i] == words[i - 1])
            repeats++;
    }
    printk("R4 first nonzero STATUS %x after %d STATUS reads\n", first_status, first_polls);
    printk("R4 STATUS reads %d (count 0 in %d), batches %d, max count %d\n",
           polls, empty, batches, maxcnt);
    printk("R4 RESULT words=%d of %d, consecutive repeats=%d: %s\n", got, NWORDS, repeats,
           got == NWORDS && !repeats ? "OK" : "FAILED");
}
