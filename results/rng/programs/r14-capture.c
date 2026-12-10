// R14: cold capture of 4.5 MiB of RNG output to the laptop (datasheet goal).
// First hardware run after a logged full power cycle; receipts R14 1 and R14 2
// (code/tools/cold-receipt.py).  Run:
//   hwctl run code/tests/r14-capture.bin --tag R14 --timeout 1500
//
//   1. raw start values of +0x00..+0x1C (read before anything else)
//   2. CLK line (mode clocks, src/timing.c)
//   3. the reader's enable sequence from r4-reader.c: CTRL <- 0x1 only
//   4. status-checked reads: n = STATUS 31:24, then n DATA reads, into a RAM
//      buffer of NWORDS 32-bit words (stored as read, little-endian)
//   5. fill duration (system timer) and words/s
//   6. CTRL <- 0
//   7. host_bulk_tx of the buffer as NBLOCKS blocks r14-b00..r14-b17
//   8. "R14 DONE words=<n> crc32=<crc of the whole buffer>"
// code/tools/rng-capture.py decodes and checks the blocks; rng-stats.py
// computes the statistics.
#include "rpi.h"
#include "host.h"
#include "our-crc32.h"
#include "timing.h"
#include "device-facts.h"

#define RNG_CTRL     (DF_RNG_ARM_BASE + DF_RNG_CTRL_OFF)
#define RNG_STATUS   (DF_RNG_ARM_BASE + DF_RNG_STATUS_OFF)
#define RNG_DATA     (DF_RNG_ARM_BASE + DF_RNG_DATA_OFF)

#define NWORDS       1179648u      // our choice: 4.5 MiB per capture, two captures = 9 MiB
#define NBLOCKS      18u           // our choice: 256 KiB per BULK block
#define BUF_ARM      0x01000000u   // our choice: above the program image, below libpi's stacks
#define BUF_BYTES    (NWORDS * 4u)
#define STACK_LOW    0x07000000u   // libpi's second stack top (HOST-LESSONS, Memory); stays clear
#define MAX_POLLS    400000000u    // our choice: far above ~1.3 STATUS reads per us for ~46 s

void notmain(void) {
    uint32_t start[8];
    for(unsigned i = 0; i < 8; i++)
        start[i] = GET32(DF_RNG_ARM_BASE + 4 * i);

    printk("R14 capture: RNG at %x, %d words into ARM %x..%x, %d blocks\n",
           DF_RNG_ARM_BASE, NWORDS, BUF_ARM, BUF_ARM + BUF_BYTES, NBLOCKS);
    for(unsigned i = 0; i < 8; i++)
        printk("R14 START +%x = %x\n", 4 * i, start[i]);
    printk("R14 START CTRL bit0=%d count=%d\n", start[0] & DF_RNG_CTRL_RBGEN,
           (start[1] & DF_RNG_STATUS_RND_VAL_MASK) >> DF_RNG_STATUS_RND_VAL_SHIFT);

    timing_clocks();

    uint32_t mem_base = 0, mem_size = 0;
    host_mbox_status_t ms = host_fw_arm_memory(&mem_base, &mem_size);
    extern char __prog_end__[];
    uint32_t prog_end = (uint32_t)__prog_end__;
    printk("R14 ARM memory base=%x size=%x (%s), program end %x\n", mem_base, mem_size,
           host_mbox_strerror(ms), prog_end);
    if(ms != HOST_MBOX_OK || mem_base != 0 || prog_end > BUF_ARM ||
       BUF_ARM + BUF_BYTES > STACK_LOW || BUF_ARM + BUF_BYTES > mem_size) {
        printk("R14 FAILED: buffer does not fit the ARM memory\n");
        return;
    }
    volatile uint32_t *buf = (volatile uint32_t *)BUF_ARM;

    PUT32(RNG_CTRL, DF_RNG_CTRL_RBGEN);
    printk("R14 WRITE CTRL(+0x0) <- %x\n", DF_RNG_CTRL_RBGEN);

    uint32_t t0 = timer_get_usec(), t_first = 0;
    unsigned got = 0, polls = 0, batches = 0, maxcnt = 0;
    while(got < NWORDS && polls < MAX_POLLS) {
        uint32_t st = GET32(RNG_STATUS);
        unsigned n = (st & DF_RNG_STATUS_RND_VAL_MASK) >> DF_RNG_STATUS_RND_VAL_SHIFT;
        polls++;
        if(!n)
            continue;
        if(!batches)
            t_first = timer_get_usec();
        batches++;
        if(n > maxcnt)
            maxcnt = n;
        for(unsigned i = 0; i < n && got < NWORDS; i++)
            buf[got++] = GET32(RNG_DATA);
    }
    uint32_t t1 = timer_get_usec();

    PUT32(RNG_CTRL, 0);
    printk("R14 WRITE CTRL(+0x0) <- 0\n");
    timing_ccnt_restore();

    uint32_t fill_us = t1 - t0, steady_us = t1 - t_first;
    uint32_t wps = steady_us ? (uint32_t)(((uint64_t)(got - 1) * 1000000u + steady_us / 2) / steady_us) : 0;
    printk("R14 FILL words=%d fill_us=%d first_word_us=%d steady_us=%d words_per_s=%d\n",
           got, fill_us, t_first - t0, steady_us, wps);
    printk("R14 STATUS reads %d, batches %d, max count %d\n", polls, batches, maxcnt);
    if(got != NWORDS) {
        printk("R14 FAILED: %d of %d words\n", got, NWORDS);
        return;
    }

    uint32_t crc = our_crc32((const void *)BUF_ARM, BUF_BYTES);
    printk("R14 BUFFER crc32=%x\n", crc);
    const unsigned blk = BUF_BYTES / NBLOCKS;
    for(unsigned b = 0; b < NBLOCKS; b++) {
        char name[8] = "r14-b00";
        name[5] = '0' + b / 10;
        name[6] = '0' + b % 10;
        host_bulk_tx(name, (const volatile uint8_t *)BUF_ARM + b * blk, blk);
    }
    printk("R14 DONE words=%d crc32=%x\n", got, crc);
}
