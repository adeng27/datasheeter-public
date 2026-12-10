// R7: bit-pair latency sweep (address-mapping), timed with the R6 kernel.
//
// Same method as R6 (code/tests/r6-dram-latency.c): our VPU code
// (src/vpu/r6-dram-latency.s) through EXECUTE_CODE does, per trial, one
// warm-up load of A, then 64 loads A, B, A, B, ... through the 0xC direct
// alias with VPU interrupts off, timed with the ARM-timer free-running counter
// at pre-scale 0 (4 ns counts).  The ARM only waits on the mailbox meanwhile.
//
//   R7.pair_sweep  every pair of bits (i, j), i < j, among R6's swept bits
//                  5..29: A against A xor 2^i xor 2^j, 50 trials, for at least
//                  16 bases whose partner is owned (taken in a fixed order from
//                  a 64-base candidate pool over our ARM range and our GPU
//                  block).  Pairs no candidate can reach (bit 28 or 29: the
//                  partner is at or above 256 MiB, never owned) are logged and
//                  left unknown, as in R6.  Positive: every reachable pair has
//                  16 bases, every call returned all its trials, no address
//                  outside owned RAM was timed.  Raw times go out with
//                  host_bulk_tx; code/tools/amap-fit.py checks the CRCs.
//                  Extra records for the fit (not part of the check): 0xC A,A
//                  (row hit reference) and the triple flip 2^12^2^13^2^14 (the
//                  three bits R6 put in its middle class) on the first 16
//                  candidates, to test whether those bits are independent bank
//                  inputs.
#include "host.h"
#include "host-hw.h"
#include "host-cyc.h"
#include "host-vcexec.h"
#include "memmap.h"
#include "device-facts.h"
#include "dtest.h"
#include "vpu-r6-dram-latency.h"

#define CLO_ARM       HW_ARM(HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO)
#define FREE_BUS      (HF_CYC_ARMTIMER_BASE_BUS + HF_CYC_ARMTIMER_FREECNT)
#define FREE_ARM      HW_ARM(FREE_BUS)
#define COH(p)        ((p) | HF_VCEXEC_ARM_COHERENT_ALIAS)     // 0x4 alias
#define DIRECT(p)     ((p) | HF_VCEXEC_BUS_ALIAS_MASK)         // 0xC alias (l2c.alias.c_bypass)
#define PHYS_MASK     (~HF_VCEXEC_BUS_ALIAS_MASK)

#define PHY_BLOCK     0x1000u          // our choice: guard a whole 4 KiB page per PHY block (as R2)
#define SDC_GUARD_LEN 0x1000u          // our choice: whole SDC page (as R2)
#define CM_SDC_LEN    8u               // CM_SDCCTL + CM_SDCDIV

#define PRESCALE      0                // our choice (H14, R6): counter at the core clock, 4 ns
#define CAL_US        1000u            // our choice: rate check interval
#define N_TRIALS      50               // check: 50 trials
#define N_PAIRS       32               // R6 kernel: 64 loads per trial
#define N_LOADS       (2 * N_PAIRS)
#define N_BASES       16               // check: at least 16 bases per pair
#define N_CAND        64               // our choice: candidate pool
#define LINE          32u              // 32-byte line (R6)
#define BIT_LO        5                // R6's swept bits 5..29
#define BIT_HI        29
#define N_BITS        (BIT_HI - BIT_LO + 1)
#define N_BITPAIRS    (N_BITS * (N_BITS - 1) / 2)
#define TRIPLE        ((1u << 12) | (1u << 13) | (1u << 14))   // R6's middle-class bits
#define GPU_TRY       (64u << 20)      // as R6
#define GPU_MIN       (1u << 20)
#define GPU_RESERVED  0x10000u         // as R6: code page and margin, no bases in it
#define MIB           (1u << 20)
#define SCRATCH       MIB              // our choice: raw results above the image
#define SENTINEL      0xA5A5A5A5u      // our choice
#define T_MAX         0xFFFFu          // raw times ship as 16-bit words (saturated, counted)

enum { K_DIRECT = 1, K_PAIR = 4, K_TRIPLE = 5 };
typedef struct { uint32_t kind, a, b, mask; } rec_t;   // a, b: bus addresses; mask = a ^ b
#define MAX_RECS      (N_BITPAIRS * N_BASES + 2 * N_BASES)

static volatile uint32_t res[N_TRIALS] __attribute__((aligned(32)));
static uint32_t fn, alo, ahi, gpu_phys, gpu_size;
static rec_t *recs;                     // scratch area
static uint16_t *trials;                // scratch area, N_TRIALS halfwords per record
static unsigned n_recs, n_bad_owned, n_bad_exec, n_sat, n_unaligned;
static uint32_t cand[N_CAND];           // physical

static int in_arm(uint32_t p) { return p >= alo && p + LINE <= ahi; }
static int in_gpu(uint32_t p) { return p >= gpu_phys && p + LINE <= gpu_phys + gpu_size; }
static int owned(uint32_t p) { return in_arm(p) || in_gpu(p); }

static int exec(uint32_t a, uint32_t b) {
    uint32_t r[6] = { HW_RAM_BUS((uint32_t)res), FREE_BUS, a, b, N_TRIALS, N_PAIRS };
    uint32_t out = SENTINEL;
    for(unsigned i = 0; i < N_TRIALS; i++)
        res[i] = SENTINEL;
    dev_barrier();
    host_mbox_status_t s = host_vc_exec(fn, r, &out);
    dev_barrier();
    int ok = s == HOST_MBOX_OK && out == 0;
    for(unsigned i = 0; i < N_TRIALS; i++)
        ok &= res[i] != SENTINEL;
    if(!ok)
        t_note("exec %x/%x: %s r0=%x", a, b, host_mbox_strerror(s), out);
    return ok;
}

// one timed series of physical a against a ^ mask; record and trials to scratch
static int series(uint32_t kind, uint32_t a, uint32_t mask) {
    uint32_t b = a ^ mask;
    if(n_recs >= MAX_RECS)
        return 0;
    if(a & (LINE - 1)) {
        n_unaligned++;
        t_note("UNALIGNED base %x (not timed)", a);
        return 0;
    }
    if(!owned(a) || !owned(b)) {
        n_bad_owned++;
        t_note("NOT OWNED: kind %d a %x b %x", kind, a, b);
        return 0;
    }
    int ok = exec(DIRECT(a), DIRECT(b));
    n_bad_exec += !ok;
    rec_t *r = &recs[n_recs];
    r->kind = kind;
    r->a = DIRECT(a);
    r->b = DIRECT(b);
    r->mask = mask;
    for(unsigned i = 0; i < N_TRIALS; i++) {
        uint32_t t = ok ? res[i] : 0;
        if(t > T_MAX) {
            n_sat++;
            t = T_MAX;
        }
        trials[n_recs * N_TRIALS + i] = t;
    }
    n_recs++;
    return ok;
}

static void shellsort(uint32_t *a, unsigned n) {
    static const unsigned gaps[] = { 701, 301, 132, 57, 23, 10, 4, 1 };
    for(unsigned g = 0; g < sizeof gaps / sizeof gaps[0]; g++)
        for(unsigned i = gaps[g]; i < n; i++) {
            uint32_t t = a[i];
            unsigned j = i;
            for(; j >= gaps[g] && a[j - gaps[g]] > t; j -= gaps[g])
                a[j] = a[j - gaps[g]];
            a[j] = t;
        }
}

#define POOL_MAX (N_BASES * N_TRIALS)
static uint32_t pool[POOL_MAX];

// pooled trials of records [r0, r1) -> "n min/med/max" (64-load totals)
static void pooled(unsigned r0, unsigned r1, uint32_t *mn, uint32_t *md, uint32_t *mx,
                   unsigned *n_out) {
    unsigned n = 0;
    for(unsigned r = r0; r < r1; r++)
        for(unsigned i = 0; i < N_TRIALS && n < POOL_MAX; i++)
            pool[n++] = trials[r * N_TRIALS + i];
    *n_out = n;
    *mn = *md = *mx = 0;
    if(!n)
        return;
    shellsort(pool, n);
    *mn = pool[0];
    *md = pool[n / 2];
    *mx = pool[n - 1];
}

static uint32_t lcg = 0x52370001u;      // our choice: fixed seed, same candidates every run
static uint32_t rnd(void) { lcg = lcg * 1664525u + 1013904223u; return lcg >> 8; }

// line-aligned base in [lo, lo + span); the strata widths below are not
// multiples of LINE, so align the start (R7-20261203-182927.log: unaligned
// bases made every load ~35 times slower)
static uint32_t pick(uint32_t lo, uint32_t span) {
    uint32_t a = HW_ALIGN_UP(lo, LINE);
    return a + (rnd() % ((span - (a - lo)) / LINE)) * LINE;
}

// 64 candidates in a fixed interleaved order: G S G A G S G A ...
// G: 32 in our GPU block (32 strata); S: 16 in ARM RAM under the block's bit-27
// shadow (so pairs with bit 27 have partners in the block); A: 16 spread over
// the whole ARM range.
static void choose_cands(void) {
    uint32_t glo = gpu_phys + GPU_RESERVED, gspan = gpu_size - GPU_RESERVED - 2 * LINE;
    uint32_t bit27 = 1u << 27;
    uint32_t slo = glo & ~bit27;
    int shadow = (gpu_phys & bit27) && slo >= alo && slo + gspan + 2 * LINE <= ahi;
    uint32_t aspan = ahi - alo - 2 * LINE;
    unsigned g = 0, s = 0, a = 0, na = shadow ? 16 : 32;
    for(unsigned k = 0; k < N_CAND; k++) {
        unsigned slot = k % 4;
        if(slot == 0 || slot == 2) {
            cand[k] = pick(glo + g * (gspan / 32), gspan / 32);
            g++;
        } else if(slot == 1 && shadow) {
            cand[k] = pick(slo + s * (gspan / 16), gspan / 16);
            s++;
        } else {
            cand[k] = pick(alo + a * (aspan / na), aspan / na);
            a++;
        }
    }
    t_note("candidates: %d GPU block, %d under the block's bit-27 shadow (phys %x..%x), %d ARM "
           "spread", g, s, shadow ? slo : 0, shadow ? slo + gspan : 0, a);
    for(unsigned k = 0; k < N_CAND; k += 8)
        t_note("cand[%d..] phys %x %x %x %x %x %x %x %x", k, cand[k], cand[k + 1], cand[k + 2],
               cand[k + 3], cand[k + 4], cand[k + 5], cand[k + 6], cand[k + 7]);
}

static int pair_sweep(void) {
    int ok = 1;
    unsigned n_full = 0, n_none = 0, n_short = 0;
    // references on the first 16 candidates: 0xC A,A and the triple flip
    unsigned r0 = n_recs;
    for(unsigned k = 0; k < N_BASES; k++)
        series(K_DIRECT, cand[k], 0);
    uint32_t mn, md, mx;
    unsigned n;
    pooled(r0, n_recs, &mn, &md, &mx, &n);
    t_note("ref 0xC A,A: n=%d min %d median %d max %d (64-load totals)", n, mn, md, mx);
    r0 = n_recs;
    for(unsigned k = 0; k < N_CAND && n_recs - r0 < N_BASES; k++)
        if(owned(cand[k] ^ TRIPLE))
            series(K_TRIPLE, cand[k], TRIPLE);
    pooled(r0, n_recs, &mn, &md, &mx, &n);
    t_note("ref triple 12^13^14: %d bases n=%d min %d median %d max %d", n_recs - r0, n, mn, md,
           mx);

    for(unsigned i = BIT_LO; i <= BIT_HI; i++)
        for(unsigned j = i + 1; j <= BIT_HI; j++) {
            uint32_t mask = (1u << i) | (1u << j);
            r0 = n_recs;
            for(unsigned k = 0; k < N_CAND && n_recs - r0 < N_BASES; k++)
                if(owned(cand[k] ^ mask))
                    series(K_PAIR, cand[k], mask);
            unsigned got = n_recs - r0;
            if(got == 0) {
                n_none++;
                t_note("pair %d %d: no candidate has an owned partner (unknown)", i, j);
                continue;
            }
            pooled(r0, n_recs, &mn, &md, &mx, &n);
            t_note("pair %d %d: %d bases n=%d min %d median %d max %d", i, j, got, n, mn, md, mx);
            if(got >= N_BASES) {
                n_full++;
            } else {
                n_short++;
                ok = 0;
                t_note("pair %d %d: only %d bases", i, j, got);
            }
        }
    t_note("pairs: %d with %d bases, %d short, %d unreachable (of %d)", n_full, N_BASES, n_short,
           n_none, N_BITPAIRS);
    t_note("calls failed %d, addresses refused (not owned) %d, unaligned bases %d, saturated "
           "trials %d", n_bad_exec, n_bad_owned, n_unaligned, n_sat);
    ok &= n_full > 0 && n_bad_exec == 0 && n_bad_owned == 0 && n_unaligned == 0 && n_sat == 0;
    t_result("pairs_full", n_full);
    t_result("pairs_unreachable", n_none);
    return ok;
}

void notmain(void) {
    t_begin("R7");
    host_abort_install();
    t_note("system timer CLO at entry: %d us", GET32(CLO_ARM));
    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    // owned ranges, as R6
    uint32_t scr = HW_ALIGN_UP((uint32_t)__prog_end__, MIB);
    uint32_t mbase = 0, msize = 0;
    int mok = host_mem_check(scr, scr + SCRATCH + MIB, &mbase, &msize);
    alo = scr + SCRATCH;
    ahi = msize;
    t_note("host_mem_check: ok %d, ARM memory base %x size %x, image end %x", mok, mbase, msize,
           (uint32_t)__prog_end__);
    t_note("ARM range (timed): phys %x..%x (bus 0xC %x..%x); scratch phys %x..%x (not timed)",
           alo, ahi, DIRECT(alo), DIRECT(ahi), scr, alo);
    recs = (rec_t *)scr;
    trials = (uint16_t *)(scr + MAX_RECS * sizeof(rec_t));
    mok &= scr + MAX_RECS * sizeof(rec_t) + MAX_RECS * N_TRIALS * 2 <= alo && ahi > alo;

    uint32_t handle = 0, bus = 0;
    host_mbox_status_t s = HOST_MBOX_OK;
    for(uint32_t size = GPU_TRY; size >= GPU_MIN && !bus; size /= 2) {
        static const uint32_t aligns[2] = { 0, 4096 };   // 0: align = size
        for(unsigned j = 0; j < 2 && !bus; j++) {
            uint32_t al = aligns[j] ? aligns[j] : size;
            handle = 0;
            s = host_vc_mem_alloc(size, al, HF_VCEXEC_MEM_FLAG_DIRECT, &handle);
            t_note("ALLOCATE %x align %x: %s handle %x", size, al, host_mbox_strerror(s), handle);
            if(s != HOST_MBOX_OK || !handle)
                continue;
            s = host_vc_mem_lock(handle, &bus);
            t_note("LOCK handle %x: %s bus %x", handle, host_mbox_strerror(s), bus);
            if(s == HOST_MBOX_OK && bus) {
                gpu_size = size;
            } else {
                uint32_t rs = ~0u;
                host_vc_mem_release(handle, &rs);
                bus = 0;
            }
        }
    }
    gpu_phys = host_vc_bus_to_arm(bus);
    t_note("GPU block: handle %x bus %x size %x (%d MiB), ARM phys %x..%x, 0xC bus %x..%x", handle,
           bus, gpu_size, gpu_size >> 20, gpu_phys, gpu_phys + gpu_size, DIRECT(gpu_phys),
           DIRECT(gpu_phys + gpu_size));
    int have_gpu = bus && gpu_size;
    if(!t_check("R7.setup", mok && have_gpu, "ARM range ok %d, GPU block %x", mok, gpu_size)) {
        t_end();
        return;
    }
    volatile uint8_t *code = (volatile uint8_t *)gpu_phys;
    for(unsigned i = 0; i < VPU_R6_DRAM_LATENCY_SIZE; i++)
        code[i] = vpu_r6_dram_latency_image[i];
    dev_barrier();
    fn = COH(gpu_phys);

    uint32_t core_hz = 0;
    s = host_fw_clock_rate(HF_BCM_FW_CLK_CORE, &core_hz);
    int rc = 0;
    uint32_t ctl0 = host_cyc_freecnt_enable_prescale(PRESCALE, &rc);
    uint32_t t0 = GET32(CLO_ARM), n0 = GET32(FREE_ARM);
    while(GET32(CLO_ARM) - t0 < CAL_US)
        ;
    uint32_t t1 = GET32(CLO_ARM), n1 = GET32(FREE_ARM);
    t_note("GET_CLOCK_RATE CORE %s %d Hz; ARM timer CTL entry %x now %x (rc %d); counter %d "
           "counts in %d us CLO (expect ~%d)", host_mbox_strerror(s), core_hz, ctl0,
           host_cyc_armtimer_ctl(), rc, n1 - n0, t1 - t0, core_hz / 1000000 * (t1 - t0));

    choose_cands();
    uint32_t c0 = GET32(CLO_ARM);
    int ok = rc == 0 && pair_sweep();
    uint32_t c1 = GET32(CLO_ARM);
    int rrc = host_cyc_freecnt_restore(ctl0);
    t_note("ARM timer CTL restored to %x (rc %d), reads %x", ctl0, rrc, host_cyc_armtimer_ctl());
    t_note("sweep %d records in %d us (incl. logging)", n_recs, c1 - c0);

    t_note("raw format: r7-index = %d records x {kind (1 0xC A,A; 4 pair; 5 triple 12^13^14), "
           "A bus, B bus, mask = A ^ B}; r7-trials = %d little-endian 16-bit words per record, "
           "counts of 4 ns per %d loads", n_recs, N_TRIALS, N_LOADS);
    host_bulk_tx("r7-index", recs, n_recs * sizeof(rec_t));
    host_bulk_tx("r7-trials", trials, n_recs * N_TRIALS * 2);
    t_check("R7.pair_sweep", ok && n_recs > 0,
            "every reachable pair over %d bases x %d trials, %d records shipped (CRC on host)",
            N_BASES, N_TRIALS, n_recs);

    uint32_t us = ~0u, rs = ~0u;
    host_vc_mem_unlock(handle, &us);
    host_vc_mem_release(handle, &rs);
    t_note("GPU block unlock=%x release=%x", us, rs);
    t_end();
}
