// R6: DRAM-reach control and single-bit-flip latency sweep (address-mapping).
//
// Timed loads are made by our VPU code (src/vpu/r6-dram-latency.s) through
// EXECUTE_CODE, timed with the ARM-timer free-running counter at pre-scale 0
// (4 ns counts, H13/H14; rate checked against CLO here).  One trial is one
// warm-up load of A, then 64 loads alternating A, B, A, B, ... (B = A for one
// repeated line); a trial's time is counter after - counter before, in counts
// for the 64 loads (per load = time / 64).  The ARM only waits on the mailbox
// during a call.  Loads only: the kernel's one store goes to our result word.
//
//   R6.owned_ram   ARM RAM range from host_mem_check (above the image and a
//                  1 MiB scratch area, up to the ARM memory size) and our own
//                  GPU block (largest ALLOCATE grants from 64 MiB down, halving);
//                  every timed address is checked to lie in one of them.
//   R6.dram_reach  32 bases, 100 trials each: line A through 0x4 (L2) and
//                  through 0xC (direct).  Positive: every 0x4 trial is faster
//                  than every 0xC trial.  Control: 0xC alternating A, A+32
//                  has a median no lower than 0xC A repeated, to within one
//                  count per 64-load total (the counter's resolution).
//                  VPU interrupts are off during each trial (r6-dram-latency.s).
//   R6.bit_sweep   same bases, every bit i = 5.. for which A xor 2^i is owned:
//                  0xC alternating A, A xor 2^i, 100 trials.  Each bit's pooled
//                  distribution is logged.  Classes: bit medians split at their
//                  largest gap.  Positive: two classes, and every (base, bit)
//                  median of the slow class is above every one of the fast
//                  class (the unit of a distribution is one pair's 100-trial
//                  median; the pooled trial distributions are logged as well).
//   R6.raw_out     every per-trial time and the record index go out with
//                  host_bulk_tx; code/tools/amap-sweep.py checks the CRCs and
//                  writes the host summary.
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

#define PRESCALE      0                // our choice (H14): counter at the core clock, 4 ns
#define CAL_US        1000u            // our choice: rate check interval
#define N_TRIALS      100              // check: 100 trials
#define N_PAIRS       32               // check: 64 loads per trial
#define N_LOADS       (2 * N_PAIRS)
#define N_BASES       32               // check: 32 bases
#define LINE          32u              // check: 32-byte line
#define BIT_LO        5                // check: bits from 5
#define BIT_HI        29               // physical address bits are 29:0 (mpath.alias.phys_mask)
#define N_BITS        (BIT_HI - BIT_LO + 1)
#define GPU_TRY       (64u << 20)      // check: start at 64 MiB
#define GPU_MIN       (1u << 20)       // our choice: give up below 1 MiB
#define GPU_RESERVED  0x10000u         // our choice: code page and margin, no bases in it
#define MIB           (1u << 20)
#define SCRATCH       MIB              // our choice: raw results above the image
#define SENTINEL      0xA5A5A5A5u      // our choice
#define COUNT_RES     1                // one counter count per 64-load total (two reads)

enum { K_L2 = 0, K_DIRECT = 1, K_NEIGH = 2, K_BIT = 3 };
typedef struct { uint32_t kind, a, b, bit; } rec_t;   // a, b: bus addresses as timed
#define MAX_RECS      (3 * N_BASES + N_BASES * N_BITS)

static volatile uint32_t res[N_TRIALS] __attribute__((aligned(32)));
static uint32_t fn, alo, ahi, gpu_phys, gpu_size;
static rec_t *recs;                     // scratch area
static uint32_t *trials;                // scratch area, N_TRIALS words per record
static unsigned n_recs, n_bad_owned;
static uint32_t base[N_BASES];          // physical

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

// one timed series; the record and its trials go to the scratch area
static int series(uint32_t kind, uint32_t a, uint32_t b, uint32_t bit) {
    if(n_recs >= MAX_RECS)
        return 0;
    if(!owned(a & PHYS_MASK) || !owned(b & PHYS_MASK)) {
        n_bad_owned++;
        t_note("NOT OWNED: kind %d a %x b %x", kind, a, b);
        return 0;
    }
    int ok = exec(a, b);
    rec_t *r = &recs[n_recs];
    r->kind = kind;
    r->a = a;
    r->b = b;
    r->bit = bit;
    for(unsigned i = 0; i < N_TRIALS; i++)
        trials[n_recs * N_TRIALS + i] = ok ? res[i] : 0;
    n_recs++;
    return ok;
}

static void shellsort(uint32_t *a, unsigned n) {
    static const unsigned gaps[] = { 1750, 701, 301, 132, 57, 23, 10, 4, 1 };
    for(unsigned g = 0; g < sizeof gaps / sizeof gaps[0]; g++)
        for(unsigned i = gaps[g]; i < n; i++) {
            uint32_t t = a[i];
            unsigned j = i;
            for(; j >= gaps[g] && a[j - gaps[g]] > t; j -= gaps[g])
                a[j] = a[j - gaps[g]];
            a[j] = t;
        }
}

// counts for 64 loads -> per-load "x.yy" counts
static const char *pl(uint32_t t, char *b) {
    uint32_t h = (t * 100 + N_LOADS / 2) / N_LOADS;
    snprintk(b, 16, "%d.%d%d", h / 100, (h / 10) % 10, h % 10);
    return b;
}

#define POOL_MAX (N_BASES * N_TRIALS)
static uint32_t pool[POOL_MAX];

typedef struct { uint32_t n, min, p10, med, p90, max; } dist_t;

// sorted pool -> stats, and a log line pair: stats and histogram of per-load counts
static dist_t dist(const char *tag, uint32_t *v, unsigned n) {
    dist_t d = { 0 };
    if(!n) {
        t_note("%s: no trials", tag);
        return d;
    }
    shellsort(v, n);
    d.n = n;
    d.min = v[0];
    d.p10 = v[n / 10];
    d.med = v[n / 2];
    d.p90 = v[(n * 9) / 10];
    d.max = v[n - 1];
    char b0[16], b1[16], b2[16], b3[16], b4[16];
    t_note("%s: n=%d per-load counts min=%s p10=%s median=%s p90=%s max=%s (64-load totals "
           "%d/%d/%d/%d/%d)", tag, n, pl(d.min, b0), pl(d.p10, b1), pl(d.med, b2),
           pl(d.p90, b3), pl(d.max, b4), d.min, d.p10, d.med, d.p90, d.max);
    char line[200];
    line[0] = 0;
    for(unsigned i = 0; i < n;) {
        uint32_t k = v[i] / N_LOADS;
        unsigned j = i;
        while(j < n && v[j] / N_LOADS == k)
            j++;
        unsigned l = strlen(line);
        if(l > 150) {
            t_note("%s hist %s", tag, line);
            line[0] = 0;
            l = 0;
        }
        snprintk(line + l, sizeof line - l, " %d:%d", k, j - i);
        i = j;
    }
    t_note("%s hist (per-load count:trials)%s", tag, line);
    return d;
}

// all trials of records of <kind> (and <bit> for K_BIT) into pool
static unsigned gather(uint32_t kind, uint32_t bit) {
    unsigned n = 0;
    for(unsigned r = 0; r < n_recs; r++)
        if(recs[r].kind == kind && (kind != K_BIT || recs[r].bit == bit))
            for(unsigned i = 0; i < N_TRIALS && n < POOL_MAX; i++)
                pool[n++] = trials[r * N_TRIALS + i];
    return n;
}

static uint32_t rec_median(unsigned r) {
    uint32_t s[N_TRIALS];
    for(unsigned i = 0; i < N_TRIALS; i++)
        s[i] = trials[r * N_TRIALS + i];
    shellsort(s, N_TRIALS);
    return s[N_TRIALS / 2];
}

static uint32_t lcg = 0x52360001u;      // our choice: fixed seed, same bases every run
static uint32_t rnd(void) { lcg = lcg * 1664525u + 1013904223u; return lcg >> 8; }

// base in [lo, lo + span), 32-byte aligned
static uint32_t pick(uint32_t lo, uint32_t span) {
    return lo + (rnd() % (span / LINE)) * LINE;
}

static void choose_bases(void) {
    // 16 in our GPU block, 8 in ARM RAM where A | 2^27 lands in the block
    // (so bit 27 can be swept), 8 spread over the whole ARM range.
    uint32_t glo = gpu_phys + GPU_RESERVED, gspan = gpu_size - GPU_RESERVED - 2 * LINE;
    for(unsigned k = 0; k < 16; k++)
        base[k] = pick(glo + k * (gspan / 16), gspan / 16);
    uint32_t bit27 = 1u << 27;
    uint32_t slo = (glo & ~bit27), shi = slo + gspan;
    if(gpu_phys & bit27 && slo >= alo && shi + 2 * LINE <= ahi) {
        for(unsigned k = 0; k < 8; k++)
            base[16 + k] = pick(slo + k * (gspan / 8), gspan / 8);
        t_note("bases 16..23 in ARM RAM under the block (phys %x..%x)", slo, shi);
    } else {
        for(unsigned k = 0; k < 8; k++)
            base[16 + k] = pick(alo + k * ((ahi - alo - 2 * LINE) / 8), (ahi - alo - 2 * LINE) / 8);
        t_note("block's bit-27 shadow not in ARM range: bases 16..23 spread instead");
    }
    uint32_t aspan = ahi - alo - 2 * LINE;
    for(unsigned k = 0; k < 8; k++)
        base[24 + k] = pick(alo + k * (aspan / 8), aspan / 8);
    for(unsigned k = 0; k < N_BASES; k += 8)
        t_note("bases[%d..] phys %x %x %x %x %x %x %x %x", k, base[k], base[k + 1], base[k + 2],
               base[k + 3], base[k + 4], base[k + 5], base[k + 6], base[k + 7]);
}

static int dram_reach(void) {
    int ok = 1;
    for(unsigned k = 0; k < N_BASES; k++) {
        uint32_t a = base[k];
        ok &= series(K_L2, COH(a), COH(a), 0);
        ok &= series(K_DIRECT, DIRECT(a), DIRECT(a), 0);
        ok &= series(K_NEIGH, DIRECT(a), DIRECT(a + LINE), 0);
    }
    unsigned n = gather(K_L2, 0);
    dist_t l2 = dist("reach 0x4 A repeated", pool, n);
    n = gather(K_DIRECT, 0);
    dist_t dc = dist("reach 0xC A repeated", pool, n);
    n = gather(K_NEIGH, 0);
    dist_t nb = dist("reach 0xC A,A+32 alternating", pool, n);
    char b0[16], b1[16], b2[16], b3[16];
    int pos = ok && l2.n && dc.n && l2.max < dc.min;
    // "no less": within one count, the resolution of a two-read interval
    // (a line-fill buffer would make A,A+32 ~11 counts per load faster, as 0x4)
    int ctl = ok && nb.n && nb.med + COUNT_RES >= dc.med;
    t_note("reach: 0x4 max %s < 0xC min %s: %d; control 0xC A,A+32 median %s >= A median %s: %d",
           pl(l2.max, b0), pl(dc.min, b1), pos, pl(nb.med, b2), pl(dc.med, b3), ctl);
    t_result("reach_l2_max_x64", l2.max);
    t_result("reach_direct_min_x64", dc.min);
    t_result("reach_direct_med_x64", dc.med);
    t_result("reach_neigh_med_x64", nb.med);
    t_check("R6.dram_reach", pos && ctl, "0x4 all faster than 0xC (%d/%d trials), control %d",
            l2.n, dc.n, ctl);
    return pos && ctl;
}

static void bit_sweep(void) {
    int ok = 1;
    unsigned skipped[N_BITS] = { 0 };
    for(unsigned k = 0; k < N_BASES; k++)
        for(unsigned i = BIT_LO; i <= BIT_HI; i++) {
            uint32_t a = base[k], b = a ^ (1u << i);
            if(!owned(b)) {
                skipped[i - BIT_LO]++;
                continue;
            }
            ok &= series(K_BIT, DIRECT(a), DIRECT(b), i);
        }
    // per-bit pooled distributions and bit medians
    uint32_t bmed[N_BITS];
    unsigned have[N_BITS];
    for(unsigned i = BIT_LO; i <= BIT_HI; i++) {
        unsigned n = gather(K_BIT, i);
        have[i - BIT_LO] = n / N_TRIALS;
        char tag[40];
        snprintk(tag, sizeof tag, "bit %d (%d bases, %d skipped)", i, n / N_TRIALS,
                 skipped[i - BIT_LO]);
        dist_t d = dist(tag, pool, n);
        bmed[i - BIT_LO] = d.med;
    }
    // per-(base, bit) medians, one line per bit
    uint32_t pmin[N_BITS], pmax[N_BITS];
    for(unsigned i = BIT_LO; i <= BIT_HI; i++) {
        pmin[i - BIT_LO] = ~0u;
        pmax[i - BIT_LO] = 0;
        char line[220];
        line[0] = 0;
        for(unsigned r = 0; r < n_recs; r++) {
            if(recs[r].kind != K_BIT || recs[r].bit != i)
                continue;
            uint32_t m = rec_median(r);
            pmin[i - BIT_LO] = m < pmin[i - BIT_LO] ? m : pmin[i - BIT_LO];
            pmax[i - BIT_LO] = m > pmax[i - BIT_LO] ? m : pmax[i - BIT_LO];
            unsigned l = strlen(line);
            if(l < 200)
                snprintk(line + l, sizeof line - l, " %d", m);
        }
        if(have[i - BIT_LO])
            t_note("bit %d pair medians (64-load totals, base order):%s", i, line);
    }
    // classes: sort the bit medians, split at the largest gap
    uint32_t s[N_BITS];
    unsigned ns = 0;
    for(unsigned i = 0; i < N_BITS; i++)
        if(have[i])
            s[ns++] = bmed[i];
    shellsort(s, ns);
    uint32_t gap = 0, cut = 0;
    for(unsigned i = 1; i < ns; i++)
        if(s[i] - s[i - 1] > gap) {
            gap = s[i] - s[i - 1];
            cut = (s[i] + s[i - 1] + 1) / 2;
        }
    uint32_t fast_max = 0, slow_min = ~0u;
    unsigned n_fast = 0, n_slow = 0;
    char fl[120], sl[120];
    fl[0] = sl[0] = 0;
    for(unsigned i = 0; i < N_BITS; i++) {
        if(!have[i])
            continue;
        int slow = bmed[i] >= cut;
        char *l = slow ? sl : fl;
        unsigned len = strlen(l);
        snprintk(l + len, 120 - len, " %d", i + BIT_LO);
        if(slow) {
            n_slow++;
            slow_min = pmin[i] < slow_min ? pmin[i] : slow_min;
        } else {
            n_fast++;
            fast_max = pmax[i] > fast_max ? pmax[i] : fast_max;
        }
    }
    char b0[16], b1[16], b2[16];
    t_note("classes: cut %s per load (largest gap %s between bit medians)", pl(cut, b0),
           pl(gap, b1));
    t_note("fast class bits:%s (largest pair median %s)", fl, pl(fast_max, b2));
    t_note("slow class bits:%s (smallest pair median %s)", sl, pl(slow_min, b0));
    // the pooled trial distributions of the two classes, for the reader
    unsigned n = 0;
    for(unsigned i = 0; i < N_BITS; i++)
        if(have[i] && bmed[i] < cut)
            for(unsigned r = 0; r < n_recs; r++)
                if(recs[r].kind == K_BIT && recs[r].bit == i + BIT_LO)
                    for(unsigned t = 0; t < N_TRIALS && n < POOL_MAX; t++)
                        pool[n++] = trials[r * N_TRIALS + t];
    t_note("(fast-class pool is capped at %d trials)", POOL_MAX);
    dist("fast class (pooled)", pool, n);
    n = 0;
    for(unsigned i = 0; i < N_BITS; i++)
        if(have[i] && bmed[i] >= cut)
            for(unsigned r = 0; r < n_recs; r++)
                if(recs[r].kind == K_BIT && recs[r].bit == i + BIT_LO)
                    for(unsigned t = 0; t < N_TRIALS && n < POOL_MAX; t++)
                        pool[n++] = trials[r * N_TRIALS + t];
    t_note("(slow-class pool is capped at %d trials)", POOL_MAX);
    dist("slow class (pooled)", pool, n);
    int pos = ok && n_fast && n_slow && fast_max < slow_min;
    t_result("sweep_fast_max_x64", fast_max);
    t_result("sweep_slow_min_x64", slow_min);
    t_check("R6.bit_sweep", pos, "%d fast bits, %d slow bits, fast max %d < slow min %d (x64)",
            n_fast, n_slow, fast_max, slow_min);
}

void notmain(void) {
    t_begin("R6");
    host_abort_install();
    t_note("system timer CLO at entry: %d us", GET32(CLO_ARM));
    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    // ------------------------------------------------ R6.owned_ram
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
    trials = (uint32_t *)(scr + MAX_RECS * sizeof(rec_t));
    mok &= scr + MAX_RECS * sizeof(rec_t) + MAX_RECS * N_TRIALS * 4 <= alo && ahi > alo;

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
    if(!t_check("R6.setup", mok && have_gpu, "ARM range ok %d, GPU block %x", mok, gpu_size)) {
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

    choose_bases();
    uint32_t c0 = GET32(CLO_ARM);
    int reach = rc == 0 && dram_reach();
    unsigned reach_recs = n_recs;
    uint32_t c1 = GET32(CLO_ARM);
    if(rc == 0)
        bit_sweep();
    uint32_t c2 = GET32(CLO_ARM);
    int rrc = host_cyc_freecnt_restore(ctl0);
    t_note("ARM timer CTL restored to %x (rc %d), reads %x", ctl0, rrc, host_cyc_armtimer_ctl());
    t_note("reach %d records in %d us, sweep %d records in %d us (incl. logging)", reach_recs,
           c1 - c0, n_recs - reach_recs, c2 - c1);
    (void)reach;

    t_note("records not owned (refused, not timed): %d", n_bad_owned);
    t_check("R6.owned_ram", mok && have_gpu && n_bad_owned == 0,
            "every timed address in ARM %x..%x or GPU %x..%x", alo, ahi, gpu_phys,
            gpu_phys + gpu_size);

    // ------------------------------------------------ R6.raw_out
    t_note("raw format: r6-index = %d records x {kind (0 0x4 A,A; 1 0xC A,A; 2 0xC A,A+32; "
           "3 0xC A,A^2^bit), A bus, B bus, bit}; r6-trials = %d words per record, counts of "
           "4 ns per %d loads", n_recs, N_TRIALS, N_LOADS);
    host_bulk_tx("r6-index", recs, n_recs * sizeof(rec_t));
    host_bulk_tx("r6-trials", trials, n_recs * N_TRIALS * 4);
    t_check("R6.raw_out", n_recs > 0, "%d records, %d trial words shipped", n_recs,
            n_recs * N_TRIALS);

    uint32_t us = ~0u, rs = ~0u;
    host_vc_mem_unlock(handle, &us);
    host_vc_mem_release(handle, &rs);
    t_note("GPU block unlock=%x release=%x", us, rs);
    t_end();
}
