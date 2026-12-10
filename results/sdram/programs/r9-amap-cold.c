// R9: held-out pairs for the address-mapping model, first hardware run after
// the broker's logged power cycle (address-mapping).  R8's program
// (tests/r8-amap-predict.c) with a new seed; check and BULK names say R9.
// The receipt for the cycle is built on the host by code/tools/amap-cold.py.
//
// Same method and kernel as R6/R7 (src/vpu/r6-dram-latency.s through
// EXECUTE_CODE: per trial one warm-up load of A, then 64 chained 0xC loads
// A, B, A, B, ... with VPU interrupts off, timed with the ARM-timer free
// counter at pre-scale 0, 4 ns counts).
//
//   R9.heldout_measure  N_HELDOUT pairs (A, B) drawn by a seeded generator,
//                  each address independently and uniformly over every owned
//                  32-byte line (our ARM range and our GPU block, as one
//                  union); 50 trials each; raw times with host_bulk_tx.  The
//                  seed and both ranges are logged so code/tools/amap-predict.py
//                  regenerates the same pairs and checks them against the
//                  shipped index.  Positive: every pair timed (all trials
//                  returned, owned, line aligned, no 16-bit saturation) and
//                  both ranges represented among the addresses.
//
// Generator (mirrored exactly by amap-predict.py):
//   lcg = SEED; rnd() = (lcg = lcg * 1664525 + 1013904223) >> 8   (24 bits)
//   u32() = rnd() << 8 | (rnd() & 0xFF)
//   line(): total = nA + nG lines; u = u32() until u < (0xFFFFFFFF / total) * total;
//           k = u % total; k < nA ? alo + 32 k : glo + 32 (k - nA)
//   pair p: A = line(), B = line()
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

#define PHY_BLOCK     0x1000u          // our choice: guard a whole 4 KiB page per PHY block (as R2)
#define SDC_GUARD_LEN 0x1000u          // our choice: whole SDC page (as R2)
#define CM_SDC_LEN    8u               // CM_SDCCTL + CM_SDCDIV

#define PRESCALE      0                // our choice (H14, R6): counter at the core clock, 4 ns
#define CAL_US        1000u            // our choice: rate check interval
#define N_TRIALS      50               // check: 50 trials
#define N_PAIRS       32               // R6 kernel: 64 loads per trial
#define N_LOADS       (2 * N_PAIRS)
#define N_HELDOUT     400              // our choice: >= 200 (check); ~1/8 same-bank expected
#define SEED          0x52390009u      // our choice: differs from R6 0x52360001, R7 0x52370001, R8 0x52380008
#define LINE          32u              // 32-byte line (R6)
#define GPU_TRY       (64u << 20)      // as R6/R7
#define GPU_MIN       (1u << 20)
#define GPU_RESERVED  0x10000u         // as R6/R7: kernel code page and margin, not timed
#define MIB           (1u << 20)
#define SCRATCH       MIB              // our choice: raw results above the image (not timed)
#define SENTINEL      0xA5A5A5A5u      // our choice
#define T_MAX         0xFFFFu          // raw times ship as 16-bit words (saturated, counted)

typedef struct { uint32_t kind, a, b, mask; } rec_t;   // as R7: kind 6 held-out; a, b bus; mask a ^ b
enum { K_HELDOUT = 6 };

static volatile uint32_t res[N_TRIALS] __attribute__((aligned(32)));
static uint32_t fn, alo, ahi, glo, ghi;
static rec_t *recs;                     // scratch area
static uint16_t *trials;                // scratch area, N_TRIALS halfwords per record
static unsigned n_recs, n_bad_owned, n_bad_exec, n_sat, n_unaligned, n_arm, n_gpu;

static int in_arm(uint32_t p) { return p >= alo && p + LINE <= ahi; }
static int in_gpu(uint32_t p) { return p >= glo && p + LINE <= ghi; }

static uint32_t lcg = SEED;
static uint32_t rnd(void) { lcg = lcg * 1664525u + 1013904223u; return lcg >> 8; }
static uint32_t u32(void) { uint32_t hi = rnd(); return hi << 8 | (rnd() & 0xFF); }

static uint32_t line(void) {
    uint32_t na = (ahi - alo) / LINE, ng = (ghi - glo) / LINE, total = na + ng;
    uint32_t lim = (0xFFFFFFFFu / total) * total, u;
    do
        u = u32();
    while(u >= lim);
    uint32_t k = u % total;
    return k < na ? alo + k * LINE : glo + (k - na) * LINE;
}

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

// one timed series of physical a against physical b; record and trials to scratch
static void series(uint32_t a, uint32_t b) {
    if((a | b) & (LINE - 1)) {
        n_unaligned++;
        t_note("UNALIGNED %x %x (not timed)", a, b);
        return;
    }
    if(!(in_arm(a) || in_gpu(a)) || !(in_arm(b) || in_gpu(b))) {
        n_bad_owned++;
        t_note("NOT OWNED: a %x b %x", a, b);
        return;
    }
    n_arm += in_arm(a) + in_arm(b);
    n_gpu += in_gpu(a) + in_gpu(b);
    int ok = exec(DIRECT(a), DIRECT(b));
    n_bad_exec += !ok;
    rec_t *r = &recs[n_recs];
    r->kind = K_HELDOUT;
    r->a = DIRECT(a);
    r->b = DIRECT(b);
    r->mask = a ^ b;
    for(unsigned i = 0; i < N_TRIALS; i++) {
        uint32_t t = ok ? res[i] : 0;
        if(t > T_MAX) {
            n_sat++;
            t = T_MAX;
        }
        trials[n_recs * N_TRIALS + i] = t;
    }
    n_recs++;
}

void notmain(void) {
    t_begin("R9");
    host_abort_install();
    t_note("system timer CLO at entry: %d us", GET32(CLO_ARM));
    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    // owned ranges, as R6/R7
    uint32_t scr = HW_ALIGN_UP((uint32_t)__prog_end__, MIB);
    uint32_t mbase = 0, msize = 0;
    int mok = host_mem_check(scr, scr + SCRATCH + MIB, &mbase, &msize);
    alo = scr + SCRATCH;
    ahi = msize;
    t_note("host_mem_check: ok %d, ARM memory base %x size %x, image end %x", mok, mbase, msize,
           (uint32_t)__prog_end__);
    recs = (rec_t *)scr;
    trials = (uint16_t *)(scr + N_HELDOUT * sizeof(rec_t));
    mok &= scr + N_HELDOUT * sizeof(rec_t) + N_HELDOUT * N_TRIALS * 2 <= alo && ahi > alo;

    uint32_t handle = 0, bus = 0, gpu_size = 0;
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
    uint32_t gpu_phys = host_vc_bus_to_arm(bus);
    glo = gpu_phys + GPU_RESERVED;
    ghi = gpu_phys + gpu_size;
    t_note("GPU block: handle %x bus %x size %x (%d MiB), ARM phys %x..%x", handle, bus, gpu_size,
           gpu_size >> 20, gpu_phys, gpu_phys + gpu_size);
    int have_gpu = bus && gpu_size > GPU_RESERVED;
    if(!t_check("R9.setup", mok && have_gpu && (alo & (LINE - 1)) == 0 && (glo & (LINE - 1)) == 0,
                "ARM range ok %d, GPU block %x", mok, gpu_size)) {
        t_end();
        return;
    }
    // the line the predictor parses (phys, half-open, line aligned)
    t_note("R9 gen: seed %x pairs %d line %d arm %x..%x gpu %x..%x", SEED, N_HELDOUT, LINE, alo,
           ahi, glo, ghi);
    t_note("not timed: scratch phys %x..%x (raw results), GPU block %x..%x (kernel code page)",
           scr, alo, gpu_phys, glo);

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

    uint32_t c0 = GET32(CLO_ARM);
    if(rc == 0)
        for(unsigned p = 0; p < N_HELDOUT; p++) {
            uint32_t a = line();
            uint32_t b = line();
            series(a, b);
        }
    uint32_t c1 = GET32(CLO_ARM);
    int rrc = host_cyc_freecnt_restore(ctl0);
    t_note("ARM timer CTL restored to %x (rc %d), reads %x", ctl0, rrc, host_cyc_armtimer_ctl());
    t_note("held-out: %d records in %d us; addresses in ARM range %d, in GPU block %d", n_recs,
           c1 - c0, n_arm, n_gpu);
    t_note("calls failed %d, refused (not owned) %d, unaligned %d, saturated trials %d",
           n_bad_exec, n_bad_owned, n_unaligned, n_sat);
    for(unsigned r = 0; r < n_recs && r < 8; r++)
        t_note("pair %d: A %x B %x", r, recs[r].a, recs[r].b);

    t_note("raw format: r9-index = %d records x {kind 6, A bus, B bus, mask = A ^ B}; r9-trials "
           "= %d little-endian 16-bit words per record, counts of 4 ns per %d loads", n_recs,
           N_TRIALS, N_LOADS);
    host_bulk_tx("r9-index", recs, n_recs * sizeof(rec_t));
    host_bulk_tx("r9-trials", trials, n_recs * N_TRIALS * 2);
    t_check("R9.heldout_measure",
            rc == 0 && n_recs == N_HELDOUT && n_bad_exec == 0 && n_bad_owned == 0 &&
                n_unaligned == 0 && n_sat == 0 && n_arm > 0 && n_gpu > 0,
            "%d seeded pairs x %d trials over ARM %d / GPU %d addresses (CRC and regeneration on "
            "host)", n_recs, N_TRIALS, n_arm, n_gpu);

    uint32_t us = ~0u, rs = ~0u;
    host_vc_mem_unlock(handle, &us);
    host_vc_mem_release(handle, &rs);
    t_note("GPU block unlock=%x release=%x", us, rs);
    t_end();
}
