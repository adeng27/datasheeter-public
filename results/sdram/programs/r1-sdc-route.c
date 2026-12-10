// R1: a controlled read route to the SDC registers (read only).
//
//   R1.route     on each of three routes, ARM guarded loads at 0x20E00000,
//                system DMA from bus 0x7EE00000 and our VPU code at bus
//                0x7EE00000, read SD_CS, SD_CYC (twice, 1 ms apart), SD_VER
//                (twice), an unnamed gap word (+0x5C) and a word past the
//                block (+0x190).  Positive: the reads complete, SD_CS has
//                SDUP and EN, and SD_VER reads the same nonzero word twice
//                (any value: the header's 0x9 is not asserted, R1 redesign
//                in LADDER.md).  Control on that route: SD_CYC changed, and
//                the CS/CYC/VER words differ from the RAM words at ARM
//                0x00E00000 + offset, the gap word and the past word.
//                On the VPU route the two SD_CYC reads are made inside one
//                EXECUTE_CODE call (src/vpu/r1-sdc-interval.s): X-R1-CYC
//                showed SD_CYC restarts near 0xABD at every call.
//                Each fact gets the part of the check it settles: the base
//                and CS masks from CS + control.
//   R1.two_boots the entry CLO (a fresh boot reads a few seconds) is logged;
//                code/tools/r1-compare-boots.py compares two runs' logs.
//   R1.cyc_rate  on the route that reaches the SDC, SD_CYC over five 10 ms
//                system-timer intervals (28-bit wrap masked), each inside
//                one VPU call.  Each read is bracketed by timer reads, so
//                each trial gives a range of counts/us; the rate is
//                consistent if the five ranges share a value.
//   R1.arm_view  ARM guarded loads of SD_CS, SD_CYC and SD_VER return 0 with
//                no abort.  Control: the abort handler's self-test.
//
// No store reaches the SDC, APHY, DPHY or CM_SDC*: they are registered with
// the H12 write guard first, and the VPU stub only loads.
#include "host.h"
#include "host-hw.h"
#include "host-dma.h"
#include "host-dma-chain.h"
#include "host-vcexec.h"
#include "host-facts.h"
#include "device-facts.h"
#include "dtest.h"
#include "vpu-r1-sdc-interval.h"

#define PHY_BLOCK      0x1000u       // our choice: guard a whole 4 KiB page per PHY block
#define SDC_GUARD_LEN  0x1000u       // our choice: whole SDC page (registers end at 0x18C, sdc.block.size)
#define CM_SDC_LEN     8u            // CM_SDCCTL + CM_SDCDIV
#define GAP_OFFSET     0x5Cu         // our choice: unnamed gap inside the block (sdc.block.size notes)
#define PAST_OFFSET    0x190u        // our choice: first word past SD_DQLCRC15 (sdc.block.size)
#define RAM_ALIAS_ARM  0x00E00000u   // ARM RAM at the SDC's low address bits (spec control)
#define CYC_GAP_US     1000u         // spec: two SD_CYC reads 1 ms apart
#define RATE_US        10000u        // spec: 10 ms intervals
#define RATE_TRIALS    5             // spec: five trials
#define VPU_BUF_SIZE   4096u         // our choice: one page (as H5)
#define VPU_IV_OFFSET  64u           // our choice: interval image after the 4-byte stub
#define DMA_TIMEOUT_US 1000u         // our choice: a one-word copy ends in 2-3 us (HOST-LESSONS)
#define NO_VALUE       0xDEADBEEFu   // marks a word not read (only in prints)

enum { RT_ARM, RT_DMA, RT_VPU, RT_N };
static const char *const rt_name[RT_N] = { "arm", "dma", "vpu" };

typedef struct {
    int ok;                          // every read completed (no abort / error / mailbox failure)
    uint32_t cs, cyc1, cyc2, ver, ver2, gap, past;
} route_t;

static int dma_ch = -1;
static uint32_t vpu_fn;              // 0 = no VPU stub
static uint32_t vpu_iv_fn;           // 0 = no interval image
static volatile uint32_t iv_res[6] __attribute__((aligned(32)));
static volatile uint32_t dma_word[8] __attribute__((aligned(32)));

static uint32_t sdc_bus(uint32_t off) { return DF_SDC_BASE_BUS + off; }

// one word from SDC offset <off> over <rt>; 1 if the read completed.
static int rd(unsigned rt, uint32_t off, uint32_t *v) {
    *v = NO_VALUE;
    if(rt == RT_ARM) {
        int ab = 0;
        *v = host_guarded_ld(HW_ARM(sdc_bus(off)), NO_VALUE, &ab);
        if(ab)
            t_note("arm load %x aborted: FAR=%x FSR=%x", HW_ARM(sdc_bus(off)),
                   host_abort_far(), host_abort_fsr());
        return !ab;
    }
    if(rt == RT_DMA) {
        if(dma_ch < 0)
            return 0;
        host_dma_diag_t d;
        dma_word[0] = NO_VALUE;
        dev_barrier();
        host_dma_status_t s = host_dma_copy_quiet(dma_ch, HW_RAM_BUS((uint32_t)&dma_word[0]),
                                                  sdc_bus(off), 4, 0, DMA_TIMEOUT_US, &d);
        dev_barrier();
        *v = dma_word[0];
        if(s != HOST_DMA_OK)
            t_note("dma read %x: %s cs=%x debug=%x", sdc_bus(off), host_dma_strerror(s),
                   d.cs, d.debug);
        return s == HOST_DMA_OK;
    }
    if(!vpu_fn)
        return 0;
    uint32_t r[6] = { sdc_bus(off), 0, 0, 0, 0, 0 };
    host_mbox_status_t s = host_vc_exec(vpu_fn, r, v);
    if(s != HOST_MBOX_OK)
        t_note("vpu read %x: %s", sdc_bus(off), host_mbox_strerror(s));
    return s == HOST_MBOX_OK;
}

// two reads of SDC offset <off> <us> apart inside one VPU call; w[0..5] =
// CLO, word, CLO, CLO, word, CLO.  1 if the call completed.
static int vpu_interval(uint32_t off, uint32_t us, uint32_t w[6]) {
    if(!vpu_iv_fn)
        return 0;
    for(unsigned i = 0; i < 6; i++)
        iv_res[i] = NO_VALUE;
    dev_barrier();
    uint32_t r[6] = { HW_RAM_BUS((uint32_t)iv_res), sdc_bus(off),
                      HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO, us, 0, 0 }, r0 = 1;
    host_mbox_status_t s = host_vc_exec(vpu_iv_fn, r, &r0);
    dev_barrier();
    for(unsigned i = 0; i < 6; i++)
        w[i] = iv_res[i];
    if(s != HOST_MBOX_OK || r0 != 0)
        t_note("vpu interval %x: %s r0=%x", sdc_bus(off), host_mbox_strerror(s), r0);
    return s == HOST_MBOX_OK && r0 == 0;
}

static void read_route(unsigned rt, route_t *r) {
    int ok = 1;
    ok &= rd(rt, DF_SDC_CS_OFFSET, &r->cs);
    if(rt == RT_VPU) {
        uint32_t w[6];
        ok &= vpu_interval(DF_SDC_CYC_OFFSET, CYC_GAP_US, w);
        r->cyc1 = w[1];
        r->cyc2 = w[4];
        t_note("route vpu: in-call CYC %x at CLO [%x,%x], %x at CLO [%x,%x]", w[1], w[0], w[2],
               w[4], w[3], w[5]);
    } else {
        ok &= rd(rt, DF_SDC_CYC_OFFSET, &r->cyc1);
        delay_us(CYC_GAP_US);
        ok &= rd(rt, DF_SDC_CYC_OFFSET, &r->cyc2);
    }
    ok &= rd(rt, DF_SDC_VER_OFFSET, &r->ver);
    ok &= rd(rt, DF_SDC_VER_OFFSET, &r->ver2);
    t_note("route %s: CS=%x CYC=%x CYC+1ms=%x VER=%x VER again=%x (reads ok=%d)", rt_name[rt],
           r->cs, r->cyc1, r->cyc2, r->ver, r->ver2, ok);
    // undecoded addresses last, after the named words are in the log
    ok &= rd(rt, GAP_OFFSET, &r->gap);
    ok &= rd(rt, PAST_OFFSET, &r->past);
    r->ok = ok;
    t_note("route %s: gap+%x=%x past+%x=%x (reads ok=%d)", rt_name[rt], GAP_OFFSET, r->gap,
           PAST_OFFSET, r->past, ok);
}

static uint32_t ram_word(uint32_t off) { return GET32(RAM_ALIAS_ARM + off); }

static int differs(uint32_t v, uint32_t off, const route_t *r) {
    return v != ram_word(off) && v != r->gap && v != r->past;
}

// the route reaches a live SDC: CS has SDUP and EN, with the control
static int reached(const route_t *r) {
    uint32_t m = DF_SDC_CS_SDUP_MASK | DF_SDC_CS_EN_MASK;
    return r->ok && (r->cs & m) == m;
}

static int positive(const route_t *r) {
    return reached(r) && r->ver != 0 && r->ver == r->ver2;
}

static int control(const route_t *r) {
    uint32_t dc = (r->cyc2 - r->cyc1) & DF_SDC_CYC_IMPL_MASK;
    return r->ok && dc != 0 && differs(r->cs, DF_SDC_CS_OFFSET, r)
        && differs(r->cyc1, DF_SDC_CYC_OFFSET, r) && differs(r->ver, DF_SDC_VER_OFFSET, r);
}

static void setup_vpu(uint32_t *handle) {
    uint32_t bus = 0;
    *handle = 0;
    host_mbox_status_t s = host_vc_mem_alloc(VPU_BUF_SIZE, VPU_BUF_SIZE,
                                             HF_VCEXEC_MEM_FLAG_DIRECT, handle);
    if(s == HOST_MBOX_OK && *handle)
        s = host_vc_mem_lock(*handle, &bus);
    t_note("vpu buffer: %s handle=%x bus=%x", host_mbox_strerror(s), *handle, bus);
    if(s != HOST_MBOX_OK || !bus)
        return;
    uint32_t arm = host_vc_bus_to_arm(bus);
    volatile uint16_t *p = (volatile uint16_t *)arm;
    p[0] = HF_VCEXEC_VPU_OP_LD_R0_R0;
    p[1] = HF_VCEXEC_VPU_OP_RTS;
    dev_barrier();
    vpu_fn = arm | HF_VCEXEC_ARM_COHERENT_ALIAS;
    volatile uint8_t *iv = (volatile uint8_t *)(arm + VPU_IV_OFFSET);
    for(unsigned i = 0; i < VPU_R1_SDC_INTERVAL_SIZE; i++)
        iv[i] = vpu_r1_sdc_interval_image[i];
    dev_barrier();
    vpu_iv_fn = (arm + VPU_IV_OFFSET) | HF_VCEXEC_ARM_COHERENT_ALIAS;
    // the stub works: it loads a known ARM word through the coherent alias
    static volatile uint32_t probe = 0x5D0C0DE1;   // our choice: marker
    uint32_t r[6] = { HW_RAM_BUS((uint32_t)&probe), 0, 0, 0, 0, 0 }, v = 0;
    host_vc_exec(vpu_fn, r, &v);
    t_note("vpu stub at %x reads RAM marker %x -> %x", vpu_fn, probe, v);
    if(v != probe)
        vpu_fn = vpu_iv_fn = 0;
}

void notmain(void) {
    uint32_t entry_clo = GET32(HW_ARM(HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO));
    t_begin("R1");
    t_note("system timer CLO at entry: %d us", entry_clo);
    t_result("entry_clo_us", entry_clo);

    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    host_abort_install();
    int abort_ok = host_abort_selftest();
    t_check("R1.abort_handler", abort_ok, "abort self-test %s", abort_ok ? "ok" : "failed");

    uint32_t mask = 0;
    if(host_dma_channels(&mask) == HOST_MBOX_OK)
        dma_ch = host_dma_pick(mask);
    t_note("dma channels %x -> channel %d", mask, dma_ch);
    uint32_t handle = 0;
    setup_vpu(&handle);

    route_t rt[RT_N];
    for(unsigned i = 0; i < RT_N; i++)
        read_route(i, &rt[i]);
    t_note("ram at ARM %x: +CS=%x +CYC=%x +VER=%x +gap=%x +past=%x", RAM_ALIAS_ARM,
           ram_word(DF_SDC_CS_OFFSET), ram_word(DF_SDC_CYC_OFFSET), ram_word(DF_SDC_VER_OFFSET),
           ram_word(GAP_OFFSET), ram_word(PAST_OFFSET));

    // ------------------------------------------------ R1.route
    int pick = -1;
    for(unsigned i = 0; i < RT_N; i++) {
        t_note("route %s: positive=%d control=%d", rt_name[i], positive(&rt[i]), control(&rt[i]));
        if(pick < 0 && positive(&rt[i]) && control(&rt[i]))
            pick = i;
    }
    if(pick < 0)
        pick = RT_VPU;   // the route the spec names; the check then fails
    const route_t *r = &rt[pick];
    int ctl = control(r);
    t_note("route used for verdicts: %s", rt_name[pick]);
    t_result("route", pick);
    t_note("route %s raw: CS=%x VER=%x,%x gap=%x past=%x", rt_name[pick], r->cs, r->ver, r->ver2,
           r->gap, r->past);
    t_check("R1.route", positive(r) && ctl, "route %s: CS=%x SDUP+EN=%d, VER=%x,%x stable "
            "nonzero=%d, control=%d", rt_name[pick], r->cs, reached(r), r->ver, r->ver2,
            positive(r), ctl);
    t_fact("sdc.base.bus", "R1.route", positive(r), ctl, "%s:CS=%x,VER=%x", rt_name[pick], r->cs,
           r->ver);
    t_fact("sdc.cs.sdup.mask", "R1.route", r->ok && (r->cs & DF_SDC_CS_SDUP_MASK), ctl, "CS=%x",
           r->cs);
    t_fact("sdc.cs.en.mask", "R1.route", r->ok && (r->cs & DF_SDC_CS_EN_MASK), ctl, "CS=%x", r->cs);

    // ------------------------------------------------ R1.cyc_rate
    // per trial: counts d over an interval known to lie in [tlo, thi] us;
    // rate (counts per us x100) in [d*100/thi, d*100/tlo].
    uint32_t lo_max = 0, hi_min = 0xFFFFFFFFu;
    int timed = pick == RT_VPU && reached(r) && ctl;
    int rate_ok = timed;
    for(unsigned k = 0; k < RATE_TRIALS && timed; k++) {
        uint32_t w[6];
        int ok = vpu_interval(DF_SDC_CYC_OFFSET, RATE_US, w);
        uint32_t c0 = w[1], c1 = w[4], a0 = w[0], a1 = w[2], b0 = w[3], b1 = w[5];
        uint32_t d = (c1 - c0) & DF_SDC_CYC_IMPL_MASK;
        uint32_t tlo = b0 - a1, thi = b1 - a0;
        tlo = tlo > 1 ? tlo - 1 : 1;   // 1 us timer resolution
        thi = thi + 1;
        uint32_t lo = d * 100u / thi, hi = d * 100u / tlo;
        t_note("cyc trial %d: CYC %x -> %x, delta=%d over [%d,%d] us, rate x100 in [%d,%d]",
               k, c0, c1, d, tlo, thi, lo, hi);
        rate_ok &= ok && d != 0 && d < (1u << 25);  // d*100 fits 32 bits
        if(lo > lo_max) lo_max = lo;
        if(hi < hi_min) hi_min = hi;
    }
    rate_ok &= lo_max <= hi_min;
    t_note("cyc rate x100 common range [%d,%d] counts/us (%s)", lo_max, hi_min,
           rate_ok ? "consistent" : "not consistent");
    t_result("cyc_rate_x100_lo", lo_max);
    t_result("cyc_rate_x100_hi", hi_min);
    if(timed)
        t_fact("sdc.reg.cyc.offset", "R1.cyc_rate", rate_ok, 1, "%d-%dx100/us", lo_max, hi_min);
    else
        t_check("R1.cyc_rate", 0, "no VPU route reaching the SDC to time SD_CYC on");

    // ------------------------------------------------ R1.arm_view
    const route_t *a = &rt[RT_ARM];
    int zero = a->ok && a->cs == 0 && a->cyc1 == 0 && a->cyc2 == 0 && a->ver == 0;
    t_fact("sdc.arm_access.reads_zero_report", "R1.arm_view", zero, abort_ok,
           "CS=%x,CYC=%x,VER=%x,aborts=%d", a->cs, a->cyc1, a->ver, !a->ok);

    if(handle) {
        uint32_t us = 0, rs = 0;
        host_vc_mem_unlock(handle, &us);
        host_vc_mem_release(handle, &rs);
        t_note("vpu buffer unlock=%x release=%x", us, rs);
    }
    t_end();
}
