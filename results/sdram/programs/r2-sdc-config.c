// R2: SDC configuration snapshot, firmware RAM size and SDRAM clock (read only).
//
//   R2.snapshot   through the R1 route (our VPU `ld` stub at bus 0x7EE00000,
//                 R1.route) read every register sdc_ctrl.h names up to 0x18C,
//                 two passes 10 ms apart.  Every configuration register reads
//                 the same in both passes.  Not compared: the counters (the
//                 28-bit block SD_IDL..SD_DAT at 0x18-0x38 and SD_REORD/LAC/PRE,
//                 sdc.*.implemented_mask notes; SD_RTC sits inside that block
//                 with no fields and reset 0, so it is treated as one too:
//                 inferred), the SD_CS status bits (STALLING, EXCEPTION, SDUP,
//                 CLKOFF, DLLCAL, IDLE, SREF2RUN), SD_RWC's LASTCNT/MAXCNT
//                 (status by name, sdc.rwc.*.mask; LASTCNT seen changing in
//                 R2-20261203-123209) and SD_MR.  Control that the
//                 words come from the SDC (R1's route control): SD_CS has
//                 SDUP+EN, SD_VER reads the same nonzero word in both passes,
//                 SD_CYC advances over 1 ms inside one VPU call (it restarts
//                 at every call, R1 notes, so values from separate calls
//                 prove nothing), and SD_CS/SA/VER differ from the RAM words
//                 at ARM 0x00E00000 + offset.
//   R2.sb_mask    SD_SB has no bit outside 0xFFF001FF, SD_CS none outside
//                 0x1FFFFFF (both passes).  Control: R2.snapshot's route control.
//   R2.sdram_clock GET_CLOCK_RATE(8) answers nonzero; CM_SDCCTL/CM_SDCDIV
//                 (host_cm_rd) and APHY DDR_PLL VCO_FREQ_CNTRL0 / LOCK_STATUS
//                 (VPU route) logged raw.
//   R2.fw_size    board-revision memory-size field decodes to 512 MiB;
//                 GET_ARM_MEMORY and GET_VC_MEMORY logged raw.
//   R2.two_boots  entry CLO logged; code/tools/r2-compare-boots.py compares
//                 two runs' "REG" lines.
//
// No store reaches the SDC, APHY, DPHY or CM_SDC*: they are registered with
// the H12 write guard first, and the VPU stub only loads.
#include "host.h"
#include "host-hw.h"
#include "host-vcexec.h"
#include "host-vcram.h"
#include "host-facts.h"
#include "device-facts.h"
#include "dtest.h"
#include "vpu-r1-sdc-interval.h"

#define PHY_BLOCK      0x1000u       // our choice: guard a whole 4 KiB page per PHY block
#define SDC_GUARD_LEN  0x1000u       // our choice: whole SDC page (registers end at 0x18C, sdc.block.size)
#define CM_SDC_LEN     8u            // CM_SDCCTL + CM_SDCDIV
#define PASS_GAP_US    10000u        // spec: two reads 10 ms apart
#define CYC_GAP_US     1000u         // R1.route control: SD_CYC 1 ms apart in one call
#define RAM_ALIAS_ARM  0x00E00000u   // ARM RAM at the SDC's low address bits (R1 control)
#define VPU_IV_OFFSET  64u           // our choice: interval image after the 4-byte stub (as R1)
#define CRC_WORDS      16            // header: SD_DQRCRC0..15, SD_DQLCRC0..15 (sdc.reg.dq*crc0.offset notes)
#define DMRCRC_WORDS   2             // header: SD_DMRCRC0..1
#define VPU_BUF_SIZE   4096u         // our choice: one page (as R1)
#define MIB            (1024u * 1024u)
#define MEMSIZE_BASE   (256u * MIB)  // bcm.board_rev.memsize.code_512mb notes: code n = 256 MB << n
#define NO_VALUE       0xDEADBEEFu   // marks a word not read (only in prints)

enum { C_CONFIG, C_COUNTER, C_CS, C_MR, C_RO, C_RWC };
static const char *const cls_name[] = { "config", "counter", "cs", "mr", "ro", "rwc" };

typedef struct { const char *name; uint32_t off; unsigned cls; } reg_t;

// header order of sdc_ctrl.h L4-1302 (CRC words appended at run time)
static const reg_t regs_fixed[] = {
    { "SD_CS", DF_SDC_CS_OFFSET, C_CS },
    { "SD_SA", DF_SDC_SA_OFFSET, C_CONFIG },
    { "SD_SB", DF_SDC_SB_OFFSET, C_CONFIG },
    { "SD_SC", DF_SDC_SC_OFFSET, C_CONFIG },
    { "SD_SD", DF_SDC_SD_OFFSET, C_CONFIG },
    { "SD_SE", DF_SDC_SE_OFFSET, C_CONFIG },
    { "SD_SF", DF_SDC_SF_OFFSET, C_CONFIG },
    { "SD_MR", DF_SDC_MR_OFFSET, C_MR },
    { "SD_MRT", DF_SDC_MRT_OFFSET, C_CONFIG },
    { "SD_PT1", DF_SDC_PT1_OFFSET, C_CONFIG },
    { "SD_PT2", DF_SDC_PT2_OFFSET, C_CONFIG },
    { "SD_IDL", DF_SDC_IDL_OFFSET, C_COUNTER },
    { "SD_RTC", DF_SDC_RTC_OFFSET, C_COUNTER },
    { "SD_WTC", DF_SDC_WTC_OFFSET, C_COUNTER },
    { "SD_RDC", DF_SDC_RDC_OFFSET, C_COUNTER },
    { "SD_WDC", DF_SDC_WDC_OFFSET, C_COUNTER },
    { "SD_RAC", DF_SDC_RAC_OFFSET, C_COUNTER },
    { "SD_CYC", DF_SDC_CYC_OFFSET, C_COUNTER },
    { "SD_CMD", DF_SDC_CMD_OFFSET, C_COUNTER },
    { "SD_DAT", DF_SDC_DAT_OFFSET, C_COUNTER },
    { "SD_REORD", DF_SDC_REORD_OFFSET, C_COUNTER },
    { "SD_LAC", DF_SDC_LAC_OFFSET, C_COUNTER },
    { "SD_PRE", DF_SDC_PRE_OFFSET, C_COUNTER },
    { "SD_SECSRT0", DF_SDC_SECSRT0_OFFSET, C_CONFIG },
    { "SD_SECEND0", DF_SDC_SECEND0_OFFSET, C_CONFIG },
    { "SD_SECSRT1", DF_SDC_SECSRT1_OFFSET, C_CONFIG },
    { "SD_SECEND1", DF_SDC_SECEND1_OFFSET, C_CONFIG },
    { "SD_SECSRT2", DF_SDC_SECSRT2_OFFSET, C_CONFIG },
    { "SD_SECEND2", DF_SDC_SECEND2_OFFSET, C_CONFIG },
    { "SD_SECSRT3", DF_SDC_SECSRT3_OFFSET, C_CONFIG },
    { "SD_SECEND3", DF_SDC_SECEND3_OFFSET, C_CONFIG },
    { "SD_PHYC", DF_SDC_PHYC_OFFSET, C_CONFIG },
    { "SD_TMC", DF_SDC_TMC_OFFSET, C_CONFIG },
    { "SD_RWC", DF_SDC_RWC_OFFSET, C_RWC },
    { "SD_VAD", DF_SDC_VAD_OFFSET, C_RO },
    { "SD_VIN", DF_SDC_VIN_OFFSET, C_CONFIG },
    { "SD_VER", DF_SDC_VER_OFFSET, C_RO },
    { "SD_STALL", DF_SDC_STALL_OFFSET, C_CONFIG },
    { "SD_CARCRC", DF_SDC_CARCRC_OFFSET, C_RO },
};
#define N_FIXED  (sizeof regs_fixed / sizeof regs_fixed[0])
#define N_REGS   (N_FIXED + DMRCRC_WORDS + 2 * CRC_WORDS)

static reg_t regs[N_REGS];
static char crc_names[DMRCRC_WORDS + 2 * CRC_WORDS][12];
static uint32_t va[N_REGS], vb[N_REGS];
static int oka[N_REGS], okb[N_REGS];
static uint32_t vpu_fn;              // 0 = no VPU stub
static uint32_t vpu_iv_fn;           // 0 = no interval image
static volatile uint32_t iv_res[6] __attribute__((aligned(32)));

static void fmt_name(char *d, const char *p, unsigned i) {
    while(*p) *d++ = *p++;
    if(i >= 10) *d++ = '1';
    *d++ = '0' + i % 10;
    *d = 0;
}

static void build_regs(void) {
    unsigned n = 0, c = 0;
    for(unsigned i = 0; i < N_FIXED; i++)
        regs[n++] = regs_fixed[i];
    for(unsigned i = 0; i < DMRCRC_WORDS; i++, c++) {
        fmt_name(crc_names[c], "SD_DMRCRC", i);
        regs[n++] = (reg_t){ crc_names[c], DF_SDC_DMRCRC0_OFFSET + 4 * i, C_RO };
    }
    for(unsigned i = 0; i < CRC_WORDS; i++, c++) {
        fmt_name(crc_names[c], "SD_DQRCRC", i);
        regs[n++] = (reg_t){ crc_names[c], DF_SDC_DQRCRC0_OFFSET + 4 * i, C_RO };
    }
    for(unsigned i = 0; i < CRC_WORDS; i++, c++) {
        fmt_name(crc_names[c], "SD_DQLCRC", i);
        regs[n++] = (reg_t){ crc_names[c], DF_SDC_DQLCRC0_OFFSET + 4 * i, C_RO };
    }
}

// one word at VC bus address <bus> through the VPU stub; 1 if the call completed.
static int vpu_rd(uint32_t bus, uint32_t *v) {
    *v = NO_VALUE;
    if(!vpu_fn)
        return 0;
    uint32_t r[6] = { bus, 0, 0, 0, 0, 0 };
    host_mbox_status_t s = host_vc_exec(vpu_fn, r, v);
    if(s != HOST_MBOX_OK)
        t_note("vpu read %x: %s", bus, host_mbox_strerror(s));
    return s == HOST_MBOX_OK;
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
    static volatile uint32_t probe = 0x5D0C0DE2;   // our choice: marker
    uint32_t v = 0;
    vpu_rd(HW_RAM_BUS((uint32_t)&probe), &v);
    t_note("vpu stub at %x reads RAM marker %x -> %x", vpu_fn, probe, v);
    if(v != probe)
        vpu_fn = vpu_iv_fn = 0;
}

// two reads of SDC offset <off> <us> apart inside one VPU call (R1's
// src/vpu/r1-sdc-interval.s); w[0..5] = CLO, word, CLO, CLO, word, CLO.
static int vpu_interval(uint32_t off, uint32_t us, uint32_t w[6]) {
    if(!vpu_iv_fn)
        return 0;
    for(unsigned i = 0; i < 6; i++)
        iv_res[i] = NO_VALUE;
    dev_barrier();
    uint32_t r[6] = { HW_RAM_BUS((uint32_t)iv_res), DF_SDC_BASE_BUS + off,
                      HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO, us, 0, 0 }, r0 = 1;
    host_mbox_status_t s = host_vc_exec(vpu_iv_fn, r, &r0);
    dev_barrier();
    for(unsigned i = 0; i < 6; i++)
        w[i] = iv_res[i];
    if(s != HOST_MBOX_OK || r0 != 0)
        t_note("vpu interval %x: %s r0=%x", DF_SDC_BASE_BUS + off, host_mbox_strerror(s), r0);
    return s == HOST_MBOX_OK && r0 == 0;
}

static uint32_t ram_word(uint32_t off) { return GET32(RAM_ALIAS_ARM + off); }

static uint32_t clo(void) { return GET32(HW_ARM(HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO)); }

static void read_pass(uint32_t *v, int *ok) {
    for(unsigned i = 0; i < N_REGS; i++)
        ok[i] = vpu_rd(DF_SDC_BASE_BUS + regs[i].off, &v[i]);
}

#define CS_STATUS (DF_SDC_CS_STALLING_MASK | DF_SDC_CS_EXCEPTION_MASK | DF_SDC_CS_SDUP_MASK \
                   | DF_SDC_CS_CLKOFF_MASK | DF_SDC_CS_DLLCAL_MASK | DF_SDC_CS_IDLE_MASK \
                   | DF_SDC_CS_SREF2RUN_MASK)
#define RWC_STATUS (DF_SDC_RWC_LASTCNT_MASK | DF_SDC_RWC_MAXCNT_MASK)

static int find(uint32_t off) {
    for(unsigned i = 0; i < N_REGS; i++)
        if(regs[i].off == off)
            return i;
    return -1;
}

void notmain(void) {
    uint32_t entry_clo = clo();
    t_begin("R2");
    t_note("system timer CLO at entry: %d us", entry_clo);
    t_result("entry_clo_us", entry_clo);

    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    build_regs();
    uint32_t handle = 0;
    setup_vpu(&handle);
    t_note("route: vpu (R1.route), %d registers", N_REGS);

    // ------------------------------------------------ R2.snapshot
    uint32_t a0 = clo();
    read_pass(va, oka);
    uint32_t a1 = clo();
    delay_us(PASS_GAP_US);
    uint32_t b0 = clo();
    read_pass(vb, okb);
    uint32_t b1 = clo();
    t_note("pass A CLO [%d,%d] us, pass B CLO [%d,%d] us (per-register gap %d-%d us)", a0, a1,
           b0, b1, b0 - a1, b1 - a0);

    int all_ok = vpu_fn != 0, same = 1, ndiff = 0;
    for(unsigned i = 0; i < N_REGS; i++) {
        const reg_t *r = &regs[i];
        all_ok &= oka[i] && okb[i];
        uint32_t m = r->cls == C_CS ? ~CS_STATUS : r->cls == C_RWC ? ~RWC_STATUS : 0xFFFFFFFFu;
        int eq = (va[i] & m) == (vb[i] & m);
        int cmp = r->cls != C_COUNTER && r->cls != C_MR;
        if(cmp && !eq) {
            same = 0;
            ndiff++;
        }
        // one line per register; code/tools/r2-compare-boots.py parses it
        t_note("REG %s off=%x class=%s a=%x b=%x %s", r->name, r->off, cls_name[r->cls], va[i],
               vb[i], !cmp ? "not-compared" : eq ? "same" : "DIFFERS");
    }
    int ics = find(DF_SDC_CS_OFFSET), isb = find(DF_SDC_SB_OFFSET);
    int isa = find(DF_SDC_SA_OFFSET), iver = find(DF_SDC_VER_OFFSET);
    uint32_t updn = DF_SDC_CS_SDUP_MASK | DF_SDC_CS_EN_MASK, w[6] = { 0 };
    int iv_ok = vpu_interval(DF_SDC_CYC_OFFSET, CYC_GAP_US, w);
    uint32_t dcyc = (w[4] - w[1]) & DF_SDC_CYC_IMPL_MASK;
    t_note("in-call CYC %x at CLO [%x,%x], %x at CLO [%x,%x] (delta %d, call ok=%d)", w[1], w[0],
           w[2], w[4], w[3], w[5], dcyc, iv_ok);
    uint32_t rcs = ram_word(DF_SDC_CS_OFFSET), rsa = ram_word(DF_SDC_SA_OFFSET);
    uint32_t rver = ram_word(DF_SDC_VER_OFFSET);
    int unalias = va[ics] != rcs && va[isa] != rsa && va[iver] != rver;
    t_note("ram at ARM %x: +CS=%x +SA=%x +VER=%x (SDC words differ: %d)", RAM_ALIAS_ARM, rcs, rsa,
           rver, unalias);
    int ctl = all_ok && (va[ics] & updn) == updn && (vb[ics] & updn) == updn
        && va[iver] != 0 && va[iver] == vb[iver] && iv_ok && dcyc != 0 && unalias;
    t_note("route control: CS %x/%x SDUP+EN, VER %x/%x, in-call CYC delta %d, RAM differs %d: %s",
           va[ics], vb[ics], va[iver], vb[iver], dcyc, unalias, ctl ? "ok" : "FAILED");
    t_check("R2.snapshot", all_ok && ctl && same, "%d registers read twice via vpu, reads ok=%d, "
            "control=%d, compared registers differing=%d", N_REGS, all_ok, ctl, ndiff);

    // ------------------------------------------------ R2.sb_mask
    uint32_t sb_out = (va[isb] | vb[isb]) & ~DF_SDC_SB_IMPL_MASK;
    uint32_t cs_out = (va[ics] | vb[ics]) & ~DF_SDC_CS_IMPL_MASK;
    t_fact("sdc.sb.implemented_mask", "R2.sb_mask", all_ok && sb_out == 0, ctl,
           "SB=%x,outside=%x", va[isb], sb_out);
    t_fact("sdc.cs.implemented_mask", "R2.sb_mask", all_ok && cs_out == 0, ctl,
           "CS=%x,outside=%x", va[ics], cs_out);

    // ------------------------------------------------ R2.sdram_clock
    uint32_t hz = 0;
    host_mbox_status_t cs = host_fw_clock_rate(DF_SDC_FW_CLOCK_ID_SDRAM, &hz);
    t_note("GET_CLOCK_RATE id %d: %s rate=%d Hz", DF_SDC_FW_CLOCK_ID_SDRAM,
           host_mbox_strerror(cs), hz);
    t_note("CLK fw_sdram_hz=%d", hz);
    t_fact("sdc.clock.sdram_mailbox_id", "R2.sdram_clock", cs == HOST_MBOX_OK && hz != 0, 1,
           "%dHz", hz);
    uint32_t sdcctl = host_cm_rd(DF_SDC_CM_SDCCTL_OFFSET);
    uint32_t sdcdiv = host_cm_rd(DF_SDC_CM_SDCDIV_OFFSET);
    t_note("CLK CM_SDCCTL=%x CM_SDCDIV=%x", sdcctl, sdcdiv);
    uint32_t vco = 0, lock = 0;
    int pll_ok = vpu_rd(DF_SDC_APHY_BASE_BUS + DF_SDC_APHY_DDR_PLL_VCO0_OFFSET, &vco);
    pll_ok &= vpu_rd(DF_SDC_APHY_BASE_BUS + DF_SDC_APHY_DDR_PLL_LOCK_OFFSET, &lock);
    t_note("CLK APHY_DDR_PLL_VCO_FREQ_CNTRL0=%x (NDIV_INT %d PDIV %d, Kona layout) "
           "DDR_PLL_LOCK_STATUS=%x (lock bit %d) reads ok=%d", vco,
           vco & DF_SDC_APHY_DDR_PLL_NDIV_MASK, (vco & DF_SDC_APHY_DDR_PLL_PDIV_MASK) >> 16,
           lock, !!(lock & DF_SDC_APHY_DDR_PLL_LOCK_MASK), pll_ok);
    t_check("R2.sdram_clock", cs == HOST_MBOX_OK && hz != 0 && pll_ok,
            "fw SDRAM clock %d Hz, CM_SDCCTL=%x CM_SDCDIV=%x, VCO0=%x LOCK=%x", hz, sdcctl,
            sdcdiv, vco, lock);

    // ------------------------------------------------ R2.fw_size
    uint32_t rev[1] = { 0 };
    host_mbox_status_t rs = host_mbox_prop(HF_BCM_MBOX_TAG_GET_BOARD_REVISION, rev, 0, 1);
    int newstyle = rs == HOST_MBOX_OK && (rev[0] & HF_BCM_BOARD_REV_NEW_STYLE_MASK);
    uint32_t code = (rev[0] & HF_BCM_BOARD_REV_MEMSIZE_MASK) >> 20;
    uint32_t mib = code <= 4 ? (MEMSIZE_BASE << code) / MIB : 0;
    t_note("MEM board_revision=%x (%s) new_style=%d memsize_code=%d -> %d MiB "
           "(code %d = 512 MB)", rev[0], host_mbox_strerror(rs), newstyle, code, mib,
           HF_BCM_BOARD_REV_MEMSIZE_512MB);
    uint32_t arm_base = 0, arm_size = 0, vc_base = 0, vc_size = 0;
    host_mbox_status_t as = host_fw_arm_memory(&arm_base, &arm_size);
    host_mbox_status_t vs = host_fw_vc_memory(&vc_base, &vc_size);
    t_note("MEM GET_ARM_MEMORY base=%x size=%x (%s); GET_VC_MEMORY base=%x size=%x (%s); "
           "sum %d MiB", arm_base, arm_size, host_mbox_strerror(as), vc_base, vc_size,
           host_mbox_strerror(vs), (arm_size + vc_size) / MIB);
    t_fact("lpd.size.total", "R2.fw_size", code <= 4 && (MEMSIZE_BASE << code) == DF_LPD_TOTAL_BYTES,
           newstyle, "%dMiB", mib);

    if(handle) {
        uint32_t us = 0, rls = 0;
        host_vc_mem_unlock(handle, &us);
        host_vc_mem_release(handle, &rls);
        t_note("vpu buffer unlock=%x release=%x", us, rls);
    }
    t_end();
}
