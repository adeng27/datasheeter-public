// R4: LPDDR2 MR8/MR5/MR6/MR7 through SD_MR on R3 GO, or a logged no-store NOGO.
//
//   R4.mode        prints the R3 verdict this program was built for and the
//                  verdict log.  Built NOGO (-DR3_VERDICT_GO=0) the SD_MR
//                  store path (the VPU image and mr_read) is compiled out.
//   R4.mr8         on GO, the first SD_MR command is a read of MR8 alone
//                  (written word 0x8: RW=0, HI_Z=0, WDATA=0), issued three
//                  times, one EXECUTE_CODE call each; each completes with
//                  DONE set, TIMEOUT clear, ADDR 8, RW 0, and the three RDATA
//                  agree and equal lpd.mr8.expected_4gb_x32_s4.  Control: the
//                  MR5 read later in the run returns a different RDATA (not
//                  stale or stuck).
//   R4.undisturbed after the MR8 step and again at the end (and in NOGO mode
//                  once): the 1 MiB pattern buffer's checksum is unchanged,
//                  SD_CS (configuration bits, R2's status mask)/SA/SB/SC/SD/SE
//                  read their pre-step values, SD_CS EXCEPTION is clear and a
//                  mailbox property call (firmware revision) still answers
//                  with the same value.
//   R4.mr5_mr6_mr7 on GO and only if the post-MR8 undisturbed check passed:
//                  MR5, MR6, MR7 read three times each, same rules; raw values
//                  and the JEDEC manufacturer name of MR5 logged.
//
// Only SD_MR is ever stored to, only from our VPU image, only with a word in
// {5,6,7,8} (lpd.mr.read_only_set), and mr_read refuses anything else.  The
// SDC page, APHY, DPHY and CM_SDC* are registered with the H12 write guard
// first (it does not see VPU stores, hence mr_read's own check).
#include "host.h"
#include "host-hw.h"
#include "host-vcexec.h"
#include "host-vcram.h"
#include "host-facts.h"
#include "device-facts.h"
#include "dtest.h"

#ifndef R3_VERDICT_GO
#define R3_VERDICT_GO  1             // our choice: R3's verdict was GO (ladder/results/R3-decision-20261203-130710.log)
#endif
#define R3_VERDICT_LOG "ladder/results/R3-decision-20261203-130710.log"   // our choice: the verdict this build follows

#if R3_VERDICT_GO
#include "vpu-r4-sdc-mrr.h"
#endif

#define PHY_BLOCK      0x1000u       // our choice: guard a whole 4 KiB page per PHY block (as R2)
#define SDC_GUARD_LEN  0x1000u       // our choice: whole SDC page (as R2)
#define CM_SDC_LEN     8u            // CM_SDCCTL + CM_SDCDIV
#define VPU_BUF_SIZE   4096u         // our choice: one page (as R1)
#define VPU_MR_OFFSET  64u           // our choice: MR image after the 4-byte ld stub
#define MR_TIMEOUT_US  1000u         // our choice: both DONE waits together; firmware's MR reads are sub-microsecond commands
#define MR_REPEATS     3u            // spec: same RDATA in three reads
#define BUF_ARM        0x02000000u   // our choice: 1 MiB program-owned buffer (HOST-LESSONS: 0x01000000-0x06000000 safe; checked by host_mem_check)
#define BUF_BYTES      (1024u * 1024u)  // spec: 1 MiB
#define PAT_MUL        0x9E3779B1u   // our choice: word i holds i * PAT_MUL ^ PAT_XOR
#define PAT_XOR        0x5A5AC3C3u   // our choice
#define NO_VALUE       0xDEADBEEFu   // marks a word not read (only in prints)

#define CS_STATUS (DF_SDC_CS_STALLING_MASK | DF_SDC_CS_EXCEPTION_MASK | DF_SDC_CS_SDUP_MASK \
                   | DF_SDC_CS_CLKOFF_MASK | DF_SDC_CS_DLLCAL_MASK | DF_SDC_CS_IDLE_MASK \
                   | DF_SDC_CS_SREF2RUN_MASK)   // R2: status bits, not configuration

typedef struct { const char *name; uint32_t off, mask; } reg_t;
static const reg_t regs[] = {
    { "SD_CS", DF_SDC_CS_OFFSET, ~CS_STATUS },
    { "SD_SA", DF_SDC_SA_OFFSET, 0xFFFFFFFFu },
    { "SD_SB", DF_SDC_SB_OFFSET, 0xFFFFFFFFu },
    { "SD_SC", DF_SDC_SC_OFFSET, 0xFFFFFFFFu },
    { "SD_SD", DF_SDC_SD_OFFSET, 0xFFFFFFFFu },
    { "SD_SE", DF_SDC_SE_OFFSET, 0xFFFFFFFFu },
};
#define N_REGS (sizeof regs / sizeof regs[0])

static uint32_t vpu_fn;
static uint32_t pre_regs[N_REGS], pre_sum, pre_fwrev;

static uint32_t clo(void) { return GET32(HW_ARM(HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO)); }

// one word at VC bus address <bus> through the VPU ld stub; 1 if the call completed.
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

static uint32_t sdc(uint32_t off) {
    uint32_t v;
    vpu_rd(DF_SDC_BASE_BUS + off, &v);
    return v;
}

static void mr_fields(const char *what, uint32_t v) {
    t_note("%s SD_MR=%x DONE=%d TIMEOUT=%d HI_Z=%d RW=%d RDATA=%x WDATA=%x ADDR=%x", what, v,
           !!(v & DF_SDC_MR_DONE_MASK), !!(v & DF_SDC_MR_TIMEOUT_MASK),
           !!(v & DF_SDC_MR_HI_Z_MASK), !!(v & DF_SDC_MR_RW_MASK),
           (v & DF_SDC_MR_RDATA_MASK) >> 16, (v & DF_SDC_MR_WDATA_MASK) >> 8,
           v & DF_SDC_MR_ADDR_MASK);
}

static void buf_fill(void) {
    volatile uint32_t *p = (volatile uint32_t *)BUF_ARM;
    for(uint32_t i = 0; i < BUF_BYTES / 4; i++)
        p[i] = i * PAT_MUL ^ PAT_XOR;
}

// rotate-add checksum plus a count of words that no longer hold the pattern
static uint32_t buf_sum(uint32_t *bad) {
    volatile uint32_t *p = (volatile uint32_t *)BUF_ARM;
    uint32_t s = 0, n = 0;
    for(uint32_t i = 0; i < BUF_BYTES / 4; i++) {
        uint32_t w = p[i];
        s = ((s << 5) | (s >> 27)) + w;
        n += w != (i * PAT_MUL ^ PAT_XOR);
    }
    *bad = n;
    return s;
}

static int fw_rev(uint32_t *v) {
    uint32_t rev[1] = { 0 };
    host_mbox_status_t s = host_mbox_prop(DF_VCFW_MBOX_TAG_FIRMWARE_REVISION, rev, 0, 1);
    *v = rev[0];
    return s == HOST_MBOX_OK && rev[0] != 0;
}

static void snapshot_pre(void) {
    uint32_t bad;
    for(unsigned i = 0; i < N_REGS; i++) {
        pre_regs[i] = sdc(regs[i].off);
        t_note("PRE %s=%x", regs[i].name, pre_regs[i]);
    }
    pre_sum = buf_sum(&bad);
    fw_rev(&pre_fwrev);
    t_note("PRE buffer arm=%x bytes=%d checksum=%x off-pattern=%d fwrev=%x", BUF_ARM, BUF_BYTES,
           pre_sum, bad, pre_fwrev);
}

// R4.undisturbed for one step; returns 1 if everything matches.
static int undisturbed(const char *step) {
    int ok = 1;
    for(unsigned i = 0; i < N_REGS; i++) {
        uint32_t v = sdc(regs[i].off);
        int same = v != NO_VALUE && (v & regs[i].mask) == (pre_regs[i] & regs[i].mask);
        t_note("POST[%s] %s=%x pre=%x compared-mask=%x %s", step, regs[i].name, v, pre_regs[i],
               regs[i].mask, same ? "same" : "DIFFERS");
        ok &= same;
        if(regs[i].off == DF_SDC_CS_OFFSET) {
            int exc = v == NO_VALUE || (v & DF_SDC_CS_EXCEPTION_MASK);
            t_note("POST[%s] SD_CS EXCEPTION=%d SDUP=%d", step, !!(v & DF_SDC_CS_EXCEPTION_MASK),
                   !!(v & DF_SDC_CS_SDUP_MASK));
            ok &= !exc;
        }
    }
    uint32_t bad, s = buf_sum(&bad), rev = 0;
    int mb = fw_rev(&rev);
    t_note("POST[%s] buffer checksum=%x pre=%x off-pattern=%d; mailbox fwrev %s %x (pre %x)", step,
           s, pre_sum, bad, mb ? "answers" : "FAILED", rev, pre_fwrev);
    ok &= s == pre_sum && bad == 0 && mb && rev == pre_fwrev;
    t_check("R4.undisturbed", ok, "after %s: buffer, SD_CS/SA/SB/SC/SD/SE, EXCEPTION, mailbox %s",
            step, ok ? "unchanged" : "DISTURBED");
    return ok;
}

#if R3_VERDICT_GO
static uint32_t vpu_mr_fn;
static volatile uint32_t mr_res[6] __attribute__((aligned(32)));

typedef struct { int call_ok, done, tmo, addr_ok, rw0; uint32_t rc, word, rdata, us; } mrr_t;

// one SD_MR mode-register READ of <mr> by our VPU image.  Refuses any word
// outside the read-only set MR5..MR8 and any target but SD_MR.
static mrr_t mr_read(uint32_t mr) {
    mrr_t m = { 0 };
    uint32_t target = DF_SDC_BASE_BUS + DF_SDC_MR_OFFSET;
    if(!vpu_mr_fn || mr < DF_LPD_MR5_ADDR || mr > DF_LPD_MR8_ADDR) {
        t_note("mr_read(%x) refused", mr);
        return m;
    }
    for(unsigned i = 0; i < 6; i++)
        mr_res[i] = NO_VALUE;
    dev_barrier();
    uint32_t r[6] = { HW_RAM_BUS((uint32_t)mr_res), target,
                      HF_BCM_SYSTIMER_BUS + HF_BCM_SYSTIMER_CLO, mr, MR_TIMEOUT_US, 0 }, r0 = 0xFF;
    host_mbox_status_t s = host_vc_exec(vpu_mr_fn, r, &r0);
    dev_barrier();
    uint32_t w[6];
    for(unsigned i = 0; i < 6; i++)
        w[i] = mr_res[i];
    m.rc = r0;
    m.word = w[5];
    m.call_ok = s == HOST_MBOX_OK && r0 == 0;
    m.done = !!(w[3] & DF_SDC_MR_DONE_MASK) && !!(w[5] & DF_SDC_MR_DONE_MASK);
    m.tmo = !!(w[3] & DF_SDC_MR_TIMEOUT_MASK) || !!(w[5] & DF_SDC_MR_TIMEOUT_MASK);
    m.addr_ok = (w[5] & DF_SDC_MR_ADDR_MASK) == mr && (w[3] & DF_SDC_MR_ADDR_MASK) == mr;
    m.rw0 = !(w[5] & (DF_SDC_MR_RW_MASK | DF_SDC_MR_HI_Z_MASK));
    m.rdata = (w[5] & DF_SDC_MR_RDATA_MASK) >> 16;
    m.us = w[4] - w[0];
    t_note("MRR mr=%d call=%s rc=%d clo0=%d pre=%x clo_st=%d wait2=%x clo_done=%d final=%x "
           "us=%d rdata=%x", mr, host_mbox_strerror(s), r0, w[0], w[1], w[2], w[3], w[4], w[5],
           m.us, m.rdata);
    mr_fields("  after", w[5]);
    if((w[3] & DF_SDC_MR_RDATA_MASK) != (w[5] & DF_SDC_MR_RDATA_MASK))
        t_note("  RDATA at DONE %x differs from the re-read %x", w[3], w[5]);
    return m;
}

// three reads of <mr>; *v gets the common RDATA; returns 1 if all completed
// cleanly (DONE, no TIMEOUT, ADDR = mr, RW = HI_Z = 0) and agree.
static int mr_read3(uint32_t mr, uint32_t *v) {
    int ok = 1;
    uint32_t first = NO_VALUE;
    for(unsigned k = 0; k < MR_REPEATS; k++) {
        mrr_t m = mr_read(mr);
        ok &= m.call_ok && m.done && !m.tmo && m.addr_ok && m.rw0;
        if(k == 0)
            first = m.rdata;
        else
            ok &= m.rdata == first;
    }
    *v = first;
    t_note("MR%d rdata=%x three-read %s", mr, first, ok ? "consistent" : "NOT consistent/clean");
    return ok;
}

static const char *manufacturer(uint32_t id) {
    switch(id) {
    case DF_LPD_MR5_SAMSUNG: return "Samsung";
    case DF_LPD_MR5_ELPIDA:  return "Elpida";
    case DF_LPD_MR5_NANYA:   return "Nanya";
    case DF_LPD_MR5_HYNIX:   return "Hynix";
    case DF_LPD_MR5_MICRON:  return "Micron";
    default:                 return "not in lpd.mr5.* facts";
    }
}
#endif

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
#if R3_VERDICT_GO
    volatile uint8_t *mi = (volatile uint8_t *)(arm + VPU_MR_OFFSET);
    for(unsigned i = 0; i < VPU_R4_SDC_MRR_SIZE; i++)
        mi[i] = vpu_r4_sdc_mrr_image[i];
#endif
    dev_barrier();
    vpu_fn = arm | HF_VCEXEC_ARM_COHERENT_ALIAS;
    static volatile uint32_t probe = 0x5D0C0DE4;   // our choice: marker
    uint32_t v = 0;
    vpu_rd(HW_RAM_BUS((uint32_t)&probe), &v);
    t_note("vpu stub at %x reads RAM marker %x -> %x", vpu_fn, probe, v);
    if(v != probe) {
        vpu_fn = 0;
        return;
    }
#if R3_VERDICT_GO
    // the image as the VPU sees it must be the one built (CRC printed by make)
    int same = 1;
    for(unsigned i = 0; i < VPU_R4_SDC_MRR_SIZE; i++)
        same &= mi[i] == vpu_r4_sdc_mrr_image[i];
    if(same)
        vpu_mr_fn = (arm + VPU_MR_OFFSET) | HF_VCEXEC_ARM_COHERENT_ALIAS;
    t_note("MR image %d bytes crc32=%x at %x: %s", VPU_R4_SDC_MRR_SIZE, VPU_R4_SDC_MRR_CRC32,
           vpu_mr_fn, same ? "ok" : "MISMATCH");
#endif
}

void notmain(void) {
    t_begin("R4");
    t_note("system timer CLO at entry: %d us", clo());

    host_protect_mmio_add(DF_SDC_BASE_BUS, SDC_GUARD_LEN, "live SDRAM controller");
    host_protect_mmio_add(DF_SDC_APHY_BASE_BUS, PHY_BLOCK, "SDRAM address PHY and DDR PLL");
    host_protect_mmio_add(DF_SDC_DPHY_BASE_BUS, PHY_BLOCK, "SDRAM data PHY");
    host_protect_mmio_add(HF_BCM_CM_BUS_BASE + DF_SDC_CM_SDCCTL_OFFSET, CM_SDC_LEN,
                          "CM_SDCCTL/CM_SDCDIV");

    // ------------------------------------------------ R4.mode
    t_note("MODE %s verdict_log=%s", R3_VERDICT_GO ? "GO" : "NOGO", R3_VERDICT_LOG);
    t_check("R4.mode", 1, "built for R3 verdict %s (%s); SD_MR store path %s",
            R3_VERDICT_GO ? "GO" : "NOGO", R3_VERDICT_LOG,
            R3_VERDICT_GO ? "compiled in" : "compiled out");

    uint32_t mbase = 0, msize = 0;
    int mem_ok = host_mem_check(BUF_ARM, BUF_ARM + BUF_BYTES, &mbase, &msize);
    t_note("ARM memory base=%x size=%x; buffer %x..%x fits=%d", mbase, msize, BUF_ARM,
           BUF_ARM + BUF_BYTES, mem_ok);
    uint32_t handle = 0;
    if(mem_ok)
        setup_vpu(&handle);
    if(!mem_ok || !vpu_fn) {
        t_check("R4.undisturbed", 0, "no buffer (%d) or no VPU route (%x): nothing done", mem_ok,
                vpu_fn);
        t_end();
        return;
    }
    t_note("route: vpu (R1.route)");

    buf_fill();
    mr_fields("SD_MR before the MR step", sdc(DF_SDC_MR_OFFSET));
    snapshot_pre();

#if R3_VERDICT_GO
    // ------------------------------------------------ R4.mr8: first SD_MR command, alone
    uint32_t mr8 = NO_VALUE, mr5 = NO_VALUE, mr6 = NO_VALUE, mr7 = NO_VALUE;
    int mr8_ok = mr_read3(DF_LPD_MR8_ADDR, &mr8);
    int und8 = undisturbed("MR8");

    int rest_ok = 0, mr5_ok = 0;
    if(und8) {
        // ------------------------------------------------ R4.mr5_mr6_mr7
        mr5_ok = mr_read3(DF_LPD_MR5_ADDR, &mr5);
        int mr6_ok = mr_read3(DF_LPD_MR6_ADDR, &mr6);
        int mr7_ok = mr_read3(DF_LPD_MR7_ADDR, &mr7);
        rest_ok = mr5_ok && mr6_ok && mr7_ok;
        t_note("MRVALUES MR5=%x MR6=%x MR7=%x MR8=%x", mr5, mr6, mr7, mr8);
        t_note("MR5 manufacturer id %x = %s (JEDEC LPDDR2 MR5, lpd.mr5.*)", mr5,
               manufacturer(mr5 & DF_LPD_MR5_MANID_MASK));
        t_note("MR8 decode: type=%d density=%d io_width=%d (lpd.mr8.* fields)",
               (mr8 & DF_LPD_MR8_TYPE_MASK) >> DF_LPD_MR8_TYPE_SHIFT,
               (mr8 & DF_LPD_MR8_DENSITY_MASK) >> DF_LPD_MR8_DENSITY_SHIFT,
               (mr8 & DF_LPD_MR8_IOWIDTH_MASK) >> DF_LPD_MR8_IOWIDTH_SHIFT);
        undisturbed("MR5-MR7");
    } else {
        t_note("MR5/MR6/MR7 not issued: the undisturbed check after MR8 failed");
    }
    t_check("R4.mr5_mr6_mr7", und8 && rest_ok, "MR5=%x MR6=%x MR7=%x (issued=%d)", mr5, mr6, mr7,
            und8);

    int ctl = mr5_ok && mr5 != mr8;
    t_note("mr8 control: MR5 rdata %x vs MR8 rdata %x (MR5 clean=%d): %s", mr5, mr8, mr5_ok,
           ctl ? "differ, ok" : "FAILED");
    t_fact("sdc.mr.read_protocol", "R4.mr8", mr8_ok, ctl, "mr8_rdata=%x", mr8);
    t_fact("lpd.mr8.expected_4gb_x32_s4", "R4.mr8", mr8_ok && mr8 == DF_LPD_MR8_4GB_X32_S4, ctl,
           "%x", mr8);
    t_check("R4.mr8", mr8_ok && ctl && mr8 == DF_LPD_MR8_4GB_X32_S4,
            "MR8 rdata %x three-read clean=%d, control MR5 %x", mr8, mr8_ok, mr5);
    mr_fields("SD_MR at the end", sdc(DF_SDC_MR_OFFSET));
#else
    t_note("NOGO per %s: no SD_MR store issued (store path compiled out)", R3_VERDICT_LOG);
    t_note("MR8, MR5, MR6, MR7 not issued (NOGO)");
    t_check("R4.mr5_mr6_mr7", 1, "NOGO: MR5/MR6/MR7 not issued");
    undisturbed("NOGO");
#endif

    if(handle) {
        uint32_t us = 0, rls = 0;
        host_vc_mem_unlock(handle, &us);
        host_vc_mem_release(handle, &rls);
        t_note("vpu buffer unlock=%x release=%x", us, rls);
    }
    t_end();
}
