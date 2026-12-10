// R4: memory map.  The full enumerate program: power, SDIO card init, CCCR/CIS, F1 + ALP,
// chip id, then the EROM core list and the SOCRAM size, in two passes separated by a WL_ON-low
// power-off of the WLAN section.
//
//   R4.erom          EROM walked from ChipCommon 0xFC (Linux dmp_erom_scan/get_regaddr method)
//                    to the EOT descriptor; every core's id, rev, base, wrapper printed
//                    (control: ChipCommon 0x800 at 0x18000000, as the chip-id read proved)
//   R4.cores         ARM_CM3, SOCRAM and SDIO at their fixed bases; no ARM_CR4
//   R4.socram_state  SOCRAM wrapper IOCTL / RESET_CTL as found; core-up test result
//   R4.socram_reset  reset sequence if the core is down (each write's read-backs printed),
//                    else 'SOCRAM already up, no reset' and no wrapper write
//                    (control on the up path: the two registers re-read just before coreinfo)
//   R4.banks         SOCRAM rev, coreinfo, every bankinfo; branch; bit 6 clear in every bank
//   R4.ram_size      sum of banks = 0x80000; 'RAM base 0x0 size 0x80000'
//   R4.summary       R1-R3 results repeated (OCR, RCA, CCCR, MANFID, BT_ON, chip id across a
//                    WL_ON-low power-off with the CMD5-timeout and IOEN/ChipClockCSR controls)
//
// Verdicts come from pass 0; pass 1 (after the power-off) repeats the memory map for comparison.
// Chip-side writes: CMD52 to FBR1 block size, CCCR IOEN, F1 SBADDR LOW/MID/HIGH, ChipClockCSR
// (wl_cmd52_write refuses the SPROM range); backplane writes only to the SOCRAM wrapper IOCTL /
// RESET_CTL (only if the core is down) and the SOCRAM bankidx register.  wl_bp_write32 refuses
// all of ChipCommon's register space (OTP/SROM).  Nothing else is written.  Ends with WL_ON low,
// the card clock off and the pins back as found.
#include "wl-sdio.h"
#include "dtest.h"

#define OFF_MS           20      // our choice: WL_ON low time (>= wbrd.wl_reg_on.min_off_ms), as R3
#define IORDY_TIMEOUT_US 1000000 // our choice, as R3
#define ALP_TIMEOUT_US   1000000 // our choice, as R3 (brcmfmac PMU_MAX_TRANSITION_DLY)
#define N_PASS           2
#define EROM_MAX_WORDS   1024    // our choice: bound the walk at 4 KB of EROM (Plan 9 reads 512 B)
#define MAX_CORES        24      // our choice
#define MAX_BANKS        32      // our choice: rev >= 23 coreinfo allows up to 31
#define RST_POLLS        10      // our choice: RESET_CTL reads waiting for bit 0 = 1 (Linux: 300 us)
#define RST_CLEAR_MAX    50      // wsoc.wrap.reset_seq: RESET_CTL = 0 up to 50 tries (Linux L470-478)
#define RST_CLEAR_US     50      // Linux usleep_range(40, 60) between tries
#define MAX_LOG          80      // our choice: wrapper-write log entries
#define CIS_MAX_STEPS    400     // our choice: tuples read looking for MANFID (the area bounds it too)

#define FBR1_BLKSIZE    (DF_SDIO_FN1 * DF_SDIO_FBR_STRIDE + DF_SDIO_FBR_BLKSIZE)
#define ALP_REQ         (DF_CLKCSR_HW_CLKREQ_OFF | DF_CLKCSR_ALP_AVAIL_REQ)    // 0x28
#define ALP_FORCE       (DF_CLKCSR_HW_CLKREQ_OFF | DF_CLKCSR_FORCE_ALP)        // 0x21
#define CSR_REQ_MASK    ((uint8_t)~(DF_CLKCSR_ALP_AVAIL | DF_CLKCSR_HT_AVAIL))
#define BP_CHIPID       (DF_WSOC_CHIPCOMMON_BASE + DF_WSOC_CC_CHIPID_OFF)
#define BP_EROMPTR      (DF_WSOC_CHIPCOMMON_BASE + DF_WSOC_CC_EROMPTR_OFF)
#define SR_IOCTL        (DF_WSOC_SOCRAM_WRAP + DF_WSOC_WRAP_IOCTL)
#define SR_RESETCTL     (DF_WSOC_SOCRAM_WRAP + DF_WSOC_WRAP_RESETCTL)
#define SR_COREINFO     (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_COREINFO)
#define SR_BANKIDX      (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKIDX)
#define SR_BANKINFO     (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKINFO)
#define IOCTL_UPMASK    (DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK)
#define BANKINFO_BIT6   0x40     // the bit where the 0x7F and 0x3F masks differ (wsoc.socram.bankinfo_size_mask)

#define FIELD(w, m)     (((w) & (m)) >> __builtin_ctz(m))

// ------------------------------------------------------------------ data
typedef struct {
    uint16_t id;
    uint8_t  rev, nmw, nsw;
    uint32_t cia, cib;      // raw component words
    uint32_t idx;           // word index of CIA in the EROM
    int      rc;            // get_regaddr result: 0 ok, -1 no port/address desc, -2 EOT inside
    uint32_t base, wrap;
} core_t;

typedef struct { const char *what; uint32_t wr; int rc; uint32_t ioctl, rst; } wlog_t;

typedef struct {
    // EROM
    int      eromptr_rc;
    uint32_t eromptr;
    uint32_t words[EROM_MAX_WORDS];
    unsigned n_words;       // words read
    int      read_err;      // first wl_bp_read32 error (0 none)
    uint32_t err_idx;
    int      eot;           // walk ended on an EOT descriptor
    uint32_t eot_idx;
    int      bad_cib;       // a CIA not followed by a CIB
    unsigned n_cores;
    core_t   core[MAX_CORES];
    // SOCRAM state
    int      st_rc[2];
    uint32_t ioctl0, rst0;
    int      up0;
    // reset
    int      did_reset;
    wlog_t   log[MAX_LOG];
    unsigned n_log;
    int      skip_disable;  // RESET_CTL bit 0 was already set
    unsigned set_polls;     // reads until bit 0 read 1
    int      set_ok;
    unsigned clr_tries;     // RESET_CTL = 0 writes
    int      inreset_ok;    // in-reset IOCTL=FGC|CLK write logged
    uint32_t inreset_ioctl, inreset_rst;  // read-backs after that write
    int      st2_rc[2];
    uint32_t ioctl1, rst1;  // just before coreinfo (both paths)
    int      up1;
    // banks
    int      ci_rc;
    uint32_t coreinfo;
    int      sr_rev;        // -1: no SOCRAM in the EROM
    int      branch;        // 0 coreinfo-only (rev<=7 or 12), 1 bank walk 0xF0, 2 bank walk 0x1F0
    unsigned nb;
    int      bk_rc[MAX_BANKS], bi_rc[MAX_BANKS], bx_rc[MAX_BANKS];
    uint32_t bankidx_rd[MAX_BANKS], bankinfo[MAX_BANKS];
    uint32_t ramsize;
    int      size_ok_reads; // every read/write in the size calculation returned 0
    // RAM reads (read-only)
    int      ram_rc[2];
    uint32_t ram_w[2];
} memmap_t;

typedef struct {
    uint32_t low_us;
    unsigned bt_level, bt_fsel;
    host_sdio_status_t cmd5_low;
    uint32_t cmd5_low_us;
    int ident;
    wl_card_t c;
    // CCCR
    uint8_t cccr[0x14], brcm[3];
    int     cccr_rc[0x14], brcm_rc[3];
    // CIS
    int      cis_ptr_rc;
    uint32_t cis_ptr;
    int      manfid;        // 1 found
    uint32_t manfid_addr;
    uint16_t vendor, device;
    int      cis_end_rc;    // last wl_cis_next result
    // F1
    uint8_t ioen_pre;
    int     blk_rc[2];
    uint8_t blk_rd[2];
    int     ioen_rc;
    uint8_t ioen_rb;
    int     iordy_us;
    uint8_t iordy;
    int     win_rc;
    // ALP
    uint8_t csr_pre;
    int     csr_pre_rc, req_rc, force_rc;
    uint8_t csr_rb, csr_avail, csr_final;
    int     alp_us;
    // chipid
    int      id_rc;
    uint32_t id;
    // memory map
    int      mm_done;
    memmap_t mm;
} pass_t;

static pass_t ps[N_PASS];

// ------------------------------------------------------------------ EROM walk
// one EROM word by index, read on demand and kept; 0 ok, else error (walk stops)
static int erom_word(memmap_t *m, uint32_t idx, uint32_t *v) {
    if(idx >= EROM_MAX_WORDS)
        return -1000;
    while(m->n_words <= idx) {
        uint32_t w = 0;
        int r = wl_bp_read32(m->eromptr + 4 * m->n_words, &w, 0);
        if(r) {
            m->read_err = r;
            m->err_idx = m->n_words;
            return r;
        }
        m->words[m->n_words++] = w;
    }
    *v = m->words[idx];
    return 0;
}

// brcmf_chip_dmp_get_desc: word at *idx, advance; type with the GT32 flag folded into ADDRESS.
// type may be NULL (a raw word: upper address or size descriptor)
static int get_desc(memmap_t *m, uint32_t *idx, uint32_t *val, unsigned *type) {
    int r = erom_word(m, *idx, val);
    if(r)
        return r;
    (*idx)++;
    if(type) {
        *type = *val & DF_WSOC_EROM_DESC_TYPE_MASK;
        if((*type & ~DF_WSOC_EROM_DESC_ADDRSIZE_GT32) == DF_WSOC_EROM_DESC_ADDRESS)
            *type = DF_WSOC_EROM_DESC_ADDRESS;
    }
    return 0;
}

// brcmf_chip_dmp_get_regaddr (linux chip.c L833-904).  Returns 0, -1, -2, or a read error (>0 or
// < -2 is mapped to -3 after recording it in m->read_err).
static int get_regaddr(memmap_t *m, uint32_t *idx, uint32_t *base, uint32_t *wrap) {
    uint32_t val;
    unsigned d, wraptype;
    *base = *wrap = 0;
    if(get_desc(m, idx, &val, &d)) return -3;
    if(d == DF_WSOC_EROM_DESC_MPORT)
        wraptype = DF_WSOC_EROM_STYPE_MWRAP;
    else if(d == DF_WSOC_EROM_DESC_ADDRESS) {
        (*idx)--;
        wraptype = DF_WSOC_EROM_STYPE_SWRAP;
    } else {
        (*idx)--;
        return -1;
    }
    do {
        do {
            if(get_desc(m, idx, &val, &d)) return -3;
            if(d == DF_WSOC_EROM_DESC_EOT) {
                (*idx)--;
                return -2;
            }
        } while(d != DF_WSOC_EROM_DESC_ADDRESS && d != DF_WSOC_EROM_DESC_COMPONENT);
        if(d == DF_WSOC_EROM_DESC_COMPONENT) {
            (*idx)--;
            return 0;
        }
        uint32_t x;
        if(val & DF_WSOC_EROM_DESC_ADDRSIZE_GT32)
            if(get_desc(m, idx, &x, 0)) return -3;
        unsigned sz = FIELD(val, DF_WSOC_EROM_ADDR_SZ_MASK);
        if(sz == DF_WSOC_EROM_SZ_DESC) {
            if(get_desc(m, idx, &x, 0)) return -3;
            if(x & DF_WSOC_EROM_DESC_ADDRSIZE_GT32)
                if(get_desc(m, idx, &x, 0)) return -3;
        }
        if(sz != DF_WSOC_EROM_SZ_4K && sz != DF_WSOC_EROM_SZ_8K)
            continue;
        unsigned st = FIELD(val, DF_WSOC_EROM_ADDR_TYPE_MASK);
        if(*base == 0 && st == DF_WSOC_EROM_STYPE_SLAVE)
            *base = val & DF_WSOC_EROM_ADDR_BASE_MASK;
        if(*wrap == 0 && st == wraptype)
            *wrap = val & DF_WSOC_EROM_ADDR_BASE_MASK;
    } while(*base == 0 || *wrap == 0);
    return 0;
}

// brcmf_chip_dmp_erom_scan (L906-963), except every component is listed (Linux skips cores
// with no wrappers unless they are PMU/GCI); the loop is bounded by EROM_MAX_WORDS.
static void erom_scan(memmap_t *m) {
    uint32_t idx = 0, val;
    unsigned type = 0;
    while(1) {
        uint32_t at = idx;
        if(get_desc(m, &idx, &val, &type))
            return;
        if(type == DF_WSOC_EROM_DESC_EOT) {
            m->eot = 1;
            m->eot_idx = at;
            return;
        }
        if(!(val & DF_WSOC_EROM_DESC_VALID) || type == DF_WSOC_EROM_DESC_EMPTY
           || type != DF_WSOC_EROM_DESC_COMPONENT)
            continue;
        uint32_t cib;
        unsigned t2;
        if(get_desc(m, &idx, &cib, &t2))
            return;
        if((cib & DF_WSOC_EROM_DESC_TYPE_MASK) != DF_WSOC_EROM_DESC_COMPONENT) {
            m->bad_cib = 1;
            return;
        }
        core_t c;
        c.cia = val;
        c.cib = cib;
        c.idx = at;
        c.id = (val & DF_WSOC_EROM_CIA_PARTNUM_MASK) >> DF_WSOC_EROM_CIA_PARTNUM_SHIFT;
        c.rev = FIELD(cib, DF_WSOC_EROM_CIB_REV_MASK);
        c.nmw = FIELD(cib, DF_WSOC_EROM_CIB_NMW_MASK);
        c.nsw = FIELD(cib, DF_WSOC_EROM_CIB_NSW_MASK);
        c.rc = get_regaddr(m, &idx, &c.base, &c.wrap);
        if(m->n_cores < MAX_CORES)
            m->core[m->n_cores++] = c;
        if(c.rc == -3)
            return;
    }
}

static const core_t *find_core(const memmap_t *m, unsigned id) {
    for(unsigned i = 0; i < m->n_cores; i++)
        if(m->core[i].id == id)
            return &m->core[i];
    return 0;
}

// ------------------------------------------------------------------ SOCRAM wrapper
static int core_up(uint32_t ioctl, uint32_t rst) {        // wsoc.wrap.core_up
    return (ioctl & IOCTL_UPMASK) == DF_WSOC_IOCTL_CLK && !(rst & DF_WSOC_RESETCTL_RESET);
}

// write one wrapper register, then read both back into the log
static int wr_log(memmap_t *m, const char *what, uint32_t addr, uint32_t v) {
    wlog_t e = { what, v, 0, 0xEEEEEEEE, 0xEEEEEEEE };
    e.rc = wl_bp_write32(addr, v, 0);
    wl_bp_read32(SR_IOCTL, &e.ioctl, 0);
    wl_bp_read32(SR_RESETCTL, &e.rst, 0);
    if(m->n_log < MAX_LOG)
        m->log[m->n_log++] = e;
    return e.rc;
}

// wsoc.wrap.reset_seq with prereset = reset = postreset = 0 (Linux ai_resetcore / ai_coredisable)
static void socram_reset(memmap_t *m) {
    uint32_t v = 0;
    m->did_reset = 1;
    wl_bp_read32(SR_RESETCTL, &v, 0);
    m->skip_disable = (v & DF_WSOC_RESETCTL_RESET) != 0;
    m->set_ok = m->skip_disable;
    if(!m->skip_disable) {
        wr_log(m, "disable IOCTL=FGC|CLK", SR_IOCTL, DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK);
        wr_log(m, "disable RESET_CTL=1", SR_RESETCTL, DF_WSOC_RESETCTL_RESET);
        for(m->set_polls = 1; m->set_polls <= RST_POLLS; m->set_polls++) {
            if(wl_bp_read32(SR_RESETCTL, &v, 0) == 0 && v == DF_WSOC_RESETCTL_RESET) {
                m->set_ok = 1;
                break;
            }
        }
    }
    m->inreset_ok = wr_log(m, "in-reset IOCTL=FGC|CLK", SR_IOCTL, DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK) == 0 &&
                    m->n_log > 0;
    if(m->n_log > 0) {
        m->inreset_ioctl = m->log[m->n_log - 1].ioctl;
        m->inreset_rst   = m->log[m->n_log - 1].rst;
    }
    m->clr_tries = 0;
    while(wl_bp_read32(SR_RESETCTL, &v, 0) == 0 && (v & DF_WSOC_RESETCTL_RESET)) {
        wr_log(m, "release RESET_CTL=0", SR_RESETCTL, 0);
        m->clr_tries++;
        if(m->clr_tries > RST_CLEAR_MAX)
            break;
        delay_us(RST_CLEAR_US);
    }
    wr_log(m, "post IOCTL=CLK", SR_IOCTL, DF_WSOC_IOCTL_CLK);
}

static void memmap(memmap_t *m) {
    m->eromptr_rc = wl_bp_read32(BP_EROMPTR, &m->eromptr, 0);
    if(m->eromptr_rc)
        return;
    erom_scan(m);

    // socram_state: as found
    m->ioctl0 = m->rst0 = 0xEEEEEEEE;
    m->st_rc[0] = wl_bp_read32(SR_IOCTL, &m->ioctl0, 0);
    m->st_rc[1] = wl_bp_read32(SR_RESETCTL, &m->rst0, 0);
    m->up0 = !m->st_rc[0] && !m->st_rc[1] && core_up(m->ioctl0, m->rst0);
    if(!m->up0 && !m->st_rc[0] && !m->st_rc[1])
        socram_reset(m);
    m->ioctl1 = m->rst1 = 0xEEEEEEEE;
    m->st2_rc[0] = wl_bp_read32(SR_IOCTL, &m->ioctl1, 0);
    m->st2_rc[1] = wl_bp_read32(SR_RESETCTL, &m->rst1, 0);
    m->up1 = !m->st2_rc[0] && !m->st2_rc[1] && core_up(m->ioctl1, m->rst1);

    // banks (wsoc.socram.ramsize_calc); only with the core up
    const core_t *sr = find_core(m, DF_WSOC_COREID_SOCRAM);
    m->sr_rev = sr ? sr->rev : -1;
    m->size_ok_reads = 0;
    if(!m->up1 || !sr)
        return;
    m->ci_rc = wl_bp_read32(SR_COREINFO, &m->coreinfo, 0);
    if(m->ci_rc)
        return;
    int ok = 1;
    unsigned rev = m->sr_rev;
    if(rev <= 7 || rev == 12) {
        m->branch = 0;
        unsigned nb = FIELD(m->coreinfo, DF_WSOC_SRCI_SRNB_MASK);
        unsigned bsz = FIELD(m->coreinfo, DF_WSOC_SRCI_SRBSZ_MASK);
        unsigned lss = FIELD(m->coreinfo, DF_WSOC_SRCI_LSS_MASK);
        m->nb = nb;
        if(lss)
            nb--;
        m->ramsize = nb * (1u << (bsz + DF_WSOC_SR_BSZ_BASE));
        if(lss)
            m->ramsize += 1u << ((lss - 1) + DF_WSOC_SR_BSZ_BASE);
    } else {
        m->branch = rev >= 23 ? 2 : 1;
        uint32_t mask = DF_WSOC_SRCI_SRNB_MASK | (rev >= 23 ? DF_WSOC_SRCI_SRNB_MASK_EXT : 0);
        m->nb = (m->coreinfo & mask) >> DF_WSOC_SRCI_SRNB_SHIFT;
        m->ramsize = 0;
        for(unsigned i = 0; i < m->nb && i < MAX_BANKS; i++) {
            uint32_t bx = (DF_WSOC_SOCRAM_MEMTYPE_RAM << DF_WSOC_BANKIDX_MEMTYPE_SHIFT) | i;
            m->bk_rc[i] = wl_bp_write32(SR_BANKIDX, bx, 0);
            m->bankidx_rd[i] = 0xEEEEEEEE;
            m->bx_rc[i] = wl_bp_read32(SR_BANKIDX, &m->bankidx_rd[i], 0);
            m->bankinfo[i] = 0;
            m->bi_rc[i] = wl_bp_read32(SR_BANKINFO, &m->bankinfo[i], 0);
            ok = ok && !m->bk_rc[i] && !m->bx_rc[i] && !m->bi_rc[i];
            m->ramsize += ((m->bankinfo[i] & DF_WSOC_BANKINFO_SZMASK) + 1) * DF_WSOC_BANKINFO_SZBASE;
        }
        if(m->nb > MAX_BANKS)
            ok = 0;
    }
    m->size_ok_reads = ok;
    // read-only look at the first and last RAM word at the reported base/size
    m->ram_rc[0] = wl_bp_read32(DF_WSOC_RAM_BASE, &m->ram_w[0], 0);
    m->ram_rc[1] = m->ramsize ? wl_bp_read32(DF_WSOC_RAM_BASE + m->ramsize - 4, &m->ram_w[1], 0) : -999;
}

// ------------------------------------------------------------------ R1-R3 repeat
static void power_cycle(pass_t *p) {
    wl_power(0);
    uint32_t t0 = timer_get_usec();
    p->bt_fsel = host_gpio_fsel_get(WL_BT_PIN);        // read only: BT_ON is never driven
    p->bt_level = host_gpio_read(WL_BT_PIN);
    host_sdio_cmd_diag_t d;
    p->cmd5_low = wl_cmd(DF_SDIO_CMD5, 0, WL_RSP_R4, &d);
    p->cmd5_low_us = d.us;
    while(t_since(t0) < OFF_MS * 1000u)
        ;
    wl_power(1);
    p->low_us = t_since(t0);
    uint32_t th = timer_get_usec();
    while(t_since(th) < DF_WBRD_POWER_UP_SDIO_WAIT_MS * 1000u)
        ;
}

static void run_pass(pass_t *p) {
    p->ident = wl_card_ident(&p->c);
    if(p->ident)
        return;
    // CCCR 0x00-0x13 and the Broadcom bytes 0xF0-0xF2 (as R2)
    for(unsigned a = 0; a < sizeof p->cccr; a++) {
        p->cccr[a] = 0xEE;
        p->cccr_rc[a] = wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_REV + a, &p->cccr[a], 0);
    }
    for(unsigned a = 0; a < 3; a++) {
        p->brcm[a] = 0xEE;
        p->brcm_rc[a] = wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_BRCM_CARDCAP + a, &p->brcm[a], 0);
    }
    p->ioen_pre = p->cccr[DF_CCCR_IOEN - DF_CCCR_REV];
    // common CIS up to MANFID
    p->cis_ptr_rc = wl_read_ptr24(DF_CCCR_CIS_PTR, &p->cis_ptr);
    if(!p->cis_ptr_rc && WL_CIS_PTR_OK(p->cis_ptr)) {
        static wl_tuple_t t;
        uint32_t ptr = p->cis_ptr;
        for(unsigned n = 0; n < CIS_MAX_STEPS; n++) {
            int r = wl_cis_next(&ptr, &t);
            p->cis_end_rc = r;
            if(r != 1)
                break;
            if(t.code == DF_CISTPL_MANFID && t.link >= DF_CIS_MANFID_CARD_OFF + 2) {
                p->manfid = 1;
                p->manfid_addr = t.addr;
                p->vendor = t.body[DF_CIS_MANFID_MANF_OFF] | (t.body[DF_CIS_MANFID_MANF_OFF + 1] << 8);
                p->device = t.body[DF_CIS_MANFID_CARD_OFF] | (t.body[DF_CIS_MANFID_CARD_OFF + 1] << 8);
                break;
            }
        }
    }
    // F1 (as R3)
    p->blk_rc[0] = wl_cmd52_write(DF_SDIO_FN0, FBR1_BLKSIZE, DF_SDIO_F1_BLOCK_SIZE & 0xFF, 0);
    p->blk_rc[1] = wl_cmd52_write(DF_SDIO_FN0, FBR1_BLKSIZE + 1, DF_SDIO_F1_BLOCK_SIZE >> 8, 0);
    wl_cmd52_read(DF_SDIO_FN0, FBR1_BLKSIZE, &p->blk_rd[0], 0);
    wl_cmd52_read(DF_SDIO_FN0, FBR1_BLKSIZE + 1, &p->blk_rd[1], 0);
    p->ioen_rc = wl_cmd52_write(DF_SDIO_FN0, DF_CCCR_IOEN, p->ioen_pre | DF_CCCR_FUNC1_BIT, &p->ioen_rb);
    uint32_t t0 = timer_get_usec();
    p->iordy_us = -1;
    while(1) {
        uint8_t v = 0;
        int r = wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IORDY, &v, 0);
        uint32_t dt = t_since(t0);
        p->iordy = v;
        if(r == 0 && (v & DF_CCCR_FUNC1_BIT)) { p->iordy_us = dt; break; }
        if(dt > IORDY_TIMEOUT_US) break;
    }
    if(p->iordy_us < 0)
        return;
    p->win_rc = wl_set_window(DF_WSOC_CHIPCOMMON_BASE, 0);
    // ALP (as R3)
    p->csr_pre = 0xEE;
    p->csr_pre_rc = wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &p->csr_pre, 0);
    p->req_rc = wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, ALP_REQ, &p->csr_rb);
    t0 = timer_get_usec();
    p->alp_us = -1;
    p->csr_avail = p->csr_rb;
    if(p->req_rc == 0 && (p->csr_rb & DF_CLKCSR_ALP_AVAIL))
        p->alp_us = 0;
    while(p->alp_us < 0) {
        uint8_t v = 0;
        int r = wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &v, 0);
        uint32_t dt = t_since(t0);
        p->csr_avail = v;
        if(r == 0 && (v & DF_CLKCSR_ALP_AVAIL)) { p->alp_us = dt; break; }
        if(dt > ALP_TIMEOUT_US) break;
    }
    p->force_rc = -999;
    if(p->alp_us >= 0) {
        p->force_rc = wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, ALP_FORCE, 0);
        delay_us(DF_ALP_FORCE_DELAY_US);
    }
    p->csr_final = 0xEE;
    wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &p->csr_final, 0);
    if(p->alp_us < 0)
        return;
    p->id_rc = wl_bp_read32(BP_CHIPID, &p->id, 0);
    if(p->id_rc)
        return;
    p->mm_done = 1;
    memmap(&p->mm);
}

// ------------------------------------------------------------------ printing
static const char *core_name(unsigned id) {
    switch(id) {
    case DF_WSOC_COREID_CHIPCOMMON: return "ChipCommon";
    case DF_WSOC_COREID_SOCRAM:     return "SOCRAM";
    case DF_WSOC_COREID_SDIO:       return "SDIO";
    case DF_WSOC_COREID_ARM_CM3:    return "ARM_CM3";
    case DF_WSOC_COREID_ARM_CR4:    return "ARM_CR4";
    case DF_WSOC_COREID_D11:        return "D11";
    default:                        return "-";
    }
}

static void print_memmap(unsigned n, const memmap_t *m) {
    t_note("pass%d EROM pointer (CC+%x) rc=%d = %x", n, DF_WSOC_CC_EROMPTR_OFF, m->eromptr_rc, m->eromptr);
    if(m->eromptr_rc)
        return;
    for(unsigned i = 0; i < m->n_words; i += 8) {
        char line[160];
        unsigned k = 0;
        for(unsigned j = i; j < i + 8 && j < m->n_words; j++) {
            uint32_t w = m->words[j];
            static const char hx[] = "0123456789ABCDEF";
            for(int s = 28; s >= 0; s -= 4)
                line[k++] = hx[(w >> s) & 0xF];
            line[k++] = ' ';
        }
        line[k] = 0;
        t_note("pass%d erom[%x] %s", n, m->eromptr + 4 * i, line);
    }
    t_note("pass%d EROM walk: %d words read, eot=%d at word %d (%x), read_err=%d at word %d, bad_cib=%d, %d cores",
           n, m->n_words, m->eot, m->eot_idx, m->eromptr + 4 * m->eot_idx, m->read_err, m->err_idx,
           m->bad_cib, m->n_cores);
    for(unsigned i = 0; i < m->n_cores; i++) {
        const core_t *c = &m->core[i];
        t_note("pass%d core %d: id %x (%s) rev %d nmw %d nsw %d base %x wrap %x (cia %x cib %x @word %d rc %d)",
               n, i, c->id, core_name(c->id), c->rev, c->nmw, c->nsw, c->base, c->wrap, c->cia, c->cib,
               c->idx, c->rc);
    }
    t_note("pass%d SOCRAM wrapper as found: IOCTL @%x = %x (rc %d), RESET_CTL @%x = %x (rc %d); core-up test %s",
           n, SR_IOCTL, m->ioctl0, m->st_rc[0], SR_RESETCTL, m->rst0, m->st_rc[1],
           m->up0 ? "PASSES" : "FAILS");
    if(!m->did_reset)
        t_note("pass%d SOCRAM already up, no reset", n);
    else {
        t_note("pass%d SOCRAM reset: disable %s; RESET_CTL=1 seen after %d polls (ok %d)", n,
               m->skip_disable ? "skipped (RESET_CTL bit 0 already set)" : "run", m->set_polls, m->set_ok);
        for(unsigned i = 0; i < m->n_log; i++)
            t_note("pass%d   write %s (%x) rc=%d -> IOCTL=%x RESET_CTL=%x", n, m->log[i].what,
                   m->log[i].wr, m->log[i].rc, m->log[i].ioctl, m->log[i].rst);
        t_note("pass%d SOCRAM reset: RESET_CTL=0 written %d times", n, m->clr_tries);
    }
    t_note("pass%d SOCRAM wrapper before coreinfo: IOCTL=%x RESET_CTL=%x (rc %d %d); core-up test %s", n,
           m->ioctl1, m->rst1, m->st2_rc[0], m->st2_rc[1], m->up1 ? "PASSES" : "FAILS");
    if(!m->up1)
        return;
    static const char *br[] = { "rev<=7 or 12: coreinfo only", "rev 8..22: bank walk, nb mask 0xF0",
                                "rev>=23: bank walk, nb mask 0x1F0" };
    t_note("pass%d SOCRAM core rev %d (EROM); coreinfo @%x = %x (rc %d); branch %d (%s); banks %d", n,
           m->sr_rev, SR_COREINFO, m->coreinfo, m->ci_rc, m->branch, br[m->branch], m->nb);
    if(m->branch)
        for(unsigned i = 0; i < m->nb && i < MAX_BANKS; i++)
            t_note("pass%d bank %d: bankidx write %x rc=%d read %x; bankinfo=%x (rc %d) size field 0x7F->%d 0x3F->%d bit6=%d retention=%d -> %x bytes",
                   n, i, (DF_WSOC_SOCRAM_MEMTYPE_RAM << DF_WSOC_BANKIDX_MEMTYPE_SHIFT) | i, m->bk_rc[i],
                   m->bankidx_rd[i], m->bankinfo[i], m->bi_rc[i], m->bankinfo[i] & DF_WSOC_BANKINFO_SZMASK,
                   m->bankinfo[i] & 0x3F, !!(m->bankinfo[i] & BANKINFO_BIT6),
                   !!(m->bankinfo[i] & DF_WSOC_BANKINFO_RETNTRAM),
                   ((m->bankinfo[i] & DF_WSOC_BANKINFO_SZMASK) + 1) * DF_WSOC_BANKINFO_SZBASE);
    t_note("pass%d RAM size from the bank words: %x (%d KB), reads ok %d", n, m->ramsize, m->ramsize / 1024,
           m->size_ok_reads);
    t_note("pass%d RAM words (read only): [%x]=%x rc %d, [%x]=%x rc %d", n, DF_WSOC_RAM_BASE, m->ram_w[0],
           m->ram_rc[0], DF_WSOC_RAM_BASE + m->ramsize - 4, m->ram_w[1], m->ram_rc[1]);
}

static void print_pass(unsigned n, const pass_t *p) {
    t_note("pass%d off: WL_ON low %d us; BT_ON (GPIO %d) fsel=%d level=%d; CMD5 with WL_ON low -> %s in %d us",
           n, p->low_us, WL_BT_PIN, p->bt_fsel, p->bt_level, host_sdio_strerror(p->cmd5_low), p->cmd5_low_us);
    const wl_card_t *c = &p->c;
    t_note("pass%d card: step=%d (%s) R4 first=%x ready=%x OCR=%x tries=%d; R6=%x RCA=%x; CMD7 R1=%x",
           n, c->step, host_sdio_strerror(c->err), c->r4_first, c->r4_ready,
           c->r4_ready & HF_SDIO_R4_OCR_MASK, c->ready_tries, c->r6, c->rca, c->r1_select);
    if(p->ident)
        return;
    char line[160];
    unsigned k = 0;
    static const char hx[] = "0123456789ABCDEF";
    for(unsigned a = 0; a < sizeof p->cccr; a++) {
        line[k++] = p->cccr_rc[a] ? '?' : hx[p->cccr[a] >> 4];
        line[k++] = p->cccr_rc[a] ? '?' : hx[p->cccr[a] & 0xF];
        line[k++] = ' ';
    }
    line[k] = 0;
    t_note("pass%d CCCR 00-13: %s", n, line);
    t_note("pass%d CCCR F0-F2: %x %x %x (rc %d %d %d)", n, p->brcm[0], p->brcm[1], p->brcm[2],
           p->brcm_rc[0], p->brcm_rc[1], p->brcm_rc[2]);
    t_note("pass%d CIS pointer %x (rc %d); MANFID found %d @%x vendor=%x device=%x (last rc %d)", n,
           p->cis_ptr, p->cis_ptr_rc, p->manfid, p->manfid_addr, p->vendor, p->device, p->cis_end_rc);
    t_note("pass%d F1: FBR1 blksize %d (rc %d %d); IOEN pre=%x write rc=%d rb=%x; IORDY=%x after %d us; window rc=%d",
           n, p->blk_rd[0] | (p->blk_rd[1] << 8), p->blk_rc[0], p->blk_rc[1], p->ioen_pre, p->ioen_rc,
           p->ioen_rb, p->iordy, p->iordy_us, p->win_rc);
    t_note("pass%d ChipClockCSR before=%x (rc %d); write %x rc=%d rb=%x; ALP_AVAIL after %d us (csr %x); force %x rc=%d final=%x",
           n, p->csr_pre, p->csr_pre_rc, ALP_REQ, p->req_rc, p->csr_rb, p->alp_us, p->csr_avail, ALP_FORCE,
           p->force_rc, p->csr_final);
    t_note("pass%d chipid @%x: rc=%d word=%x: chip %d rev %d package %d cores %d type %d", n, BP_CHIPID,
           p->id_rc, p->id, FIELD(p->id, DF_WSOC_CHIPID_ID_MASK), FIELD(p->id, DF_WSOC_CHIPID_REV_MASK),
           FIELD(p->id, DF_WSOC_CHIPID_PKG_MASK), FIELD(p->id, DF_WSOC_CHIPID_CC_MASK),
           FIELD(p->id, DF_WSOC_CHIPID_TYPE_MASK));
    if(p->mm_done)
        print_memmap(n, &p->mm);
}

static int id_ok(uint32_t w) {
    return FIELD(w, DF_WSOC_CHIPID_ID_MASK) == DF_WSOC_CHIP_ID_43430
        && FIELD(w, DF_WSOC_CHIPID_REV_MASK) == DF_WSOC_CHIP_REV_ZEROW
        && FIELD(w, DF_WSOC_CHIPID_TYPE_MASK) == DF_WSOC_SOCI_AI;
}

// ------------------------------------------------------------------ verdicts
void notmain(void) {
    t_begin("R4");

    unsigned fsel_entry[6];
    for(unsigned p = HOST_SDIO_PIN_FIRST; p <= HOST_SDIO_PIN_LAST; p++)
        fsel_entry[p - HOST_SDIO_PIN_FIRST] = host_gpio_fsel_get(p);
    t_note("entry: WL_ON fsel=%d level=%d; BT_ON fsel=%d level=%d", host_gpio_fsel_get(WL_ON_PIN),
           host_gpio_read(WL_ON_PIN), host_gpio_fsel_get(WL_BT_PIN), host_gpio_read(WL_BT_PIN));
    unsigned rel = host_sdio_alt_bank_release();
    int hr = host_sdio_init();
    t_note("host_sdio_init rc=%d; GPIO 48-53 released from ALT3 mask=%x", hr, rel);
    if(!t_check("R4.setup", hr == 0, "host SDIO init rc=%d", hr))
        goto out;

    for(unsigned n = 0; n < N_PASS; n++) {
        power_cycle(&ps[n]);
        run_pass(&ps[n]);
        print_pass(n, &ps[n]);
    }
    pass_t *a = &ps[0], *b = &ps[1];
    const memmap_t *m = &a->mm;
    if(!t_check("R4.setup", a->mm_done && b->mm_done, "both passes reached the backplane (%d, %d)",
                a->mm_done, b->mm_done))
        goto out;

    // ---------------------------------------------------------- R4.erom
    const core_t *cc = find_core(m, DF_WSOC_COREID_CHIPCOMMON);
    int walk_ok = m->eromptr_rc == 0 && m->eot && !m->read_err && !m->bad_cib && m->n_cores > 0
               && m->n_cores < MAX_CORES;
    int cc_ok = cc && cc->base == DF_WSOC_CHIPCOMMON_BASE;
    t_result("erom_cores", m->n_cores);
    t_result("erom_words", m->n_words);
    t_fact("wsoc.erom.ptr_offset", "R4.erom", walk_ok, cc_ok, "eromptr=%x", m->eromptr);
    t_fact("wsoc.erom.scan", "R4.erom", walk_ok, cc_ok, "%dcores_eot@%d", m->n_cores, m->eot_idx);
    t_fact("wsoc.coreid.chipcommon", "R4.erom", walk_ok && cc_ok, 1, "%x@%x", cc ? cc->id : 0, cc ? cc->base : 0);

    // ---------------------------------------------------------- R4.cores
    const core_t *arm = find_core(m, DF_WSOC_COREID_ARM_CM3);
    const core_t *sr  = find_core(m, DF_WSOC_COREID_SOCRAM);
    const core_t *sd  = find_core(m, DF_WSOC_COREID_SDIO);
    const core_t *cr4 = find_core(m, DF_WSOC_COREID_ARM_CR4);
    t_fact("wsoc.coreid.arm_cm3", "R4.cores", walk_ok && arm, cc_ok, "%x", arm ? arm->id : 0);
    t_fact("wsoc.arm.base", "R4.cores", walk_ok && arm && arm->base == DF_WSOC_ARM_BASE, cc_ok, "%x",
           arm ? arm->base : 0);
    t_fact("wsoc.arm.wrapper", "R4.cores", walk_ok && arm && arm->wrap == DF_WSOC_ARM_WRAP, cc_ok, "%x",
           arm ? arm->wrap : 0);
    t_fact("wsoc.coreid.socram", "R4.cores", walk_ok && sr, cc_ok, "%x", sr ? sr->id : 0);
    t_fact("wsoc.socram.base", "R4.cores", walk_ok && sr && sr->base == DF_WSOC_SOCRAM_BASE, cc_ok, "%x",
           sr ? sr->base : 0);
    t_fact("wsoc.socram.wrapper", "R4.cores", walk_ok && sr && sr->wrap == DF_WSOC_SOCRAM_WRAP, cc_ok, "%x",
           sr ? sr->wrap : 0);
    t_fact("wsoc.coreid.sdio", "R4.cores", walk_ok && sd, cc_ok, "%x", sd ? sd->id : 0);
    t_fact("wsoc.sdio_core.base", "R4.cores", walk_ok && sd && sd->base == DF_WSOC_SDIO_CORE_BASE, cc_ok,
           "%x", sd ? sd->base : 0);
    // the fact says CR4 is NOT on this chip: the claim is supported when the walk does not list it
    t_fact("wsoc.coreid.arm_cr4", "R4.cores", walk_ok && !cr4 && arm, cc_ok, "cr4_listed=%d", !!cr4);

    // ---------------------------------------------------------- R4.socram_state
    int st_rd = !m->st_rc[0] && !m->st_rc[1];
    t_result("socram_ioctl_found", (int32_t)m->ioctl0);
    t_result("socram_resetctl_found", (int32_t)m->rst0);
    t_result("socram_up_found", m->up0);
    t_fact("wsoc.wrap.ioctl", "R4.socram_state", st_rd && (m->up1 ? (m->ioctl1 & IOCTL_UPMASK) == DF_WSOC_IOCTL_CLK : 0),
           1, "found=%x,after=%x", m->ioctl0, m->ioctl1);
    t_fact("wsoc.wrap.resetctl", "R4.socram_state", st_rd && m->up1 && !(m->rst1 & DF_WSOC_RESETCTL_RESET), 1,
           "found=%x,after=%x", m->rst0, m->rst1);

    // ---------------------------------------------------------- R4.socram_reset
    int after_ok = !m->st2_rc[0] && !m->st2_rc[1] && m->ioctl1 == DF_WSOC_IOCTL_CLK && m->rst1 == 0;
    if(m->did_reset) {
        int seq_ok = m->set_ok && m->clr_tries <= RST_CLEAR_MAX && after_ok && m->up1;
        for(unsigned i = 0; i < m->n_log; i++)
            seq_ok = seq_ok && m->log[i].rc == 0;
        t_result("socram_reset_clear_tries", m->clr_tries);
        t_fact("wsoc.wrap.reset_seq", "R4.socram_reset", seq_ok, 1, "tries%d_ioctl%x_rst%x", m->clr_tries,
               m->ioctl1, m->rst1);
        t_fact("wsoc.wrap.disable_seq", "R4.socram_reset", m->skip_disable || m->set_ok, 1, "skip%d_polls%d",
               m->skip_disable, m->set_polls);
        t_fact("wsoc.wrap.core_up", "R4.socram_reset", !m->up0 && m->up1, 1, "before%d_after%d", m->up0, m->up1);
        // Each bit-mask fact records the bit's own value and the read-backs that show the bit doing
        // what the fact says: set while held in reset, cleared (or kept, for CLK) after release.
        // CLK (0x1): read back set both with FGC in reset and alone after release.
        int clk_ok = m->inreset_ok && (m->inreset_ioctl & DF_WSOC_IOCTL_CLK) && after_ok;
        t_fact("wsoc.wrap.ioctl_clk", "R4.socram_reset", clk_ok, 1, "bit=%x,inreset_ioctl=%x,final_ioctl=%x",
               DF_WSOC_IOCTL_CLK, m->inreset_ioctl, m->ioctl1);
        // FGC (0x2): read back set after IOCTL=FGC|CLK in reset, clear after IOCTL=CLK.
        int fgc_ok = m->inreset_ok && m->inreset_ioctl == (DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK) && after_ok &&
                     !(m->ioctl1 & DF_WSOC_IOCTL_FGC);
        t_fact("wsoc.wrap.ioctl_fgc", "R4.socram_reset", fgc_ok, 1, "bit=%x,inreset_ioctl=%x,final_ioctl=%x",
               DF_WSOC_IOCTL_FGC, m->inreset_ioctl, m->ioctl1);
        // RESET (0x1): set while the core failed the up test, cleared by the release writes.
        int rst_ok = m->set_ok && m->inreset_ok && (m->inreset_rst & DF_WSOC_RESETCTL_RESET) && after_ok &&
                     !(m->rst1 & DF_WSOC_RESETCTL_RESET);
        t_fact("wsoc.wrap.resetctl_reset", "R4.socram_reset", rst_ok, 1,
               "bit=%x,found_rst=%x,inreset_rst=%x,final_rst=%x", DF_WSOC_RESETCTL_RESET, m->rst0, m->inreset_rst,
               m->rst1);
    } else {
        // control: the up-path state did not change between the first read and the coreinfo read
        int same = !m->st2_rc[0] && !m->st2_rc[1] && m->ioctl1 == m->ioctl0 && m->rst1 == m->rst0;
        t_note("R4.socram_reset: up path, no wrapper writes; state re-read %s", same ? "unchanged" : "CHANGED");
        t_fact("wsoc.wrap.core_up", "R4.socram_reset", m->up0 && m->up1, same, "ioctl%x_rst%x", m->ioctl1, m->rst1);
        t_fact("wsoc.wrap.ioctl_clk", "R4.socram_reset", m->up0 && (m->ioctl0 & DF_WSOC_IOCTL_CLK), same,
               "bit=%x,ioctl=%x", DF_WSOC_IOCTL_CLK, m->ioctl0);
        t_fact("wsoc.wrap.ioctl_fgc", "R4.socram_reset", m->up0 && !(m->ioctl0 & DF_WSOC_IOCTL_FGC), same,
               "bit=%x,ioctl=%x", DF_WSOC_IOCTL_FGC, m->ioctl0);
        t_fact("wsoc.wrap.resetctl_reset", "R4.socram_reset", m->up0 && !(m->rst0 & DF_WSOC_RESETCTL_RESET),
               same, "bit=%x,rst=%x", DF_WSOC_RESETCTL_RESET, m->rst0);
        t_note("wsoc.wrap.reset_seq / disable_seq: no verdict, the core was already up");
    }

    // ---------------------------------------------------------- R4.banks
    int bk_ok = m->up1 && m->ci_rc == 0 && m->sr_rev >= 0 && m->size_ok_reads && m->nb > 0;
    int bit6_clear = 1, idx_ok = 1, idx_ctl = 0;
    if(m->branch)
        for(unsigned i = 0; i < m->nb && i < MAX_BANKS; i++) {
            uint32_t bx = (DF_WSOC_SOCRAM_MEMTYPE_RAM << DF_WSOC_BANKIDX_MEMTYPE_SHIFT) | i;
            bit6_clear = bit6_clear && !(m->bankinfo[i] & BANKINFO_BIT6);
            idx_ok = idx_ok && m->bankidx_rd[i] == bx;
            if(bx != 0 && m->bankidx_rd[i] == bx)
                idx_ctl = 1;            // a non-zero index read back: the register follows writes
        }
    t_result("socram_rev", m->sr_rev);
    t_result("socram_coreinfo", (int32_t)m->coreinfo);
    t_result("socram_banks", m->nb);
    t_fact("wsoc.socram.coreinfo", "R4.banks", bk_ok, 1, "%x", m->coreinfo);
    t_fact("wsoc.socram.coreinfo_nb_mask", "R4.banks", bk_ok && m->ramsize == DF_WSOC_RAM_SIZE_DOC, 1,
           "nb%d", m->nb);
    if(m->branch) {
        t_fact("wsoc.socram.bankidx", "R4.banks", bk_ok && idx_ok, idx_ctl, "nb%d_ok%d", m->nb, idx_ok);
        t_fact("wsoc.socram.bankinfo", "R4.banks", bk_ok && m->ramsize == DF_WSOC_RAM_SIZE_DOC, 1, "%x",
               m->bankinfo[0]);
        // bit 6 clear: both masks give this total; the value 0x7F is consistent but not singled out
        t_fact("wsoc.socram.bankinfo_size_mask", "R4.banks", bk_ok && bit6_clear && m->ramsize == DF_WSOC_RAM_SIZE_DOC,
               1, "bit6clear%d", bit6_clear);
        t_fact("wsoc.socram.bank_unit", "R4.banks", bk_ok && m->ramsize == DF_WSOC_RAM_SIZE_DOC, 1, "%d",
               DF_WSOC_BANKINFO_SZBASE);
        t_fact("wsdio.backplane.rw32", "R4.banks", bk_ok && idx_ok, idx_ctl, "bankidx_rb_ok%d", idx_ok);
    }

    // ---------------------------------------------------------- R4.ram_size
    t_note("RAM base %x size %x", DF_WSOC_RAM_BASE, m->ramsize);
    t_result("ram_size", (int32_t)m->ramsize);
    t_result("ram_size_pass1", (int32_t)b->mm.ramsize);
    t_fact("wsoc.socram.ramsize_calc", "R4.ram_size", bk_ok && m->ramsize == DF_WSOC_RAM_SIZE_DOC, 1,
           "branch%d_%x", m->branch, m->ramsize);
    t_fact("wsoc.ram.size", "R4.ram_size", bk_ok && m->ramsize == DF_WSOC_RAM_SIZE_DOC, 1, "%x", m->ramsize);
    // base 0 holds for SOCRAM (non-CR4) chips; the read-only reads at base and base+size-4 work
    t_fact("wsoc.ram.base", "R4.ram_size", walk_ok && arm && !cr4 && m->ram_rc[0] == 0 && m->ram_rc[1] == 0, 1,
           "%x", DF_WSOC_RAM_BASE);
    t_note("pass1 repeat: %d cores, SOCRAM up as found %d, reset %d, RAM size %x", b->mm.n_cores, b->mm.up0,
           b->mm.did_reset, b->mm.ramsize);

    // ---------------------------------------------------------- R4.summary
    int lost = b->cmd5_low == HOST_SDIO_CTO && b->ident == 0 && b->ioen_pre == 0
            && b->csr_pre_rc == 0 && a->csr_pre_rc == 0 && b->csr_pre == a->csr_pre;
    int same = a->id_rc == 0 && b->id_rc == 0 && b->id == a->id && id_ok(b->id);
    t_note("summary: OCR %x RCA %x; CCCR rev %x sdrev %x caps %x; MANFID %x/%x; BT_ON level %d (fsel %d)",
           a->c.r4_ready & HF_SDIO_R4_OCR_MASK, a->c.rca, a->cccr[DF_CCCR_REV], a->cccr[DF_CCCR_SDREV],
           a->cccr[DF_CCCR_CAPS], a->vendor, a->device, b->bt_level, b->bt_fsel);
    t_note("summary: chipid pass0=%x pass1=%x; after WL_ON low: CMD5 %s, IOEN %x, ChipClockCSR %x (pass0 %x)",
           a->id, b->id, host_sdio_strerror(b->cmd5_low), b->ioen_pre, b->csr_pre, a->csr_pre);
    t_result("chipid_word_pass0", (int32_t)a->id);
    t_result("chipid_word_pass1", (int32_t)b->id);
    t_fact("wsoc.chipid.id_value", "R4.summary", same, lost, "%x->%x", a->id, b->id);
    t_fact("wsoc.chipid.rev_expected", "R4.summary", same, lost, "%d", FIELD(b->id, DF_WSOC_CHIPID_REV_MASK));
    t_fact("wbrd.wl_reg_on.low_resets_wlan", "R4.summary", b->ioen_pre == 0 && b->csr_pre == a->csr_pre && same,
           b->cmd5_low == HOST_SDIO_CTO, "ioen=%x,csr=%x,bt=%d", b->ioen_pre, b->csr_pre, b->bt_level);
    t_fact("zerow.bt_on.gpio", "R4.summary", b->bt_fsel == HW_GPIO_FSEL_OUTPUT, 1, "fsel%d_level%d", b->bt_fsel,
           b->bt_level);
    t_note("wbrd.reg_on.or_gated: no verdict, regulator state is not observable from the host; BT_ON level during off = %d",
           b->bt_level);

out:
    wl_power(0);
    host_sdio_clock_off();
    for(unsigned p = HOST_SDIO_PIN_FIRST; p <= HOST_SDIO_PIN_LAST; p++)
        host_gpio_fsel(p, fsel_entry[p - HOST_SDIO_PIN_FIRST]);
    host_sdio_alt_bank_restore(rel);
    t_note("exit: WL_ON fsel=%d level=%d; BT_ON fsel=%d level=%d", host_gpio_fsel_get(WL_ON_PIN),
           host_gpio_read(WL_ON_PIN), host_gpio_fsel_get(WL_BT_PIN), host_gpio_read(WL_BT_PIN));
    t_end();
}
