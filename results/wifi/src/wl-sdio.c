// WLAN chip power enable and SDIO card identification.  See wl-sdio.h.
#include "wl-sdio.h"

#define READY_TRIES     100     // emmc.sdio.cmd5_probe_then_set: up to 100x ...
#define READY_PERIOD_MS 10      // ... 10 ms apart

static inline uint32_t t_since_us(uint32_t t0) { return timer_get_usec() - t0; }

void wl_power(int on) {
    unsigned lvl = on ? DF_WBRD_WL_REG_ON_ON_LEVEL : !DF_WBRD_WL_REG_ON_ON_LEVEL;
    host_gpio_write(WL_ON_PIN, lvl);
    host_gpio_fsel(WL_ON_PIN, HW_GPIO_FSEL_OUTPUT);
    host_gpio_write(WL_ON_PIN, lvl);
}

int wl_powered(void) {
    return host_gpio_fsel_get(WL_ON_PIN) == HW_GPIO_FSEL_OUTPUT
        && host_gpio_read(WL_ON_PIN) == DF_WBRD_WL_REG_ON_ON_LEVEL;
}

host_sdio_status_t wl_cmd(unsigned idx, uint32_t arg, uint32_t flags,
                          host_sdio_cmd_diag_t *d) {
    host_sdio_cmd_diag_t tmp;
    if(!d)
        d = &tmp;
    host_sdio_status_t s = host_sdio_cmd(idx, arg, flags, d);
    if(s != HOST_SDIO_OK)
        host_sdio_recover();
    return s;
}

int wl_card_ident(wl_card_t *c) {
    host_sdio_cmd_diag_t d;
    host_sdio_status_t s;
    c->step = 0;
    c->ready_tries = 0;
    c->ready_us = 0;
    c->r4_first = c->r4_ready = c->r6 = c->rca = c->r1_select = 0;

    wl_cmd(HF_SDIO_CMD0_GO_IDLE, 0, HF_EMMC_RSP_NONE, &d);
    if((s = wl_cmd(DF_SDIO_CMD5, 0, WL_RSP_R4, &d)) != HOST_SDIO_OK) {
        c->step = 1; c->err = s; return c->step;
    }
    c->r4_first = d.resp[0];
    c->t_first = timer_get_usec();

    uint32_t t0 = timer_get_usec();
    while(1) {
        c->ready_tries++;
        s = wl_cmd(DF_SDIO_CMD5, DF_SDIO_CMD5_OCR_ARG, WL_RSP_R4, &d);
        if(s == HOST_SDIO_OK && (d.resp[0] & DF_SDIO_R4_READY)) {
            c->r4_ready = d.resp[0];
            c->t_ready = timer_get_usec();
            c->ready_us = c->t_ready - t0;
            break;
        }
        if(c->ready_tries >= READY_TRIES) {
            c->r4_ready = d.resp[0];
            c->step = 2; c->err = s; return c->step;
        }
        delay_ms(READY_PERIOD_MS);
    }

    if((s = wl_cmd(HF_SDIO_CMD3_SEND_RCA, 0, WL_RSP_R6, &d)) != HOST_SDIO_OK) {
        c->step = 3; c->err = s; return c->step;
    }
    c->r6 = d.resp[0];
    c->rca = c->r6 >> DF_SDIO_RCA_SHIFT;

    if((s = wl_cmd(HF_SDIO_CMD7_SELECT, c->rca << DF_SDIO_RCA_SHIFT, WL_RSP_R1B, &d)) != HOST_SDIO_OK) {
        c->step = 4; c->err = s; return c->step;
    }
    c->r1_select = d.resp[0];
    c->err = HOST_SDIO_OK;
    return 0;
}

int wl_cmd52_read(unsigned fn, uint32_t addr, uint8_t *v, uint32_t *r5) {
    host_sdio_cmd_diag_t d;
    uint32_t arg = ((uint32_t)fn << DF_SDIO_ARG_FN_SHIFT)
                 | ((addr & DF_SDIO_ARG_ADDR_MASK) << DF_SDIO_ARG_ADDR_SHIFT);   // R/W = 0: read
    host_sdio_status_t s = wl_cmd(DF_SDIO_CMD52, arg, WL_RSP_R5, &d);
    if(r5)
        *r5 = d.resp[0];
    if(s != HOST_SDIO_OK)
        return s;
    *v = d.resp[0] & DF_SDIO_R5_DATA_MASK;
    return (d.resp[0] & DF_SDIO_R5_ERR_MASK) ? 1 : 0;
}

int wl_read_ptr24(uint32_t addr, uint32_t *ptr) {
    uint32_t p = 0;
    for(unsigned i = 0; i < 3; i++) {
        uint8_t b;
        int r = wl_cmd52_read(DF_SDIO_FN0, addr + i, &b, 0);
        if(r)
            return r;
        p |= (uint32_t)b << (8 * i);
    }
    *ptr = p;
    return 0;
}

// every CIS read (code, link, body) must stay in the SDIO CIS area
// (wsdio.cis.area / wsdio.cis.area_end); refused before any command is sent
static int cis_rd(uint32_t a, uint8_t *v) {
    if(a < DF_SDIO_CIS_AREA_START || a >= DF_SDIO_CIS_AREA_END)
        return WL_CIS_OUT_OF_AREA;
    int r = wl_cmd52_read(DF_SDIO_FN0, a, v, 0);
    return r == 1 ? WL_CIS_R5_FLAGS : r;
}

int wl_cis_next(uint32_t *ptr, wl_tuple_t *t) {
    int r;
    t->addr = *ptr;
    t->link = 0;
    if((r = cis_rd((*ptr)++, &t->code)))
        return r;
    if(t->code == DF_CISTPL_END)
        return 0;
    if(t->code == DF_CISTPL_NULL)          // no link byte, no body
        return 1;
    if((r = cis_rd((*ptr)++, &t->link)))
        return r;
    if(t->link == DF_CIS_LINK_END)
        return 0;
    for(unsigned i = 0; i < t->link; i++)
        if((r = cis_rd((*ptr)++, &t->body[i])))
            return r;
    return 1;
}

int wl_cmd52_write(unsigned fn, uint32_t addr, uint8_t val, uint8_t *rb) {
    if(fn == DF_SDIO_FN1 && addr >= DF_F1_SPROM_FIRST && addr < DF_F1_SBADDR_LOW) {
        printk("PROTECT wl_cmd52_write F1 %x: SPROM/reserved range, refused\n", addr);
        return WL_REFUSED;
    }
    host_sdio_cmd_diag_t d;
    uint32_t arg = (1u << DF_SDIO_ARG_RW_SHIFT) | (1u << DF_SDIO_ARG_RAW_SHIFT)
                 | ((uint32_t)fn << DF_SDIO_ARG_FN_SHIFT)
                 | ((addr & DF_SDIO_ARG_ADDR_MASK) << DF_SDIO_ARG_ADDR_SHIFT) | val;
    host_sdio_status_t s = wl_cmd(DF_SDIO_CMD52, arg, WL_RSP_R5, &d);
    if(s != HOST_SDIO_OK)
        return s;
    if(rb)
        *rb = d.resp[0] & DF_SDIO_R5_DATA_MASK;
    return (d.resp[0] & DF_SDIO_R5_ERR_MASK) ? 1 : 0;
}

int wl_set_window(uint32_t addr, uint8_t rb[3]) {
    static const uint32_t reg[3] = { DF_F1_SBADDR_LOW, DF_F1_SBADDR_MID, DF_F1_SBADDR_HIGH };
    uint32_t base = addr & DF_SB_WINDOW_MASK;
    for(unsigned i = 0; i < 3; i++) {
        uint8_t b = 0;
        int r = wl_cmd52_write(DF_SDIO_FN1, reg[i], (base >> (8 * (i + 1))) & 0xFF, &b);
        if(rb)
            rb[i] = b;
        if(r)
            return r;
    }
    return 0;
}

int wl_bp_read32(uint32_t addr, uint32_t *v, host_sdio_data_diag_t *d) {
    host_sdio_data_diag_t tmp;
    if(!d)
        d = &tmp;
    int r = wl_set_window(addr, 0);
    if(r)
        return r;
    uint8_t b[4] = { 0, 0, 0, 0 };
    host_sdio_status_t s = host_sdio_cmd53(0, DF_SDIO_FN1,
                                           (addr & DF_SB_OFFSET_MASK) | DF_SB_ACCESS_32BIT, 1,
                                           sizeof b, 0, b, d);
    if(s != HOST_SDIO_OK)
        return s;
    *v = b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return (d->resp0 & DF_SDIO_R5_ERR_MASK) ? 1 : 0;
}

int wl_bp_write32(uint32_t addr, uint32_t v, host_sdio_data_diag_t *d) {
    if(addr >= DF_WSOC_CHIPCOMMON_BASE && addr < DF_WSOC_CHIPCOMMON_BASE + WL_BP_CC_FENCE) {
        printk("PROTECT wl_bp_write32 %x: ChipCommon register space (OTP/SROM), refused\n", addr);
        return WL_REFUSED;
    }
    host_sdio_data_diag_t tmp;
    if(!d)
        d = &tmp;
    int r = wl_set_window(addr, 0);
    if(r)
        return r;
    uint8_t b[4] = { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, v >> 24 };
    host_sdio_status_t s = host_sdio_cmd53(1, DF_SDIO_FN1,
                                           (addr & DF_SB_OFFSET_MASK) | DF_SB_ACCESS_32BIT, 1,
                                           sizeof b, 0, b, d);
    if(s != HOST_SDIO_OK)
        return s;
    return (d->resp0 & DF_SDIO_R5_ERR_MASK) ? 1 : 0;
}

// ---------------------------------------------------------------- bring-up
#define BU_IORDY_TIMEOUT_US 1000000  // our choice, as R3/R4
#define BU_ALP_TIMEOUT_US   1000000  // our choice, as R3/R4 (brcmfmac PMU_MAX_TRANSITION_DLY)
#define BU_FBR1_BLKSIZE     (DF_SDIO_FN1 * DF_SDIO_FBR_STRIDE + DF_SDIO_FBR_BLKSIZE)
#define BU_ALP_REQ          (DF_CLKCSR_HW_CLKREQ_OFF | DF_CLKCSR_ALP_AVAIL_REQ)    // 0x28
#define BU_ALP_FORCE        (DF_CLKCSR_HW_CLKREQ_OFF | DF_CLKCSR_FORCE_ALP)        // 0x21

int wl_bringup(unsigned off_ms, wl_bringup_t *b) {
    b->step = WL_BU_OK;
    b->iordy_us = b->alp_us = -1;
    b->force_rc = -999;
    wl_power(0);
    uint32_t t0 = timer_get_usec();
    while(t_since_us(t0) < off_ms * 1000u)
        ;
    wl_power(1);
    b->low_us = t_since_us(t0);
    t0 = timer_get_usec();
    while(t_since_us(t0) < DF_WBRD_POWER_UP_SDIO_WAIT_MS * 1000u)
        ;
    if(wl_card_ident(&b->c))
        return b->step = WL_BU_IDENT;

    b->blk_rc[0] = wl_cmd52_write(DF_SDIO_FN0, BU_FBR1_BLKSIZE, DF_SDIO_F1_BLOCK_SIZE & 0xFF, 0);
    b->blk_rc[1] = wl_cmd52_write(DF_SDIO_FN0, BU_FBR1_BLKSIZE + 1, DF_SDIO_F1_BLOCK_SIZE >> 8, 0);
    b->blk_rd[0] = b->blk_rd[1] = 0xEE;
    wl_cmd52_read(DF_SDIO_FN0, BU_FBR1_BLKSIZE, &b->blk_rd[0], 0);
    wl_cmd52_read(DF_SDIO_FN0, BU_FBR1_BLKSIZE + 1, &b->blk_rd[1], 0);
    if(b->blk_rc[0] || b->blk_rc[1]
       || (b->blk_rd[0] | (b->blk_rd[1] << 8)) != DF_SDIO_F1_BLOCK_SIZE)
        return b->step = WL_BU_F1;
    b->ioen_pre = 0xEE;
    wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IOEN, &b->ioen_pre, 0);
    b->ioen_rc = wl_cmd52_write(DF_SDIO_FN0, DF_CCCR_IOEN, b->ioen_pre | DF_CCCR_FUNC1_BIT, &b->ioen_rb);
    if(b->ioen_rc)
        return b->step = WL_BU_F1;
    t0 = timer_get_usec();
    while(1) {
        uint8_t v = 0;
        int r = wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IORDY, &v, 0);
        uint32_t dt = t_since_us(t0);
        b->iordy = v;
        if(r == 0 && (v & DF_CCCR_FUNC1_BIT)) { b->iordy_us = dt; break; }
        if(dt > BU_IORDY_TIMEOUT_US)
            return b->step = WL_BU_IORDY;
    }
    wl_set_window(DF_WSOC_CHIPCOMMON_BASE, 0);
    b->csr_pre = 0xEE;
    wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &b->csr_pre, 0);
    b->req_rc = wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, BU_ALP_REQ, &b->csr_rb);
    b->csr_avail = b->csr_rb;
    if(b->req_rc == 0 && (b->csr_rb & DF_CLKCSR_ALP_AVAIL))
        b->alp_us = 0;
    t0 = timer_get_usec();
    while(b->alp_us < 0) {
        uint8_t v = 0;
        int r = wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &v, 0);
        uint32_t dt = t_since_us(t0);
        b->csr_avail = v;
        if(r == 0 && (v & DF_CLKCSR_ALP_AVAIL)) { b->alp_us = dt; break; }
        if(dt > BU_ALP_TIMEOUT_US)
            return b->step = WL_BU_ALP;
    }
    b->force_rc = wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, BU_ALP_FORCE, 0);
    delay_us(DF_ALP_FORCE_DELAY_US);
    b->csr_final = 0xEE;
    wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &b->csr_final, 0);
    b->id_rc = wl_bp_read32(DF_WSOC_CHIPCOMMON_BASE + DF_WSOC_CC_CHIPID_OFF, &b->id, 0);
    if(b->id_rc)
        return b->step = WL_BU_CHIPID;
    return 0;
}

// ---------------------------------------------------------------- core wrappers
#define CW_SET_POLLS    30      // Linux SPINWAIT(RESET_CTL != 1, 300) with ~10 us per read: our bound
#define CW_SET_DELAY_US 10      // Linux usleep(10) after RESET_CTL = 1
#define CW_CLR_MAX      50      // Linux: RESET_CTL = 0 up to 50 tries
#define CW_CLR_US       50      // Linux usleep_range(40, 60)

int wl_core_state(uint32_t wrap, uint32_t *ioctl, uint32_t *rst) {
    *ioctl = *rst = 0xEEEEEEEE;
    int r = wl_bp_read32(wrap + DF_WSOC_WRAP_IOCTL, ioctl, 0);
    int r2 = wl_bp_read32(wrap + DF_WSOC_WRAP_RESETCTL, rst, 0);
    return r ? r : r2;
}

int wl_core_is_up(uint32_t ioctl, uint32_t rst) {
    return (ioctl & (DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK)) == DF_WSOC_IOCTL_CLK
        && !(rst & DF_WSOC_RESETCTL_RESET);
}

static int cw_write(wl_core_log_t *l, const char *what, unsigned off, uint32_t v) {
    wl_wlog_t e = { what, l->wrap + off, v, 0, 0, 0 };
    e.rc = wl_bp_write32(l->wrap + off, v, 0);
    wl_core_state(l->wrap, &e.ioctl, &e.rst);
    if(l->n < WL_WLOG_MAX)
        l->e[l->n++] = e;
    return e.rc;
}

void wl_core_disable(uint32_t wrap, uint32_t prereset, uint32_t reset, wl_core_log_t *l) {
    uint32_t v = 0;
    l->wrap = wrap;
    l->skipped = wl_bp_read32(wrap + DF_WSOC_WRAP_RESETCTL, &v, 0) == 0 && (v & DF_WSOC_RESETCTL_RESET);
    l->set_ok = l->skipped;
    l->set_polls = 0;
    if(!l->skipped) {
        cw_write(l, "disable IOCTL=pre|FGC|CLK", DF_WSOC_WRAP_IOCTL,
                 prereset | DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK);
        cw_write(l, "disable RESET_CTL=1", DF_WSOC_WRAP_RESETCTL, DF_WSOC_RESETCTL_RESET);
        delay_us(CW_SET_DELAY_US);
        for(l->set_polls = 1; l->set_polls <= CW_SET_POLLS; l->set_polls++)
            if(wl_bp_read32(wrap + DF_WSOC_WRAP_RESETCTL, &v, 0) == 0 && v == DF_WSOC_RESETCTL_RESET) {
                l->set_ok = 1;
                break;
            }
    }
    cw_write(l, "in-reset IOCTL=reset|FGC|CLK", DF_WSOC_WRAP_IOCTL,
             reset | DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK);
}

void wl_core_reset(uint32_t wrap, uint32_t prereset, uint32_t reset, uint32_t postreset,
                   wl_core_log_t *l) {
    uint32_t v = 0;
    wl_core_disable(wrap, prereset, reset, l);
    l->clr_tries = 0;
    l->clr_ok = 0;
    while(1) {
        if(wl_bp_read32(wrap + DF_WSOC_WRAP_RESETCTL, &v, 0) == 0 && !(v & DF_WSOC_RESETCTL_RESET)) {
            l->clr_ok = 1;
            break;
        }
        if(l->clr_tries >= CW_CLR_MAX)
            break;
        cw_write(l, "release RESET_CTL=0", DF_WSOC_WRAP_RESETCTL, 0);
        l->clr_tries++;
        delay_us(CW_CLR_US);
    }
    cw_write(l, "post IOCTL=post|CLK", DF_WSOC_WRAP_IOCTL, postreset | DF_WSOC_IOCTL_CLK);
}

// ---------------------------------------------------------------- bulk RAM access
int wl_bp_bulk(int write, uint32_t addr, void *buf, unsigned len, wl_bulk_t *st) {
    wl_bulk_t tmp;
    if(!st)
        st = &tmp;
    st->windows = st->cmds = st->blocks = st->tail_bytes = 0;
    st->err_addr = 0;
    if((addr & 3) || (len & 3) || addr < DF_WSOC_RAM_BASE
       || len > DF_WSOC_RAM_SIZE_DOC || addr - DF_WSOC_RAM_BASE > DF_WSOC_RAM_SIZE_DOC - len)
        return WL_BULK_RANGE;
    uint8_t *p = buf;
    while(len) {
        uint32_t off = addr & DF_SB_OFFSET_MASK;
        unsigned n = DF_SB_WINDOW_SIZE - off;       // to the next window boundary
        if(n > len)
            n = len;
        int r = wl_set_window(addr, 0);
        if(r) { st->err_addr = addr; return r; }
        st->windows++;
        while(n) {
            unsigned nblk = n / DF_SDIO_F1_BLOCK_SIZE, bytes;
            if(nblk > WL_BULK_MAX_BLKS)
                nblk = WL_BULK_MAX_BLKS;
            host_sdio_status_t s;
            uint32_t a = (addr & DF_SB_OFFSET_MASK) | DF_SB_ACCESS_32BIT;
            if(nblk) {
                bytes = nblk * DF_SDIO_F1_BLOCK_SIZE;
                s = host_sdio_cmd53(write, DF_SDIO_FN1, a, 1, DF_SDIO_F1_BLOCK_SIZE, nblk, p, &st->d);
                st->blocks += nblk;
            } else {
                bytes = n;                          // < one block, a multiple of 4
                s = host_sdio_cmd53(write, DF_SDIO_FN1, a, 1, bytes, 0, p, &st->d);
                st->tail_bytes += bytes;
            }
            st->cmds++;
            if(s != HOST_SDIO_OK) { st->err_addr = addr; return s; }
            if(st->d.resp0 & DF_SDIO_R5_ERR_MASK) { st->err_addr = addr; return 1; }
            addr += bytes; p += bytes; n -= bytes; len -= bytes;
        }
    }
    return 0;
}
