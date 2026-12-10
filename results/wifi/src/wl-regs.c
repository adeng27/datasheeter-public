// Fast backplane register access for dumps.  See wl-regs.h.
#include "wl-regs.h"

#define WIN_NONE 0xFFFFFFFFu        // our choice: no window cached (not a window base: low bits set)
#define REG_MAX_BLKS 64             // our choice, as WL_BULK_MAX_BLKS
static uint32_t win = WIN_NONE;

void wl_win_forget(void) { win = WIN_NONE; }

static int win_set(uint32_t addr) {
    uint32_t base = addr & DF_SB_WINDOW_MASK;
    if(base == win)
        return 0;
    int r = wl_set_window(addr, 0);
    win = r ? WIN_NONE : base;
    return r;
}

static int cmd53(int write, uint32_t addr, int incr, void *buf, unsigned len, unsigned nblk) {
    host_sdio_data_diag_t d;
    host_sdio_status_t s = host_sdio_cmd53(write, DF_SDIO_FN1, (addr & DF_SB_OFFSET_MASK) | DF_SB_ACCESS_32BIT,
                                           incr, len, nblk, buf, &d);
    if(s != HOST_SDIO_OK) { win = WIN_NONE; return s; }
    return (d.resp0 & DF_SDIO_R5_ERR_MASK) ? 1 : 0;
}

static int cc_fenced(uint32_t addr) {
    if(addr >= DF_WSOC_CHIPCOMMON_BASE && addr < DF_WSOC_CHIPCOMMON_BASE + WL_BP_CC_FENCE) {
        printk("PROTECT wl-regs write %x: ChipCommon register space (OTP/SROM), refused\n", addr);
        return 1;
    }
    return 0;
}

int wl_rd32c(uint32_t addr, uint32_t *v) {
    int r = win_set(addr);
    if(r) return r;
    uint8_t b[4] = { 0, 0, 0, 0 };
    r = cmd53(0, addr, 1, b, 4, 0);
    *v = b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return r;
}

int wl_wr16c(uint32_t addr, uint16_t v) {
    if(cc_fenced(addr)) return WL_REFUSED;
    int r = win_set(addr);
    if(r) return r;
    uint8_t b[4] = { v & 0xFF, v >> 8, 0, 0 };
    return cmd53(1, addr, 1, b, 2, 0);
}

int wl_wr16b(uint32_t addr, uint16_t v) {
    if(cc_fenced(addr)) return WL_REFUSED;
    int r = win_set(addr);
    if(r) return r;
    r = wl_cmd52_write(DF_SDIO_FN1, addr & DF_SB_OFFSET_MASK, v & 0xFF, 0);
    if(!r)
        r = wl_cmd52_write(DF_SDIO_FN1, (addr + 1) & DF_SB_OFFSET_MASK, v >> 8, 0);
    if(r) win = WIN_NONE;
    return r;
}

int wl_rd16c(uint32_t addr, uint16_t *v) {
    int r = win_set(addr);
    if(r) return r;
    uint8_t b[4] = { 0, 0, 0, 0 };
    r = cmd53(0, addr, 1, b, 2, 0);
    *v = b[0] | (b[1] << 8);
    return r;
}

int wl_rd_fixed(uint32_t addr, void *buf, unsigned len) {
    if((len & 3) || len == 0 || len > DF_SDIO_F1_BLOCK_SIZE)
        return WL_BULK_RANGE;
    int r = win_set(addr);
    if(r) return r;
    return cmd53(0, addr, 0, buf, len, 0);
}

int wl_rd_region(uint32_t addr, void *buf, unsigned len) {
    if((addr & 3) || (len & 3))
        return WL_BULK_RANGE;
    uint8_t *p = buf;
    while(len) {
        unsigned n = DF_SB_WINDOW_SIZE - (addr & DF_SB_OFFSET_MASK);
        if(n > len) n = len;
        int r = win_set(addr);
        if(r) return r;
        while(n) {
            unsigned nblk = n / DF_SDIO_F1_BLOCK_SIZE, bytes;
            if(nblk > REG_MAX_BLKS) nblk = REG_MAX_BLKS;
            if(nblk) {
                bytes = nblk * DF_SDIO_F1_BLOCK_SIZE;
                r = cmd53(0, addr, 1, p, DF_SDIO_F1_BLOCK_SIZE, nblk);
            } else {
                bytes = n;
                r = cmd53(0, addr, 1, p, bytes, 0);
            }
            if(r) return r;
            addr += bytes; p += bytes; n -= bytes; len -= bytes;
        }
    }
    return 0;
}

int wl_wr32c(uint32_t addr, uint32_t v) {
    if(cc_fenced(addr)) return WL_REFUSED;
    int r = win_set(addr);
    if(r) return r;
    uint8_t b[4] = { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, v >> 24 };
    return cmd53(1, addr, 1, b, 4, 0);
}

static int cc_raw_write(uint32_t off, uint32_t v) {       // callers check off against their allow-list first
    uint32_t addr = DF_WSOC_CHIPCOMMON_BASE + off;
    int r = win_set(addr);
    if(r) return r;
    uint8_t b[4] = { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, v >> 24 };
    return cmd53(1, addr, 1, b, 4, 0);
}

int wl_pmu_write32(uint32_t off, uint32_t v) {
    if(off != DF_WSOC_PMU_MIN_RES_MASK && off != DF_WSOC_PMU_MAX_RES_MASK) {
        printk("PROTECT wl_pmu_write32 %x: not a PMU resource mask, refused\n", off);
        return WL_REFUSED;
    }
    return cc_raw_write(off, v);
}

int wl_pmu_ind_read(uint32_t addr_off, unsigned idx, uint32_t *v) {
    *v = 0xEEEEEEEEu;
    if(addr_off != DF_WSOC_PMU_CHIPCONTROL_ADDR && addr_off != DF_WSOC_PMU_REGCONTROL_ADDR
       && addr_off != DF_WSOC_PMU_PLLCONTROL_ADDR) {
        printk("PROTECT wl_pmu_ind_read %x: not a PMU indirect index register, refused\n", addr_off);
        return WL_REFUSED;
    }
    int r = cc_raw_write(addr_off, idx);
    if(r) return r;
    uint32_t rb = 0xEEEEEEEEu;
    r = wl_rd32c(DF_WSOC_CHIPCOMMON_BASE + addr_off, &rb);
    if(!r && rb != idx) r = WL_PMU_IDX_MISMATCH;
    if(!r) r = wl_rd32c(DF_WSOC_CHIPCOMMON_BASE + addr_off + 4, v);
    return r;
}

int wl_pmu_pll_write(unsigned idx, uint32_t v) {
    int r = cc_raw_write(DF_WSOC_PMU_PLLCONTROL_ADDR, idx);
    if(!r) r = cc_raw_write(DF_WSOC_PMU_PLLCONTROL_DATA, v);
    return r;
}

int wl_pmu_ctl_write(uint32_t v) { return cc_raw_write(DF_WSOC_CC_PMUCONTROL, v); }
