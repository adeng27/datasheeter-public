#ifndef __WL_REGS_H__
#define __WL_REGS_H__
// Fast backplane register access for register dumps (R9-R11): a cached F1 window, 16-bit writes for
// the D11 indirect address registers, fixed-address bursts (object-memory data port), and read-only
// bulk reads at any backplane address (ROM).  Facts: wlan-sdio.toml (wsdio.window.*, wsdio.backplane.*),
// wlan-d11.toml.  Nothing here writes ChipCommon (whole core fenced, as wl_bp_write32).
#include "wl-sdio.h"

// The window cache is only valid while nothing else sets the window: call wl_win_forget() after any
// wl_bp_read32/wl_bp_write32/wl_set_window/wl_bp_bulk/wl_core_* call or a power cycle.
void wl_win_forget(void);
// 32-bit read through the cached window.  Return codes as wl_bp_read32.
int  wl_rd32c(uint32_t addr, uint32_t *v);
// 16-bit write (2-byte F1 CMD53, byte mode, at (addr & SB_OFFSET_MASK) | SB_ACCESS_32BIT) through the
// cached window.  addr must be even.  Refuses ChipCommon (PROTECT, WL_REFUSED).
int  wl_wr16c(uint32_t addr, uint16_t v);
// 16-bit write as two CMD52 byte writes (addr, addr+1) with no 32-bit flag (8-bit backplane cycles).
int  wl_wr16b(uint32_t addr, uint16_t v);
// 16-bit read (2-byte F1 CMD53 with SB_ACCESS_32BIT).
int  wl_rd16c(uint32_t addr, uint16_t *v);
// len bytes (multiple of 4, <= DF_SDIO_F1_BLOCK_SIZE) read from one fixed address (CMD53 OP code 0):
// for a data port such as D11 objdata with auto-increment.
int  wl_rd_fixed(uint32_t addr, void *buf, unsigned len);
// Read-only bulk read of [addr, addr+len) anywhere on the backplane (multiples of 4), split at window
// boundaries; block mode with DF_SDIO_F1_BLOCK_SIZE blocks plus a byte-mode tail.
int  wl_rd_region(uint32_t addr, void *buf, unsigned len);

// 32-bit write (4-byte F1 CMD53, byte mode) through the cached window.  Refuses ChipCommon (PROTECT).
int  wl_wr32c(uint32_t addr, uint32_t v);
// PMU resource-mask write (R10): the only ChipCommon words this driver writes are min_res_mask and
// max_res_mask (wsoc.pmu.min_res_mask / max_res_mask, PMU at ChipCommon 0x600); any other offset is
// refused (PROTECT, WL_REFUSED).  Neither is an OTP/SROM register (wsoc.otp.policy).
int  wl_pmu_write32(uint32_t off, uint32_t v);
// PMU indirect banks (R14, wsoc.pmu.*_addr/_data): read word idx of chipcontrol, regcontrol or pllcontrol by writing
// idx to the bank's index register (addr_off = DF_WSOC_PMU_{CHIP,REG,PLL}CONTROL_ADDR; the index is read back) and
// reading the data register after it.  Index registers only select a word; none is OTP/SROM (sbchipc.h, hndpmu.c).
#define WL_PMU_IDX_MISMATCH (-301)
int  wl_pmu_ind_read(uint32_t addr_off, unsigned idx, uint32_t *v);
// Writes pllcontrol word idx (BBPLL dividers, wsoc.pmu.pll_init_sequence).  No chipcontrol or regcontrol (regulator
// voltage) write exists in this driver.
int  wl_pmu_pll_write(unsigned idx, uint32_t v);
// Writes pmucontrol (ChipCommon 0x600: XtalFreq, ILP divisor, PLLCTL_UPD; wsoc.pmu.pmucontrol_*).  Not OTP/SROM.
int  wl_pmu_ctl_write(uint32_t v);
#endif
