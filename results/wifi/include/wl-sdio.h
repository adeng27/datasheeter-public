#ifndef __WL_SDIO_H__
#define __WL_SDIO_H__
// WLAN chip on the Zero W: power enable and SDIO card identification
// (CMD0 / CMD5 / CMD3 / CMD7) over the host SDIO driver (host-sdio.h).
// Facts: device/facts/wlan-board.toml (wbrd.*), wlan-sdio.toml (wsdio.*).
#include "host.h"
#include "host-hw.h"
#include "host-sdio.h"
#include "device-facts.h"

#define WL_ON_PIN   HF_ZEROW_WL_ON_GPIO     // zerow.wl_on.gpio
#define WL_BT_PIN   HF_ZEROW_BT_ON_GPIO     // zerow.bt_on.gpio: read only, never driven

// response flags per command (R4 carries no valid CRC or index: wsdio.cmd5.*)
#define WL_RSP_R4   HF_EMMC_RSP_48
#define WL_RSP_R5   (HF_EMMC_RSP_48 | HF_EMMC_CMD_CRCCHK_EN | HF_EMMC_CMD_IXCHK_EN)
#define WL_RSP_R6   (HF_EMMC_RSP_48 | HF_EMMC_CMD_CRCCHK_EN | HF_EMMC_CMD_IXCHK_EN)
#define WL_RSP_R1B  (HF_EMMC_RSP_48_BUSY | HF_EMMC_CMD_CRCCHK_EN | HF_EMMC_CMD_IXCHK_EN)

// WL_ON (WL_REG_ON) to the on or off level; the level is set before the
// pin is made an output so it never glitches.
void wl_power(int on);
// 1 if WL_ON is an output driven to the on level.
int  wl_powered(void);

// host_sdio_cmd, then host_sdio_recover on any error so the next command
// can issue.  d may be NULL.
host_sdio_status_t wl_cmd(unsigned idx, uint32_t arg, uint32_t flags,
                          host_sdio_cmd_diag_t *d);

typedef struct {
    uint32_t r4_first;      // CMD5(0) response
    uint32_t r4_ready;      // CMD5(window) response with the ready bit
    uint32_t ready_tries;   // CMD5(window) commands sent until ready
    uint32_t ready_us;      // usec from the first CMD5(window) to ready
    uint32_t t_first;       // timer_get_usec() when CMD5(0) answered
    uint32_t t_ready;       // timer_get_usec() when the ready response came
    uint32_t r6;            // CMD3 response
    uint32_t rca;           // r6 >> DF_SDIO_RCA_SHIFT
    uint32_t r1_select;     // CMD7 response
    int      step;          // where it failed: 0 ok, 1 CMD5(0), 2 ready, 3 CMD3, 4 CMD7
    host_sdio_status_t err; // the failing command's status
} wl_card_t;

// The card must be powered and the host at the identification clock.
// CMD0, CMD5(0), CMD5(DF_SDIO_CMD5_OCR_ARG) until ready (emmc.sdio.
// cmd5_probe_then_set: up to 100 tries 10 ms apart), CMD3, CMD7(RCA).
// 0 on success, else c->step.
int  wl_card_ident(wl_card_t *c);

// ---------------------------------------------------------------- CMD52 and the CIS
// CMD52 read of one byte at <addr> (17 bits) of function <fn>.  *v gets
// R5 bits 7:0, *r5 (may be NULL) the raw response.  0 if the command
// completed and no R5 error flag (DF_SDIO_R5_ERR_MASK) is set; 1 if the
// command completed with an error flag; else the host_sdio_status_t (<0).
int  wl_cmd52_read(unsigned fn, uint32_t addr, uint8_t *v, uint32_t *r5);
// three CMD52 reads of a little-endian 24-bit pointer at <addr> in F0
// (CCCR 0x09 or FBR n*0x100+0x09).  0 or the first wl_cmd52_read error.
int  wl_read_ptr24(uint32_t addr, uint32_t *ptr);

#define WL_TUPLE_MAX 255    // TPL_LINK is one byte (sdio-simplified-spec-v2 L2586)
typedef struct {
    uint32_t addr;          // where TPL_CODE was
    uint8_t  code;
    uint8_t  link;          // body length (0 for CISTPL_NULL)
    uint8_t  body[WL_TUPLE_MAX];
} wl_tuple_t;
// Read the tuple at *ptr (F0 space) and advance *ptr past it.  1 = a tuple
// in *t (CISTPL_NULL included, link 0); 0 = end of chain (code CISTPL_END,
// or link CIS_LINK_END: t->code/link say which); <0 = a read failed
// (the wl_cmd52_read code, negated if it was 1: -100), or -101 if the
// next read would address F0 outside the CIS area 0x1000-0x17FFF
// (wsdio.cis.area, wsdio.cis.area_end): no command is sent then.
// No tuple count limit: the address window bounds the walk
// (q.wsdio.cis_walk_bound).  Each CMD52 has the host's per-command
// timeout (HF_EMMC_CMD_TIMEOUT_MS <= wsdio.cmd52.access_timeout).
int  wl_cis_next(uint32_t *ptr, wl_tuple_t *t);
#define WL_CIS_R5_FLAGS     (-100)
#define WL_CIS_OUT_OF_AREA  (-101)
// 1 if <p> is a valid CIS pointer: inside the CIS area
#define WL_CIS_PTR_OK(p) ((p) >= DF_SDIO_CIS_AREA_START && (p) < DF_SDIO_CIS_AREA_END)

// ---------------------------------------------------------------- CMD52 writes, F1, backplane
// CMD52 write of <val> with RAW set: *rb (may be NULL) gets the byte read
// back after the write.  Return codes as wl_cmd52_read.  Refuses (prints
// PROTECT, sends nothing, returns WL_REFUSED) any F1 address from the SPROM
// registers (wsdio.f1.sprom_regs, 0x10000) up to the window register
// (DF_F1_SBADDR_LOW): SROM programming and the disputed 0x10005-0x10006
// (q.wsdio.reg_10005) are never written.
#define WL_REFUSED (-200)
int  wl_cmd52_write(unsigned fn, uint32_t addr, uint8_t val, uint8_t *rb);
// Backplane window (wsdio.window.set_method): three CMD52 writes of
// (addr & SB_WINDOW_MASK) >> 8, >> 16, >> 24 to F1 SBADDR LOW/MID/HIGH.
// rb[3] (may be NULL) gets the RAW read-backs.  0 or the first error.
int  wl_set_window(uint32_t addr, uint8_t rb[3]);
// 32-bit backplane read (wsdio.backplane.rw32): window, then a 4-byte F1
// CMD53 (byte mode, incrementing) at (addr & SB_OFFSET_MASK) | SB_ACCESS_32BIT.
// Little-endian.  The window is set every call (no cache).  d may be NULL.
// 0, a wl_set_window error, or the host_sdio_status_t of the CMD53 (<0);
// 1 if the CMD53 R5 carries an error flag.
int  wl_bp_read32(uint32_t addr, uint32_t *v, host_sdio_data_diag_t *d);

// 32-bit backplane write, the mirror of wl_bp_read32 (CMD53 write, byte mode, 4 bytes,
// little-endian).  Refuses (prints PROTECT, sends nothing, returns WL_REFUSED) any address in
// ChipCommon's register space DF_WSOC_CHIPCOMMON_BASE + 0..WL_BP_CC_FENCE-1, which holds the
// OTP and SROM programming registers (wsoc.otp.policy: 0x14, 0x18, 0x1C, 0x190-0x198) and the
// OTP read window: the whole core is fenced, not just those words.
#define WL_BP_CC_FENCE 0x1000   // our choice: all of ChipCommon's 4 KB register region
int  wl_bp_write32(uint32_t addr, uint32_t v, host_sdio_data_diag_t *d);

// ---------------------------------------------------------------- bring-up (R1-R4 path)
// WL_ON low for off_ms, high, wbrd.power_up.sdio_wait; card ident; FBR1 block size =
// DF_SDIO_F1_BLOCK_SIZE; IOEN |= F1; wait IORDY F1; ChipClockCSR ALP request (0x28), wait
// ALP_AVAIL, force ALP (0x21); chip id word.  The host must be at the identification clock
// (host_sdio_init).  0 on success, else the step that failed (WL_BU_*); b says where.
enum { WL_BU_OK, WL_BU_IDENT, WL_BU_F1, WL_BU_IORDY, WL_BU_ALP, WL_BU_CHIPID };
typedef struct {
    uint32_t  low_us;           // WL_ON low time measured
    wl_card_t c;
    int       blk_rc[2];
    uint8_t   blk_rd[2];        // FBR1 block size read back (LSB, MSB)
    uint8_t   ioen_pre, ioen_rb, iordy;
    int       ioen_rc, iordy_us;
    uint8_t   csr_pre, csr_rb, csr_avail, csr_final;
    int       req_rc, force_rc, alp_us;
    int       id_rc;
    uint32_t  id;               // ChipCommon chip id word
    int       step;
} wl_bringup_t;
int  wl_bringup(unsigned off_ms, wl_bringup_t *b);

// ---------------------------------------------------------------- core wrappers
// Each write's read-backs of IOCTL and RESET_CTL are kept (wl_wlog_t) so a test can print them.
#define WL_WLOG_MAX 64          // our choice
typedef struct { const char *what; uint32_t addr, wr; int rc; uint32_t ioctl, rst; } wl_wlog_t;
typedef struct {
    uint32_t  wrap;             // wrapper base
    wl_wlog_t e[WL_WLOG_MAX];
    unsigned  n;
    int       skipped;          // disable: RESET_CTL bit 0 was already set
    unsigned  set_polls;        // disable: RESET_CTL reads until it read 1
    int       set_ok;           // disable: RESET_CTL read 1 (or was already 1)
    unsigned  clr_tries;        // reset: RESET_CTL = 0 writes
    int       clr_ok;           // reset: RESET_CTL bit 0 read 0 afterwards
} wl_core_log_t;
// IOCTL and RESET_CTL of the wrapper at <wrap>.  0 or the first wl_bp_read32 error.
int  wl_core_state(uint32_t wrap, uint32_t *ioctl, uint32_t *rst);
// wsoc.wrap.core_up: IOCTL & (FGC|CLK) == CLK and RESET_CTL bit 0 clear.
int  wl_core_is_up(uint32_t ioctl, uint32_t rst);
// wsoc.wrap.disable_seq (Linux ai_coredisable): if RESET_CTL bit 0 is set skip to the last
// step; else IOCTL = pre|FGC|CLK, RESET_CTL = 1, poll it for 1; then IOCTL = reset|FGC|CLK.
void wl_core_disable(uint32_t wrap, uint32_t prereset, uint32_t reset, wl_core_log_t *l);
// wsoc.wrap.reset_seq (Linux ai_resetcore): disable, RESET_CTL = 0 until bit 0 reads 0
// (up to 50 tries 50 us apart), IOCTL = post|CLK.
void wl_core_reset(uint32_t wrap, uint32_t prereset, uint32_t reset, uint32_t postreset,
                   wl_core_log_t *l);

// ---------------------------------------------------------------- bulk RAM access
// wsdio.backplane.bulk: [addr, addr+len) of chip RAM (DF_WSOC_RAM_BASE .. + DF_WSOC_RAM_SIZE_DOC)
// split at every DF_SB_WINDOW_SIZE boundary; per chunk the window is set, then F1 CMD53s at
// (addr & SB_OFFSET_MASK) | SB_ACCESS_32BIT, incrementing: block mode with DF_SDIO_F1_BLOCK_SIZE
// blocks (at most WL_BULK_MAX_BLKS per command), then one byte-mode CMD53 for a tail shorter than
// a block.  addr and len must be multiples of 4 and the range inside RAM, else WL_BULK_RANGE and
// nothing is sent.  FBR1's block size must already be DF_SDIO_F1_BLOCK_SIZE (wl_bringup).
// 0, a wl_set_window error, a host_sdio_status_t (<0), or 1 for an R5 error flag.
#define WL_BULK_MAX_BLKS 64     // our choice: 4 KB per CMD53 (< count mask 0x1FF)
#define WL_BULK_RANGE    (-201)
typedef struct {
    unsigned windows, cmds, blocks, tail_bytes;
    uint32_t err_addr;          // address of the failing command's first byte
    host_sdio_data_diag_t d;    // last command's diag
} wl_bulk_t;
int  wl_bp_bulk(int write, uint32_t addr, void *buf, unsigned len, wl_bulk_t *st);

#endif
