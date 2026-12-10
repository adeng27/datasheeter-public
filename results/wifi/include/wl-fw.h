#ifndef __WL_FW_H__
#define __WL_FW_H__
// Talking to the vendor firmware once it runs: the NVRAM image, F2 frame transfers, and the
// SDPCM + BCDC control channel.  Facts: wlan-sdio.toml (wsdio.f2.*, wsdio.sdpcm.*, wsdio.cdc.*),
// wlan-soc.toml (wsoc.fw.*, wsoc.sdio_core.*).  Nothing here transmits over the radio: the only
// control request built is a GET.
#include "wl-sdio.h"

// ---------------------------------------------------------------- NVRAM (wsoc.fw.nvram_format)
// Condense NVRAM text into out[]: one "var=value" string per line, NUL-terminated; '#' comments,
// blank lines, CRs and trailing blanks dropped; an extra NUL at the end; NUL padding to a multiple
// of 4.  Returns the length (multiple of 4), or -1 if it would not fit in max bytes.
int      wl_nvram_condense(const uint8_t *in, unsigned n, uint8_t *out, unsigned max);
// wsoc.fw.nvram_token for a condensed image of len bytes: (~(len/4) << 16) | ((len/4) & 0xFFFF).
uint32_t wl_nvram_token(unsigned len);
// wsoc.fw.shared_ptr_valid: neither 0 nor shaped like an NVRAM token.
int      wl_shared_ptr_valid(uint32_t v);

// ---------------------------------------------------------------- F2 frames (wsdio.f2.fifo_addr)
// Move len bytes (rounded up to 4) through F2 at DF_SDIO_F2_FIFO_ADDR, fixed address: whole
// DF_SDIO_F2_BLOCK_SIZE blocks in block mode, then the tail in byte mode.  FBR2's block size must
// already be DF_SDIO_F2_BLOCK_SIZE.  0, a host_sdio_status_t (<0), or 1 for an R5 error flag.
// d (may be NULL) gets the last command's diag.
int      wl_f2_rw(int write, void *buf, unsigned len, host_sdio_data_diag_t *d);

// ---------------------------------------------------------------- SDPCM + BCDC control frames
#define WL_FRAME_MAX 4096   // our choice: Plan 9 wlreadpkt rejects > 2048 (ether4330.c L1226); R8 raised it so
                            // a large E_ESCAN_RESULT event is read whole instead of desyncing F2
// Build a control-channel GET (WLC_GET_VAR of <name>) into f[]: SDPCM header (seq, channel 0,
// data offset DF_SDPCM_HDR_LEN), BCDC header (cmd, len = outlen, flags = id << CDC_ID_SHIFT, get),
// then name\0 padded with zeros to outlen bytes.  Returns the frame length (multiple of 4) or -1.
int      wl_ctl_getvar(uint8_t *f, unsigned max, uint8_t seq, uint16_t id, const char *name,
                       unsigned outlen);

typedef struct {
    uint16_t len, lenck;
    uint8_t  seq, chan, nextlen, doff, fcmask, window;
    int      hdr_ok;            // lenck == ~len and DF_SDPCM_HDR_LEN <= len <= WL_FRAME_MAX
} wl_sdpcm_t;
void     wl_sdpcm_parse(const uint8_t *f, wl_sdpcm_t *h);
// f must hold WL_FRAME_MAX + 4 bytes.  Read one frame from F2: the 12-byte header, then (if len > 12) the rest.  f gets the frame.
// Returns the frame length, 0 if the header reads len 0 (no frame), or <0: the wl_f2_rw error,
// or WL_F2_BAD_HDR (h filled) when lenck/len are bad.
#define WL_F2_BAD_HDR (-300)
int      wl_f2_read_frame(uint8_t *f, unsigned max, wl_sdpcm_t *h);

#endif
