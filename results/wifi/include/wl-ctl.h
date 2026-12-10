#ifndef __WL_CTL_H__
#define __WL_CTL_H__
// Reference-firmware helpers for R8/R9: boot the vendor image (the R7 path in one call) and a
// control channel over SDPCM/BCDC with GET and SET ioctls, SDPCM flow control, and dispatch of
// non-control frames (events) to a callback.  Facts: wlan-sdio.toml (wsdio.sdpcm.*, wsdio.cdc.*),
// wlan-fwproto.toml, wlan-soc.toml (wsoc.fw.*).  Used only with the vendor firmware.
#include "wl-fw.h"

// ---------------------------------------------------------------- boot
typedef struct {
    int      step;              // 0 = all done; else the first step that failed (WL_BOOT_*)
    int      held, d11_ok, sr_ok, bank_ok;
    unsigned fw_len, nv_len, nv_vars, fw_mism, nv_mism;
    uint32_t nv_addr, token, tok_rb;
    uint32_t fw_wms, fw_rms;
    uint32_t lw, aw, t_lw, t_aw;            // last word / SR-shifted word after release
    uint32_t shp, shp_addr, t_shp;          // shared pointer, where, when (us after release)
    uint32_t sh_flags, console;
    uint8_t  csr_alp, ht_rb, ht;
    uint32_t t_ht;
    uint16_t f2bs;
    uint8_t  iordy0, ioen_rb, iordy;
    uint32_t t_f2;
    uint32_t mask_rb;
} wl_boot_t;
enum { WL_BOOT_PREP = 1, WL_BOOT_LOAD, WL_BOOT_RUN, WL_BOOT_HT, WL_BOOT_F2 };
// After wl_bringup(): R7's passive_seq, image at RAM 0, condensed NVRAM below the last word plus
// its token, ALP request, intstatus clear, ARM release, wait for the shared pointer (the last
// word or the word 64 KB below it), HT request, FBR2 block size, mailbox protocol version,
// hostintmask, IOEN F2.  Returns b->step.
int wl_fw_boot(const uint8_t *fw, unsigned flen, const uint8_t *nvtxt, unsigned nvtlen, wl_boot_t *b);
// Copy the firmware console ring (oldest byte first) into buf; *n gets the byte count.
int wl_console_snapshot(uint32_t shp, uint8_t *buf, unsigned max, unsigned *n, uint32_t *idx);

// ---------------------------------------------------------------- control channel
#define WL_GLOM_MAX 32          // our choice: subframes per superframe kept from a descriptor
struct wl_ctl;
typedef void (*wl_frame_cb)(struct wl_ctl *c, const uint8_t *f, const wl_sdpcm_t *h);
typedef struct wl_ctl {
    uint8_t     txseq, window;  // next SDPCM tx sequence; last window (max seq) the firmware gave
    uint16_t    reqid;          // last BCDC request id used
    wl_frame_cb on_other;       // frames on channels other than control (may be NULL)
    void       *arg;
    unsigned    frames, other, stale, bad, credit_waits;
    // glom (wsdio.sdpcm.glom_*): the last descriptor's subframe lengths; superframes, subframes
    // dispatched, superframes that could not be split
    uint16_t    glom_len[WL_GLOM_MAX];
    unsigned    glom_n, glom_desc, glom_super, glom_subs, glom_bad;
    uint32_t    ist_seen, mbox, mbox_count;
    uint8_t     rx[WL_FRAME_MAX + 4], tx[WL_FRAME_MAX + 4];
} wl_ctl_t;
typedef struct {
    int      rc;                // 0 reply matched; <0 transport error; WL_CTL_TIMEOUT
    uint32_t cmd, len, flags, status;
    unsigned dlen;              // bytes copied to out
    uint32_t us;                // send to reply
    unsigned txlen;
} wl_ioctl_res_t;
#define WL_CTL_TIMEOUT   (-400)
#define WL_CTL_NOCREDIT  (-401)
#define WL_CTL_TOOBIG    (-402)
void wl_ctl_init(wl_ctl_t *c, wl_frame_cb cb, void *arg);
// Read every frame the firmware has pending (intstatus FRAME_IND, ack mailbox interrupts).
// Glom superframes (channel 3) are split with the preceding descriptor's subframe lengths and
// each subframe is dispatched like a frame of its own.
// Control replies with id want (if want != 0) are copied into r/out; other frames go to the
// callback.  Returns 1 if the wanted reply arrived, 0 if not, <0 on a transport error.
int  wl_ctl_poll(wl_ctl_t *c, uint16_t want, wl_ioctl_res_t *r, void *out, unsigned outmax);
// One ioctl: cmd, set (1) or get (0), request data (in, inlen), reply buffer length outlen
// (>= inlen; for a get the firmware fills up to outlen bytes).  Waits up to wsdio.cdc.resp_timeout.
// Returns r->rc.  0 means a reply came back; the firmware's verdict is r->status and the error
// flag in r->flags.
int  wl_ioctl(wl_ctl_t *c, uint32_t cmd, int set, const void *in, unsigned inlen, unsigned outlen,
              void *out, unsigned outmax, wl_ioctl_res_t *r);
// iovar helpers: name NUL value (WLC_SET_VAR / WLC_GET_VAR)
int  wl_iovar_set(wl_ctl_t *c, const char *name, const void *val, unsigned vlen, wl_ioctl_res_t *r);
int  wl_iovar_get(wl_ctl_t *c, const char *name, void *out, unsigned outlen, wl_ioctl_res_t *r);
int  wl_ioctl_set_int(wl_ctl_t *c, uint32_t cmd, uint32_t v, wl_ioctl_res_t *r);
int  wl_ioctl_get_int(wl_ctl_t *c, uint32_t cmd, uint32_t *v, wl_ioctl_res_t *r);
// 1 if the reply matched with no error flag and status 0
int  wl_ioctl_ok(const wl_ioctl_res_t *r);

#endif
