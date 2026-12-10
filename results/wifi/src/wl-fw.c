// Vendor-firmware side helpers: NVRAM image, F2 frames, SDPCM/BCDC control frames.  See wl-fw.h.
#include "wl-fw.h"

static void wf_put16(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; }
static void wf_put32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

// ---------------------------------------------------------------- NVRAM
int wl_nvram_condense(const uint8_t *in, unsigned n, uint8_t *out, unsigned max) {
    unsigned o = 0, line = 0;   // line: where the current output line starts
    int skipping = 0;
    for(unsigned i = 0; i <= n; i++) {
        uint8_t c = i < n ? in[i] : '\n';   // a final line without a newline still ends
        if(c == '\n' || c == 0) {
            while(o > line && (out[o - 1] == ' ' || out[o - 1] == '\t'))
                o--;                        // trailing blanks ("spurconfig=0x3 ")
            if(o > line) {
                if(o >= max) return -1;
                out[o++] = 0;
                line = o;
            }
            skipping = 0;
        } else if(c == '#') {
            skipping = 1;
        } else if(c == '\r') {
            ;
        } else if(!skipping) {
            if(c == ' ' && o == line)       // leading blanks
                continue;
            if(o >= max) return -1;
            out[o++] = c;
        }
    }
    if(o >= max) return -1;
    out[o++] = 0;                           // the list ends with an extra NUL
    while(o & 3) {
        if(o >= max) return -1;
        out[o++] = 0;
    }
    return o;
}

uint32_t wl_nvram_token(unsigned len) {
    uint32_t n = len / 4;
    return (~n << 16) | (n & 0xFFFF);
}

int wl_shared_ptr_valid(uint32_t v) {
    return !(v == 0 || ((~v >> 16) & 0xFFFF) == (v & 0xFFFF));
}

// ---------------------------------------------------------------- F2
int wl_f2_rw(int write, void *buf, unsigned len, host_sdio_data_diag_t *d) {
    host_sdio_data_diag_t tmp;
    if(!d)
        d = &tmp;
    uint8_t *p = buf;
    len = (len + 3) & ~3u;
    while(len) {
        unsigned nblk = len / DF_SDIO_F2_BLOCK_SIZE, n;
        host_sdio_status_t s;
        if(nblk) {
            if(nblk > WL_BULK_MAX_BLKS)
                nblk = WL_BULK_MAX_BLKS;
            n = nblk * DF_SDIO_F2_BLOCK_SIZE;
            s = host_sdio_cmd53(write, DF_SDIO_FN2, DF_SDIO_F2_FIFO_ADDR, 0, DF_SDIO_F2_BLOCK_SIZE, nblk, p, d);
        } else {
            n = len;
            s = host_sdio_cmd53(write, DF_SDIO_FN2, DF_SDIO_F2_FIFO_ADDR, 0, n, 0, p, d);
        }
        if(s != HOST_SDIO_OK)
            return s;
        if(d->resp0 & DF_SDIO_R5_ERR_MASK)
            return 1;
        p += n;
        len -= n;
    }
    return 0;
}

// ---------------------------------------------------------------- SDPCM / BCDC
int wl_ctl_getvar(uint8_t *f, unsigned max, uint8_t seq, uint16_t id, const char *name, unsigned outlen) {
    unsigned nl = strlen(name) + 1;
    if(outlen < nl)
        outlen = nl;
    unsigned len = DF_SDPCM_HDR_LEN + DF_CDC_HDR_LEN + outlen;
    unsigned flen = (len + 3) & ~3u;
    if(flen > max || len > WL_FRAME_MAX)
        return -1;
    memset(f, 0, flen);
    // SDPCM (wsdio.sdpcm.hdr_len): len, ~len, seq, channel 0, nextlen 0, data offset
    wf_put16(f + 0, len);
    wf_put16(f + 2, ~len & 0xFFFF);
    f[4] = seq;
    f[5] = DF_SDPCM_CONTROL_CHANNEL;
    f[7] = DF_SDPCM_HDR_LEN;
    // BCDC (wsdio.cdc.hdr_len): cmd, len, flags (id << 16, get), status 0
    uint8_t *c = f + DF_SDPCM_HDR_LEN;
    wf_put32(c + 0, DF_WLC_GET_VAR);
    wf_put32(c + 4, outlen);
    wf_put32(c + 8, (uint32_t)id << DF_CDC_ID_SHIFT);
    memcpy(c + DF_CDC_HDR_LEN, name, nl);
    return flen;
}

void wl_sdpcm_parse(const uint8_t *f, wl_sdpcm_t *h) {
    h->len = f[0] | (f[1] << 8);
    h->lenck = f[2] | (f[3] << 8);
    h->seq = f[4];
    h->chan = f[5] & 0x0F;          // SDPCM_CHANNEL_MASK 0xf00 of the sw header word
    h->nextlen = f[6];
    h->doff = f[7];
    h->fcmask = f[8];
    h->window = f[9];
    h->hdr_ok = h->lenck == (uint16_t)~h->len && h->len >= DF_SDPCM_HDR_LEN && h->len <= WL_FRAME_MAX;
}

int wl_f2_read_frame(uint8_t *f, unsigned max, wl_sdpcm_t *h) {
    memset(h, 0, sizeof *h);
    if(max < WL_FRAME_MAX + 4)
        return WL_BULK_RANGE;
    int rc = wl_f2_rw(0, f, DF_SDPCM_HDR_LEN, 0);
    if(rc)
        return rc < 0 ? rc : -100;
    wl_sdpcm_parse(f, h);
    if(h->len == 0)
        return 0;
    if(!h->hdr_ok)
        return WL_F2_BAD_HDR;
    if(h->len > DF_SDPCM_HDR_LEN) {
        rc = wl_f2_rw(0, f + DF_SDPCM_HDR_LEN, h->len - DF_SDPCM_HDR_LEN, 0);
        if(rc)
            return rc < 0 ? rc : -100;
    }
    return h->len;
}
