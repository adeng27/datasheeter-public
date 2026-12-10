// Reference-firmware boot and control channel.  See wl-ctl.h.
#include "wl-ctl.h"

#define BANK3         3         // wsoc.socram.bank3_remap_disable: bankidx = 3
#define BANKPDA_VAL   0         // ... bankpda = 0
#define LAST_WORD     (DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC - 4)      // wsoc.ram.nvram_tail
#define SR_SIZE       0x10000   // our choice, as R7: the word 64 KB lower is where R7 saw the pointer
#define ALT_WORD      (LAST_WORD - SR_SIZE)
#define CHUNK         4096      // our choice: load / verify buffer
#define NV_MAX        2048      // our choice: condensed NVRAM buffer
#define BOOT_WAIT_MS  2500      // wsoc.fw.boot_wait
#define F2_WAIT_MS    1000      // wsdio.f2.ready_timeout
#define RESP_WAIT_MS  2500      // wsdio.cdc.resp_timeout
#define CREDIT_WAIT_MS 1000     // our choice: wait for an SDPCM window to open before a send

#define ARM_WRAP      DF_WSOC_ARM_WRAP
#define D11_WRAP      (DF_WSOC_D11_BASE + DF_WSOC_WRAPPER_OFFSET)
#define SR_BANKIDX    (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKIDX)
#define SR_BANKPDA    (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKPDA)
#define SD_REG(o)     (DF_WSOC_SDIO_CORE_BASE + (o))
#define FBR2_BLKSIZE  (2 * DF_SDIO_FBR_STRIDE + DF_SDIO_FBR_BLKSIZE)

static inline uint32_t since(uint32_t t0) { return timer_get_usec() - t0; }
static uint32_t le32(const uint8_t *b) { return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24); }
static void wput16(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; }
static void wput32(uint8_t *p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

static uint8_t chunk[CHUNK], rchunk[CHUNK];
static uint8_t nv[NV_MAX], nvrb[NV_MAX];
static wl_core_log_t lg;

// ---------------------------------------------------------------- boot (the R7 path)
int wl_fw_boot(const uint8_t *fw, unsigned flen, const uint8_t *nvtxt, unsigned nvtlen, wl_boot_t *b) {
    memset(b, 0, sizeof *b);
    unsigned fplen = (flen + 3) & ~3u;
    int nvlen = wl_nvram_condense(nvtxt, nvtlen, nv, NV_MAX);
    b->fw_len = fplen;
    b->nv_len = nvlen > 0 ? nvlen : 0;
    for(int i = 0; i + 1 < nvlen; i++)
        if(nv[i] && !nv[i + 1]) b->nv_vars++;
    b->token = nvlen > 0 ? wl_nvram_token(nvlen) : 0;
    b->nv_addr = nvlen > 0 ? LAST_WORD - nvlen : 0;
    if(nvlen <= 0 || flen < 8 || fplen > ALT_WORD || b->nv_addr <= ALT_WORD)
        return b->step = WL_BOOT_PREP;

    // passive_seq (wsoc.cm3.passive_seq)
    wl_core_disable(ARM_WRAP, 0, 0, &lg);
    uint32_t d11pre = DF_WSOC_D11_IOCTL_PHYRESET | DF_WSOC_D11_IOCTL_PHYCLKEN;
    wl_core_log_t d11_l;
    wl_core_reset(D11_WRAP, d11pre, d11pre, DF_WSOC_D11_IOCTL_PHYCLKEN, &d11_l);
    wl_core_reset(DF_WSOC_SOCRAM_WRAP, 0, 0, 0, &lg);
    uint32_t bx = 0xEEEEEEEE, pda = 0xEEEEEEEE;
    int brc = wl_bp_write32(SR_BANKIDX, BANK3, 0) | wl_bp_read32(SR_BANKIDX, &bx, 0)
            | wl_bp_write32(SR_BANKPDA, BANKPDA_VAL, 0) | wl_bp_read32(SR_BANKPDA, &pda, 0);
    uint32_t aio, ars, dio, drs, sio, srs;
    wl_core_state(ARM_WRAP, &aio, &ars);
    wl_core_state(D11_WRAP, &dio, &drs);
    wl_core_state(DF_WSOC_SOCRAM_WRAP, &sio, &srs);
    b->held = (ars & DF_WSOC_RESETCTL_RESET) != 0;
    b->d11_ok = wl_core_is_up(dio, drs) && (dio & DF_WSOC_D11_IOCTL_PHYCLKEN) && d11_l.clr_ok;
    b->sr_ok = wl_core_is_up(sio, srs);
    b->bank_ok = !brc && bx == BANK3 && pda == BANKPDA_VAL;
    if(!(b->held && b->d11_ok && b->sr_ok && b->bank_ok))
        return b->step = WL_BOOT_PREP;

    // image, NVRAM, token (plan9 fwload: candidate words zeroed first)
    int rc = wl_bp_write32(LAST_WORD, 0, 0) | wl_bp_write32(ALT_WORD, 0, 0);
    uint32_t t0 = timer_get_usec();
    for(unsigned o = 0; o < fplen && !rc; o += CHUNK) {
        unsigned n = fplen - o < CHUNK ? fplen - o : CHUNK;
        memset(chunk, 0, n);
        memcpy(chunk, fw + o, (flen - o) < n ? flen - o : n);
        rc = wl_bp_bulk(1, DF_WSOC_RAM_BASE + o, chunk, n, 0);
    }
    b->fw_wms = since(t0) / 1000;
    t0 = timer_get_usec();
    for(unsigned o = 0; o < fplen && !rc; o += CHUNK) {
        unsigned n = fplen - o < CHUNK ? fplen - o : CHUNK;
        memset(chunk, 0, n);
        memcpy(chunk, fw + o, (flen - o) < n ? flen - o : n);
        memset(rchunk, 0xA5, n);
        rc = wl_bp_bulk(0, DF_WSOC_RAM_BASE + o, rchunk, n, 0);
        for(unsigned i = 0; i < n; i++)
            if(chunk[i] != rchunk[i]) b->fw_mism++;
    }
    b->fw_rms = since(t0) / 1000;
    rc |= wl_bp_bulk(1, b->nv_addr, nv, nvlen, 0);
    memset(nvrb, 0xA5, nvlen);
    rc |= wl_bp_bulk(0, b->nv_addr, nvrb, nvlen, 0);
    for(int i = 0; i < nvlen; i++)
        if(nv[i] != nvrb[i]) b->nv_mism++;
    rc |= wl_bp_write32(LAST_WORD, b->token, 0) | wl_bp_read32(LAST_WORD, &b->tok_rb, 0);
    if(rc || b->fw_mism || b->nv_mism || b->tok_rb != b->token)
        return b->step = WL_BOOT_LOAD;

    // run: ALP request, intstatus clear, ARM release (wsoc.cm3.active_seq), shared pointer
    wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, DF_CLKCSR_ALP_AVAIL_REQ, 0);
    t0 = timer_get_usec();
    while(since(t0) < 15000)
        if(wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &b->csr_alp, 0) == 0 && (b->csr_alp & DF_CLKCSR_ALP_AVAIL))
            break;
    wl_bp_write32(SD_REG(DF_WSOC_SDIO_INTSTATUS), DF_WSOC_SDIO_INTSTATUS_CLEAR_ALL, 0);
    uint32_t t_rel = timer_get_usec();
    wl_core_reset(ARM_WRAP, 0, 0, 0, &lg);
    b->lw = b->token;
    while(since(t_rel) < BOOT_WAIT_MS * 1000u) {
        uint32_t v;
        if(!b->t_lw && wl_bp_read32(LAST_WORD, &v, 0) == 0 && v != b->token) { b->lw = v; b->t_lw = since(t_rel); }
        if(!b->t_aw && wl_bp_read32(ALT_WORD, &v, 0) == 0 && v != 0) { b->aw = v; b->t_aw = since(t_rel); }
        if((b->t_lw && wl_shared_ptr_valid(b->lw)) || (b->t_aw && wl_shared_ptr_valid(b->aw)))
            break;
    }
    if(b->t_lw && wl_shared_ptr_valid(b->lw)) { b->shp = b->lw; b->shp_addr = LAST_WORD; b->t_shp = b->t_lw; }
    else if(b->t_aw && wl_shared_ptr_valid(b->aw)) { b->shp = b->aw; b->shp_addr = ALT_WORD; b->t_shp = b->t_aw; }
    if(!b->shp || (b->shp & 3) || b->shp + 64 > DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC)
        return b->step = WL_BOOT_RUN;
    wl_bp_read32(b->shp, &b->sh_flags, 0);
    wl_bp_read32(b->shp + DF_WSOC_FW_SHARED_CONSOLE_OFF, &b->console, 0);

    // HT
    wl_cmd52_write(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, DF_CLKCSR_HT_AVAIL_REQ, &b->ht_rb);
    t0 = timer_get_usec();
    while(since(t0) < BOOT_WAIT_MS * 1000u)
        if(wl_cmd52_read(DF_SDIO_FN1, DF_F1_CHIPCLKCSR, &b->ht, 0) == 0 && (b->ht & DF_CLKCSR_HT_AVAIL)) {
            b->t_ht = since(t0);
            break;
        }
    if(!(b->ht & DF_CLKCSR_HT_AVAIL))
        return b->step = WL_BOOT_HT;

    // F2
    uint8_t b2[2] = {0, 0}, ioen0 = 0;
    wl_cmd52_write(DF_SDIO_FN0, FBR2_BLKSIZE, DF_SDIO_F2_BLOCK_SIZE & 0xFF, 0);
    wl_cmd52_write(DF_SDIO_FN0, FBR2_BLKSIZE + 1, DF_SDIO_F2_BLOCK_SIZE >> 8, 0);
    wl_cmd52_read(DF_SDIO_FN0, FBR2_BLKSIZE, &b2[0], 0);
    wl_cmd52_read(DF_SDIO_FN0, FBR2_BLKSIZE + 1, &b2[1], 0);
    b->f2bs = b2[0] | (b2[1] << 8);
    wl_bp_write32(SD_REG(DF_WSOC_SDIO_TOSBMAILBOXDATA), DF_WSOC_SDIO_SMB_PROT_VERSION, 0);
    uint32_t mask = DF_WSOC_SDIO_I_FRAME_IND | DF_WSOC_SDIO_I_HOST_INT | DF_WSOC_SDIO_I_FC_CHANGE;
    wl_bp_write32(SD_REG(DF_WSOC_SDIO_HOSTINTMASK), mask, 0);
    wl_bp_read32(SD_REG(DF_WSOC_SDIO_HOSTINTMASK), &b->mask_rb, 0);
    wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IORDY, &b->iordy0, 0);
    wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IOEN, &ioen0, 0);
    wl_cmd52_write(DF_SDIO_FN0, DF_CCCR_IOEN, ioen0 | DF_CCCR_FUNC2_BIT, &b->ioen_rb);
    t0 = timer_get_usec();
    while(since(t0) < F2_WAIT_MS * 1000u)
        if(wl_cmd52_read(DF_SDIO_FN0, DF_CCCR_IORDY, &b->iordy, 0) == 0 && (b->iordy & DF_CCCR_FUNC2_BIT)) {
            b->t_f2 = since(t0);
            break;
        }
    if(b->f2bs != DF_SDIO_F2_BLOCK_SIZE || !(b->iordy & DF_CCCR_FUNC2_BIT))
        return b->step = WL_BOOT_F2;
    return b->step = 0;
}

int wl_console_snapshot(uint32_t shp, uint8_t *buf, unsigned max, unsigned *n, uint32_t *idx) {
    *n = 0;
    uint32_t ca = 0;
    if(wl_bp_read32(shp + DF_WSOC_FW_SHARED_CONSOLE_OFF, &ca, 0) || (ca & 3) || ca < DF_WSOC_RAM_BASE
       || ca + 32 > DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC)
        return -1;
    uint8_t cl[12];
    if(wl_bp_bulk(0, ca + DF_WSOC_FW_CONSOLE_LOG_OFF, cl, 12, 0))
        return -1;
    uint32_t bufa = le32(cl), size = le32(cl + 4), ix = le32(cl + 8);
    unsigned rl = (size + 3) & ~3u;
    if(size == 0 || rl > max || ix > size || (bufa & 3) || bufa + rl > DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC)
        return -1;
    if(wl_bp_bulk(0, bufa, rchunk, rl, 0))
        return -1;
    // ring: oldest from idx to the end, then 0..idx
    memcpy(buf, rchunk + ix, size - ix);
    memcpy(buf + (size - ix), rchunk, ix);
    *n = size;
    *idx = ix;
    return 0;
}

// ---------------------------------------------------------------- control channel
void wl_ctl_init(wl_ctl_t *c, wl_frame_cb cb, void *arg) {
    memset(c, 0, sizeof *c);
    c->window = 1;              // until the first header says otherwise: one frame may go (seq 0)
    c->on_other = cb;
    c->arg = arg;
}

int wl_ioctl_ok(const wl_ioctl_res_t *r) {
    return r->rc == 0 && !(r->flags & DF_CDC_FLAG_ERROR) && r->status == 0;
}

// one frame (or glom subframe) f with header h: control replies matched against want, the rest
// to the callback.  Returns 1 if it was the wanted reply.
static int dispatch(wl_ctl_t *c, const uint8_t *f, const wl_sdpcm_t *h, uint16_t want, wl_ioctl_res_t *r,
                    void *out, unsigned outmax) {
    if(h->chan != DF_SDPCM_CONTROL_CHANNEL) {
        c->other++;
        if(c->on_other)
            c->on_other(c, f, h);
        return 0;
    }
    if(h->doff + DF_CDC_HDR_LEN > h->len) {
        c->bad++;
        return 0;
    }
    const uint8_t *cd = f + h->doff;
    uint32_t flags = le32(cd + 8);
    if(!want || (flags >> DF_CDC_ID_SHIFT) != want) {
        c->stale++;
        return 0;
    }
    r->rc = 0;
    r->cmd = le32(cd);
    r->len = le32(cd + 4);
    r->flags = flags;
    r->status = le32(cd + 12);
    unsigned d = h->len - h->doff - DF_CDC_HDR_LEN;
    if(d > outmax) d = outmax;
    if(out && d)
        memcpy(out, cd + DF_CDC_HDR_LEN, d);
    r->dlen = out ? d : 0;
    return 1;
}

// Glom (linux-brcmfmac-sdio-c brcmf_sdio_rxglom): a descriptor frame (channel 3, flag bit 7 of
// header byte 5) carries u16 subframe lengths; the next channel-3 frame is the superframe.  Its
// first subframe starts after the superframe header (doff), the others at the running sum of
// the descriptor lengths; each subframe has its own SDPCM header.
static int deglom(wl_ctl_t *c, const uint8_t *f, const wl_sdpcm_t *h, uint16_t want, wl_ioctl_res_t *r,
                  void *out, unsigned outmax) {
    if(f[5] & DF_SDPCM_GLOMDESC_FLAG) {
        c->glom_desc++;
        c->glom_n = 0;
        for(unsigned o = h->doff; o + 2 <= h->len && c->glom_n < WL_GLOM_MAX; o += 2)
            c->glom_len[c->glom_n++] = f[o] | (f[o + 1] << 8);
        return 0;
    }
    c->glom_super++;
    if(!c->glom_n) {
        c->glom_bad++;
        return 0;
    }
    int got = 0;
    unsigned base = 0;
    for(unsigned i = 0; i < c->glom_n; i++) {
        unsigned start = i == 0 ? h->doff : base;
        unsigned end = base + c->glom_len[i];
        base = end;
        wl_sdpcm_t s;
        if(start + DF_SDPCM_HDR_LEN > h->len) { c->glom_bad++; break; }
        wl_sdpcm_parse(f + start, &s);
        unsigned lim = end < h->len ? end : h->len;     // the subframe stays inside its slot and the frame
        if(!s.hdr_ok || start + s.len > lim) {
            c->glom_bad++;
            break;
        }
        c->glom_subs++;
        got |= dispatch(c, f + start, &s, want, r, out, outmax);
    }
    c->glom_n = 0;
    return got;
}

int wl_ctl_poll(wl_ctl_t *c, uint16_t want, wl_ioctl_res_t *r, void *out, unsigned outmax) {
    uint32_t ist = 0;
    int got = 0;
    if(wl_bp_read32(SD_REG(DF_WSOC_SDIO_INTSTATUS), &ist, 0))
        return -1;
    if(!ist)
        return 0;
    wl_bp_write32(SD_REG(DF_WSOC_SDIO_INTSTATUS), ist, 0);           // write-1-to-clear what we saw
    c->ist_seen |= ist;
    if(ist & DF_WSOC_SDIO_I_HOST_INT) {
        wl_bp_read32(SD_REG(DF_WSOC_SDIO_TOHOSTMAILBOXDATA), &c->mbox, 0);
        wl_bp_write32(SD_REG(DF_WSOC_SDIO_TOSBMAILBOX), DF_WSOC_SDIO_SMB_INT_ACK, 0);
        c->mbox_count++;
    }
    if(!(ist & DF_WSOC_SDIO_I_FRAME_IND))
        return 0;
    for(;;) {
        wl_sdpcm_t h;
        int n = wl_f2_read_frame(c->rx, sizeof c->rx, &h);
        if(n == 0)
            break;
        if(n < 0) {
            c->bad++;
            return n;
        }
        c->frames++;
        c->window = h.window;
        if(h.chan == DF_SDPCM_GLOM_CHANNEL)
            got |= deglom(c, c->rx, &h, want, r, out, outmax);
        else
            got |= dispatch(c, c->rx, &h, want, r, out, outmax);
    }
    return got;
}

static int credit(const wl_ctl_t *c) {
    uint8_t d = c->window - c->txseq;   // SDPCM: frames with seq up to window-1... as brcmfmac txavail
    return d != 0 && !(d & 0x80);
}

int wl_ioctl(wl_ctl_t *c, uint32_t cmd, int set, const void *in, unsigned inlen, unsigned outlen,
             void *out, unsigned outmax, wl_ioctl_res_t *r) {
    memset(r, 0, sizeof *r);
    if(outlen < inlen)
        outlen = inlen;
    unsigned len = DF_SDPCM_HDR_LEN + DF_CDC_HDR_LEN + outlen;
    unsigned flen = (len + 3) & ~3u;
    if(len > WL_FRAME_MAX)
        return r->rc = WL_CTL_TOOBIG;
    uint32_t t0 = timer_get_usec();
    while(!credit(c)) {
        c->credit_waits++;
        int p = wl_ctl_poll(c, 0, r, 0, 0);
        if(p < 0)
            return r->rc = p;
        if(since(t0) > CREDIT_WAIT_MS * 1000u)
            return r->rc = WL_CTL_NOCREDIT;
    }
    uint8_t *f = c->tx;
    memset(f, 0, flen);
    wput16(f + 0, len);
    wput16(f + 2, ~len & 0xFFFF);
    f[4] = c->txseq;
    f[5] = DF_SDPCM_CONTROL_CHANNEL;
    f[7] = DF_SDPCM_HDR_LEN;
    uint16_t id = ++c->reqid;
    if(!id) id = ++c->reqid;
    uint8_t *cd = f + DF_SDPCM_HDR_LEN;
    wput32(cd + 0, cmd);
    wput32(cd + 4, outlen);
    wput32(cd + 8, ((uint32_t)id << DF_CDC_ID_SHIFT) | (set ? DF_CDC_FLAG_SET : 0));
    if(in && inlen)
        memcpy(cd + DF_CDC_HDR_LEN, in, inlen);
    r->txlen = flen;
    int rc = wl_f2_rw(1, f, flen, 0);
    if(rc)
        return r->rc = rc < 0 ? rc : -100;
    c->txseq++;
    uint32_t ts = timer_get_usec();
    r->rc = WL_CTL_TIMEOUT;
    while(since(ts) < RESP_WAIT_MS * 1000u) {
        int p = wl_ctl_poll(c, id, r, out, outmax);
        if(p < 0)
            return r->rc = p;
        if(p > 0) {
            r->us = since(ts);
            return r->rc = 0;
        }
    }
    return r->rc;
}

static uint8_t iobuf[WL_FRAME_MAX];
int wl_iovar_set(wl_ctl_t *c, const char *name, const void *val, unsigned vlen, wl_ioctl_res_t *r) {
    unsigned nl = strlen(name) + 1;
    if(nl + vlen > sizeof iobuf) {
        memset(r, 0, sizeof *r);
        return r->rc = WL_CTL_TOOBIG;
    }
    memcpy(iobuf, name, nl);
    if(vlen)
        memcpy(iobuf + nl, val, vlen);
    return wl_ioctl(c, DF_WLC_SET_VAR, 1, iobuf, nl + vlen, nl + vlen, 0, 0, r);
}

int wl_iovar_get(wl_ctl_t *c, const char *name, void *out, unsigned outlen, wl_ioctl_res_t *r) {
    unsigned nl = strlen(name) + 1;
    if(nl > sizeof iobuf) {
        memset(r, 0, sizeof *r);
        return r->rc = WL_CTL_TOOBIG;
    }
    memcpy(iobuf, name, nl);
    return wl_ioctl(c, DF_WLC_GET_VAR, 0, iobuf, nl, outlen, out, outlen, r);
}

int wl_ioctl_set_int(wl_ctl_t *c, uint32_t cmd, uint32_t v, wl_ioctl_res_t *r) {
    uint8_t b[4];
    wput32(b, v);
    return wl_ioctl(c, cmd, 1, b, 4, 4, 0, 0, r);
}

int wl_ioctl_get_int(wl_ctl_t *c, uint32_t cmd, uint32_t *v, wl_ioctl_res_t *r) {
    uint8_t b[4] = {0, 0, 0, 0};
    int rc = wl_ioctl(c, cmd, 0, 0, 0, 4, b, 4, r);
    *v = le32(b);
    return rc;
}
