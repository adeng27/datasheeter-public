// R32: final own-vce.  R28's 6-frame decode (code/streams/r26-ip-128x64.h264: IDR + 5 P,
// 128x64, constrained baseline, one slice per MB row; ffmpeg's decode r26-ip-128x64.i420) with
// our own VCE program in place of dec-prog: code/vce/src/r32-dec.vasm (CAVLC I and P slices),
// assembled by tools/vce-as.py in the same make (gen/vceown-r32-dec.h holds its words, its
// constant data image and their CRC32s) and checked by elf-runs.py --strict with this image.
// No byte of start.elf is loaded: neither dec-prog nor dec-data (no extracted file is used).
// Everything else is R28's sequence (r27-dec-seq.h), with R31's loader in place of the dec-prog
// load and in-patch blocks (DEC_OWN_LOAD): before every slice the program and data image are
// DMA-copied into VCE memory and read back, and the slice's parameter block (P_* in the source,
// printed as VCE-data writes) is written at data +0x600.  No firmware codec service: the mailbox
// only gives the DMA channel mask and locks GPU memory for our VPU script program (R9), which
// makes every codec register write (printed as offset=value).  Two runs, each after its own
// power-up:
//   control (first): every write of the decode except the VCE launches (R28_UNSTARTED); the 6
//            picture buffers must stay all zero (BULK r32_ctl_f0..f5)
//   decode:  the full sequence; BULK r32_f0..f5
//   then, with the codec powered off, our program's and data image's regions read back by DMA
//   (the vce_load control: 0xDEADBEEF; last, LESSONS: a codec-off read upsets the mailbox).
//   R32.vce_load   our program's size/CRC32 in this image (= the build log's), the CRC32 of the
//                  DMA read-back after every load (equal); codec off: 0xDEADBEEF
//   R32.decode     zero confirmed; per slice: reason 7 in the timeout, STRM_POS on the
//                  rbsp_stop_one_bit, no DERR, our program's end code 7 and MBs counted out;
//                  control zero
//   R32.byte_match tools/check-decode.py --r32 on this log (laptop)
//   R32.image_clean the make (vce-as.py, elf-runs.py --strict) and pi-install
#include "host.h"
#include "host-facts.h"
#include "host-dma.h"
#include "dtest.h"
#include "device-facts.h"
#include "h264-power.h"
#include "h264-script.h"
#include "h264-enc.h"
#include "h264-dec.h"
#include "vceown-r32-dec.h"
#include "blob-r26-ip.h"
#include "blob-r26-ref.h"

// zlib/IEEE CRC-32 computed bit by bit: no libpi table in the image (R14)
uint32_t our_crc32_inc(const void *buf, unsigned size, uint32_t crc) {
    const uint8_t *p = buf;
    crc = ~crc;
    while(size--) {
        crc ^= *p++;
        for(unsigned k = 0; k < 8; k++)
            crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
    }
    return ~crc;
}

uint32_t our_crc32(const void *buf, unsigned size) {
    return our_crc32_inc(buf, size, 0);
}

#define STREAM       blob_r26_ip
#define STREAM_SIZE  BLOB_R26_IP_SIZE
#define STREAM_FILE  "streams/r26-ip-128x64.h264"
#define W            128u
#define H            64u
#define REG(off)     (DF_H264_BASE_BUS + (off))
#define VCE(off)     (DF_H264_VCE_BASE_BUS + (off))
#define BUS(p)       ((uint32_t)(p) | DF_VPU_ALIAS_L2_COHERENT)
#define BUSC(p)      (((uint32_t)(p) & 0x3FFFFFFFu) | DF_VPU_ALIAS_L2_COHERENT)   // R22: 0x4 for pictures
#define BUS_DEAD     0xDEADBEEFu
#define PIC_BYTES    H264_ENC_PIC_BYTES   // 0x5800 (p = 0xB0)
#define PIC_C_OFF    H264_ENC_PIC_C_OFF   // 0x3000
#define PIC_P        (PIC_BYTES >> 7)
#define Y_BYTES      (W * H)
#define C_BYTES      (W * H / 2)
#define FRAME_I420   (W * H * 3 / 2)
#define SEND_BYTES   (PIC_C_OFF + C_BYTES)
#define VCE_LIMIT    2000000u
#define POLL_LIMIT   200000u
#define NSLOT        17u
#define NMB          ((W / 16) * (H / 16))
#define NF           6u

// our program's launch and the words it leaves (vce/src/r32-dec.vasm)
#define OWN(x)       VCEOWN_R32_DEC_##x
#define DEC_ENTRY_PC OWN(ENTRY)
#define DEC_STAT_W0  OWN(S_END)
#define DEC_STAT_W1  OWN(S_ERR)
#define DEC_STAT_W2  OWN(S_CNT)
#define DEC_STAT_W3  OWN(S_LEFT)
#define PBLK_BYTES   (OWN(S_END) + 4 - OWN(P_COL0))   // parameters, then the result words zeroed
#define R28_UNSTARTED 1
#define MCI_TAIL_PAD  4u            // R28-20261123-172541: frame 2's 144-byte access unit lost its last NAL
static int dec_unstarted;
#define DEC_OWN_LOAD own_load
#include "r27-dec-seq.h"

// each picture on its own 4 KiB boundary: the codec drops the low 12 bits of a picture base
// (R28-20261123-172541: P1 at 0x31800 decoded wrong where the ARM reads it, while frame 2,
// whose reference was 'P1', came out right)
#define PIC_STRIDE   ((PIC_BYTES + 0xFFFu) & ~0xFFFu)
static uint8_t pic[NF][PIC_STRIDE] __attribute__((aligned(4096)));
static const char *rec_name[2][NF] = {
    { "r32_f0", "r32_f1", "r32_f2", "r32_f3", "r32_f4", "r32_f5" },
    { "r32_ctl_f0", "r32_ctl_f1", "r32_ctl_f2", "r32_ctl_f3", "r32_ctl_f4", "r32_ctl_f5" },
};
static uint32_t pblk[PBLK_BYTES / 4] __attribute__((aligned(32)));
typedef struct { unsigned n, ok; uint32_t last_rb, last_rbd; int all_eq; } loads_t;
static loads_t loads;

// before every slice: our program and constant image into VCE memory (read back), then the
// slice's parameter block (the values R28's in-patch blocks carry, in our layout)
static int own_load(unsigned ch, unsigned k, slrec_t *q, const char *tag) {
    const slc_t *x = &slc[k];
    unsigned f = x->frame, nmb = sh.wmb * sh.hmb;
    unsigned end = k + 1 < frm_first[f] + frm_n[f] ? slc[k + 1].first_mb : nmb;
    h264_own_load_t ld;
    int lok = h264_vce_own_load(ch, vceown_r32_dec_prog, OWN(PROG_LEN), vceown_r32_dec_data, OWN(DATA_OFF),
                                OWN(DATA_LEN), &ld) == 0;
    loads.n++;
    loads.ok += lok;
    loads.all_eq &= lok && ld.prog_crc == OWN(PROG_CRC32) && ld.rb_prog_crc == ld.prog_crc &&
                    ld.data_crc == OWN(DATA_CRC32) && ld.rb_data_crc == ld.data_crc;
    loads.last_rb = ld.rb_prog_crc;
    loads.last_rbd = ld.rb_data_crc;
    t_note("%s: slice %d: our VCE program %d bytes crc32 %x loaded, program memory read back crc32 %x (equal %d); "
           "data image %d bytes at +%x crc32 %x, read back %x (equal %d)", tag, k, ld.prog_len, ld.prog_crc,
           ld.rb_prog_crc, ld.prog_ok, ld.data_len, OWN(DATA_OFF), ld.data_crc, ld.rb_data_crc, ld.data_ok);
    memset(pblk, 0, sizeof pblk);
    unsigned fm = x->first_mb;
    pblk[(OWN(P_COL0) - OWN(P_COL0)) / 4] = fm % sh.wmb;
    pblk[(OWN(P_ROW0) - OWN(P_COL0)) / 4] = fm / sh.wmb;
    pblk[(OWN(P_LASTCOL) - OWN(P_COL0)) / 4] = sh.wmb - 1;
    pblk[(OWN(P_NMB) - OWN(P_COL0)) / 4] = end - fm;
    pblk[(OWN(P_BITS) - OWN(P_COL0)) / 4] = x->nal_len * 8 - x->hdr_bits;
    pblk[(OWN(P_MBI) - OWN(P_COL0)) / 4] = BUSC(mbinfo) + MBI_OFF + MBI_GAP + fm * 0xA0u;
    pblk[(OWN(P_MBI2) - OWN(P_COL0)) / 4] = BUSC(mbinfo) + MBI_OFF + fm * 0xA0u;
    pblk[(OWN(P_EDGE) - OWN(P_COL0)) / 4] = 2u | (fm / sh.wmb ? 4u : 0) | (fm % sh.wmb ? 8u : 0);
    pblk[(OWN(P_PICMB) - OWN(P_COL0)) / 4] = nmb;
    pblk[(OWN(P_SLICE) - OWN(P_COL0)) / 4] = x->slice_type % 5 == 0 ? 8u : 5u;
    int pok = h264_dec_vce_patch(ch, OWN(P_COL0), pblk, sizeof pblk) == 0;
    if(!quiet) {
        printk("%s VCE-data write", tag);
        for(unsigned i = 0; i < (OWN(P_SLICE) + 4 - OWN(P_COL0)) / 4; i++)
            printk(" +%x=%x", OWN(P_COL0) + 4 * i, pblk[i]);
        printk("\n");
    }
    q->load_ok = lok;
    q->patch_ok = pok;
    return lok && pok ? 0 : -1;
}


static unsigned nz_bytes(const volatile uint8_t *p, unsigned n) {
    unsigned c = 0;
    for(unsigned i = 0; i < n; i++)
        c += p[i] != 0;
    return c;
}

// zeroed, then every word read back
static int zero_pic(unsigned f, const char *tag) {
    memset(pic[f], 0, PIC_BYTES);
    dev_barrier();
    const volatile uint32_t *w = (const volatile uint32_t *)pic[f];
    unsigned nz = 0;
    for(unsigned i = 0; i < PIC_BYTES / 4; i++)
        nz += w[i] != 0;
    t_note("%s: picture P%d (ARM %x, bus luma %x CbCr %x) zeroed, %d words read back: %d non-zero "
           "(confirmed zero=%d)", tag, f, (uint32_t)pic[f], BUSC(pic[f]), BUSC(pic[f]) + PIC_C_OFF, PIC_BYTES / 4,
           nz, nz == 0);
    return nz == 0;
}

// differing bytes of picture <p> (column-128 layout, CbCr interleaved) against ffmpeg's frame <f>
static unsigned diff_note(const char *tag, const uint8_t *p, unsigned f) {
    const uint8_t *ref = blob_r26_ref + f * FRAME_I420;
    unsigned dy = 0, dcb = 0, dcr = 0;
    for(unsigned y = 0; y < H; y++)
        for(unsigned x = 0; x < W; x++)
            dy += p[y * 128 + x] != ref[y * W + x];
    for(unsigned y = 0; y < H / 2; y++)
        for(unsigned x = 0; x < W / 2; x++) {
            dcb += p[PIC_C_OFF + y * 128 + 2 * x] != ref[Y_BYTES + y * W / 2 + x];
            dcr += p[PIC_C_OFF + y * 128 + 2 * x + 1] != ref[Y_BYTES + Y_BYTES / 4 + y * W / 2 + x];
        }
    t_note("%s: P%d vs ffmpeg frame %d (on the Pi): Y %d Cb %d Cr %d bytes differ", tag, f, f, dy, dcb, dcr);
    return dy + dcb + dcr;
}

// per frame: every slice stopped with reason 7 inside the timeout, on its stop bit, no
// DERR, its MBs counted out (+0x14C 0, +0x13C = its MBs), every VCE load read back equal
typedef struct { unsigned n, done, r7, pos, derr, mbs, pos_derr, load, end7; } slsum_t;

static void sl_sum(const frec_t *r, slsum_t *t) {
    for(unsigned j = 0; j < r->nsl; j++) {
        const slrec_t *q = &r->sl[j];
        int on = q->have_pos && q->spos == q->exp_pos, derr = (q->sstat & DF_H264_SINT_STRM_STAT_DERR) != 0;
        t->n++;
        t->done += q->vdone;
        t->r7 += q->vdone && ((q->vst >> 16) & 0x1F) == 7;
        t->pos += on;
        t->derr += derr;
        t->pos_derr += on && derr;
        t->mbs += q->d14c == 0 && q->d13c == q->nmb;
        t->load += q->load_ok && q->patch_ok;
        t->end7 += q->d124 == 7;
    }
}

static int sl_ok(const slsum_t *t) {
    return t->n == SL_PER_FRAME && t->done == t->n && t->r7 == t->n && t->pos == t->n && t->derr == 0 &&
           t->mbs == t->n && t->load == t->n && t->end7 == t->n;
}

static void sl_print(const char *tag, unsigned f, const frec_t *r) {
    for(unsigned j = 0; j < r->nsl; j++) {
        const slrec_t *q = &r->sl[j];
        t_note("%s: frame %d slice %d: VCE stopped %d, STATUS %x (reason %d); STRM_POS %x stop bit %x (equal %d)",
               tag, f, j, q->vdone, q->vst, (q->vst >> 16) & 0x1F, q->spos, q->exp_pos, q->spos == q->exp_pos);
        t_note("%s: frame %d slice %d: STRM_STAT %x (DERR %d); our program's words: MBs left %d, decoded %d of %d, "
               "end code %d (7 slice end, 5 unsupported), error bits %x; VCE load ok %d", tag, f, j, q->sstat,
               (q->sstat & DF_H264_SINT_STRM_STAT_DERR) != 0, q->d14c, q->d13c, q->nmb, q->d124, q->d128,
               q->load_ok && q->patch_ok);
    }
}

static int power_up(const char *tag) {
    int ok = h264_power_on() == 0;
    h264_pwr_snap_t ps;
    h264_pwr_snap(&ps);
    h264_pwr_note(tag, &ps);
    h264_script_t s;
    h264_script_init(&s);
    h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
    unsigned i_g = h264_s_read(&s, REG(DF_H264_GCKENAB_OFF));
    h264_s_read(&s, REG(DF_H264_GCKENAA_OFF));
    h264_s_read(&s, VCE(DF_H264_VCE_STATUS_OFF));
    print_writes(&s, tag);
    ok = ok && h264_script_run(&s) == 0 && s.fill_ok;
    t_note("%s: power on ok=%d: GCKENAB %x GCKENAA %x VCE STATUS %x", tag, ok, s.res[i_g].value,
           s.res[i_g + 1].value, s.res[i_g + 2].value);
    return ok;
}

static void power_down(const char *tag) {
    int off = h264_power_off();
    t_note("%s: power off rc=%d", tag, off);
}

typedef struct {
    int zero_ok, up, ok[NF], all_ok;
    unsigned nz[NF], nz_all, diff[NF];
    slsum_t ss[NF];
} run_t;

// one run of all 6 frames: frame f into P[f], reference P[f-1]
static void one_run(unsigned ch, int ctl, run_t *r) {
    const char *tag = ctl ? "control" : "decode";
    memset(r, 0, sizeof *r);
    dec_unstarted = ctl;
    t_note("%s run: %s", tag, ctl ? "every write of the decode except the VCE launches (VCE CONTROL RUN never set)" :
                                    "the full sequence");
    r->zero_ok = 1;
    for(unsigned f = 0; f < NF; f++)
        r->zero_ok &= zero_pic(f, tag);
    r->up = power_up(tag);
    int ok = r->up && r->zero_ok;
    r->all_ok = ok;
    for(unsigned f = 0; f < NF && ok; f++) {
        uint32_t tab[NSLOT];
        unsigned ref = f ? f - 1 : 0;
        for(unsigned n = 0; n < NSLOT; n++)
            tab[n] = BUSC(pic[ref]);
        tab[16] = BUSC(pic[f]);
        t_note("%s: frame %d (%c) bus addresses: stream access unit bytes %d..%d, MCI source %x, ring %x..%x", tag,
               f, f ? 'P' : 'I', au_start[f], au_end[f], BUS(sbuf), BUS(ring), BUS(ring) + RING_BYTES - 1);
        t_note("%s: frame %d bus addresses: output P%d luma %x CbCr %x (entry 16); reference P%d luma %x CbCr %x "
               "(entries 0..15%s)", tag, f, f, tab[16], tab[16] + PIC_C_OFF, ref, tab[0], tab[0] + PIC_C_OFF,
               f ? ", OUTPIC map entry 0 = 0" : "; I frame, no reference read");
        frec_t fr;
        r->ok[f] = dec_frame(ch, f, tab, 0, &fr, tag) == 0;
        dev_barrier();
        sl_sum(&fr, &r->ss[f]);
        sl_print(tag, f, &fr);
        r->nz[f] = nz_bytes(pic[f], SEND_BYTES);
        r->nz_all += nz_bytes(pic[f], PIC_BYTES);
        t_note("%s: after frame %d: P%d %d of %d bytes non-zero, crc32 %x; frame ok %d", tag, f, f, r->nz[f],
               SEND_BYTES, our_crc32(pic[f], SEND_BYTES), r->ok[f]);
        if(!ctl)
            r->diff[f] = diff_note(tag, pic[f], f);
        if(!ctl && !r->ok[f])
            ok = 0;
        r->all_ok &= ok;
    }
    power_down(tag);
    // frames not decoded (a stop) are counted with what they hold too
    r->nz_all = 0;
    for(unsigned f = 0; f < NF; f++)
        r->nz_all += nz_bytes(pic[f], PIC_BYTES);
    for(unsigned f = 0; f < NF; f++)
        host_bulk_tx(rec_name[ctl][f], pic[f], SEND_BYTES);
}

void notmain(void) {
    t_begin("R32");
    host_abort_install();
    h264_pwr_snap_t ps;
    h264_pwr_snap(&ps);
    h264_pwr_note("entry", &ps);
    if(!h264_image_up()) {
        t_note("IMAGE domain not up; stopping");
        t_end();
        return;
    }
    uint32_t mask = 0;
    int mrc = host_dma_channels(&mask);
    int ch = host_dma_pick(mask);
    int img = ch > 0 && h264_script_open() == 0;
    t_note("DMA channel %d (mask %x, mailbox rc %d); script program ok=%d", ch, mask, mrc, img);
    if(!img) {
        t_end();
        return;
    }
    // ---- our VCE program as built (gen/vceown-r32-dec.h) and as it is in this image
    uint32_t pcrc = our_crc32(vceown_r32_dec_prog, OWN(PROG_LEN)), dcrc = our_crc32(vceown_r32_dec_data, OWN(DATA_LEN));
    t_note("our VCE program vce/src/r32-dec.vasm: built %d bytes crc32 %x, data image %d bytes at +%x crc32 %x; "
           "in this image: crc32 %x / %x (equal %d / %d); entry %x", OWN(PROG_LEN), OWN(PROG_CRC32), OWN(DATA_LEN),
           OWN(DATA_OFF), OWN(DATA_CRC32), pcrc, dcrc, pcrc == OWN(PROG_CRC32), dcrc == OWN(DATA_CRC32), OWN(ENTRY));
    t_note("files still extracted from start.elf loaded by this program: none (dec-prog and dec-data are not "
           "loaded; our program and its data image replace both)");
    uint32_t scrc = our_crc32(STREAM, STREAM_SIZE), rcrc = our_crc32(blob_r26_ref, BLOB_R26_REF_SIZE);
    t_note("stream: embedded %s, %d bytes crc32 %x (file %d bytes crc32 %x, equal=%d)", STREAM_FILE, STREAM_SIZE,
           scrc, BLOB_R26_IP_SIZE, BLOB_R26_IP_CRC32, scrc == BLOB_R26_IP_CRC32);
    t_note("ffmpeg's decode streams/r26-ip-128x64.i420 embedded for the Pi-side compare: %d bytes crc32 %x (file %x, "
           "equal=%d)", BLOB_R26_REF_SIZE, rcrc, BLOB_R26_REF_CRC32, rcrc == BLOB_R26_REF_CRC32);
    int parsed = scrc == BLOB_R26_IP_CRC32 && rcrc == BLOB_R26_REF_CRC32 && dec_prepare() == 0 && nfrm == NF;
    for(unsigned f = 0; parsed && f < NF; f++)
        parsed &= frm_n[f] == SL_PER_FRAME && (slc[frm_first[f]].nal_type == 5) == (f == 0);
    if(!parsed) {
        t_note("stream crc or parse failed (%d frames); stopping", nfrm);
        h264_script_close();
        t_end();
        return;
    }
    for(unsigned f = 0; f < NF; f++)
        t_note("our buffers: P%d ARM %x (%d bytes)", f, (uint32_t)pic[f], PIC_BYTES);

    static run_t rr[2];
    run_t *ra = &rr[0], *rc = &rr[1];
    loads.all_eq = 1;
    one_run(ch, 1, rc);
    loads_t lc = loads;
    loads.n = loads.ok = 0;
    loads.all_eq = 1;
    one_run(ch, 0, ra);

    // ---- R32.vce_load control: the codec is powered off now; the same DMA read-back, no copy
    h264_own_rb_t rb;
    int rb_rc = h264_vce_own_readback(ch, OWN(PROG_LEN), OWN(DATA_OFF), OWN(DATA_LEN), &rb);
    int vctl_ok = rb_rc == 0 && rb.prog_crc != OWN(PROG_CRC32) && rb.data_crc != OWN(DATA_CRC32) &&
                  rb.prog_dead == OWN(PROG_LEN) / 4 && rb.data_dead == OWN(DATA_LEN) / 4;
    t_note("R32.vce_load: codec off: read-back program %d bytes crc32 %x (word 0 %x, %d of %d words 0xDEADBEEF), "
           "data image crc32 %x (word 0 %x, %d of %d words 0xDEADBEEF), dma ok %d", OWN(PROG_LEN), rb.prog_crc,
           rb.prog_w0, rb.prog_dead, OWN(PROG_LEN) / 4, rb.data_crc, rb.data_w0, rb.data_dead, OWN(DATA_LEN) / 4,
           rb.dma_ok);
    int vpos_ok = pcrc == OWN(PROG_CRC32) && dcrc == OWN(DATA_CRC32) && loads.n == NF * SL_PER_FRAME &&
                  loads.ok == loads.n && loads.all_eq;
    t_note("R32.vce_load: our program %d bytes crc32 %x (built %x), data image crc32 %x (built %x); %d loads read "
           "back equal %d (last %x / %x); control-run loads ok %d of %d", OWN(PROG_LEN), pcrc, OWN(PROG_CRC32), dcrc,
           OWN(DATA_CRC32), loads.n, loads.all_eq, loads.last_rb, loads.last_rbd, lc.ok, lc.n);
    t_check("R32.vce_load", vpos_ok && vctl_ok, "prog %x data %x; %d loads read back equal %d; no extracted file; "
            "codec off all 0xDEADBEEF %d", pcrc, dcrc, loads.n, loads.all_eq, vctl_ok);
    t_fact("h264.vce.prog_mem.offset", "R32.vce_load", vpos_ok, rb.prog_dead == OWN(PROG_LEN) / 4, "%x-%d-loads",
           loads.last_rb, loads.n);
    t_fact("h264.vce.data_mem.offset", "R32.vce_load", vpos_ok, rb.data_dead == OWN(DATA_LEN) / 4, "%x-%d-loads",
           loads.last_rbd, loads.n);

    // ---- R32.decode
    unsigned fr_ok = 0, nz_min = 0xFFFFFFFF, dsum = 0;
    for(unsigned f = 0; f < NF; f++) {
        int ok = ra->ok[f] && sl_ok(&ra->ss[f]);
        fr_ok += ok;
        if(ra->nz[f] < nz_min)
            nz_min = ra->nz[f];
        dsum += ra->diff[f];
        t_note("decode frame %d: %d slices, reason 7 %d, on stop bit %d, DERR %d, MBs out %d, end code 7 %d, VCE loads "
               "ok %d: %s; Pi-side diff vs ffmpeg %d bytes", f, ra->ss[f].n, ra->ss[f].r7, ra->ss[f].pos,
               ra->ss[f].derr, ra->ss[f].mbs, ra->ss[f].end7, ra->ss[f].load, ok ? "ok" : "NOT ok", ra->diff[f]);
    }
    int pos_ok = ra->up && ra->zero_ok && ra->all_ok && fr_ok == NF && nz_min > 0;
    int ctl_ok = rc->up && rc->zero_ok && rc->nz_all == 0;
    t_check("R32.decode", pos_ok && ctl_ok, "zeroed %d; frames all slices r7/stop bit/no DERR/MBs/end 7: %d of %d; "
            "min nz %d; Pi diff %d; control zeroed %d nz %d", ra->zero_ok, fr_ok, NF, nz_min, dsum, rc->zero_ok,
            rc->nz_all);
    const char *f_dec[] = { "soc.h264.power_on_sequence", "h264.regmap.table", "h264.decsd.pictbase.offset",
                            "h264.dec.complete_sequence", "vpu.alias.l2_coherent" };
    for(unsigned i = 0; i < sizeof f_dec / sizeof f_dec[0]; i++)
        t_fact(f_dec[i], "R32.decode", pos_ok, ctl_ok, "%d-of-%d-frames", fr_ok, NF);
    // the stripe word never enters an address in a one-column (W = 128) picture (R27, R28)
    t_fact("h264.decsd.stripe.offset", "R32.decode", pos_ok, W > 128 && ctl_ok, "written-W%d-not-sensitive", W);
    unsigned pd = 0, pdo = 0;
    for(unsigned f = 0; f < NF; f++) {
        pd += ra->ss[f].pos_derr;
        pdo += ra->ss[f].pos;
    }
    t_fact("h264.sint.strm_stat.derr", "R32.decode", pd == 0, pos_ok && ctl_ok && pdo > 0, "%d-DERR-on-%d-clean-slices",
           pd, pdo);
    t_note("R32.byte_match laptop: tools/check-decode.py --r32 --log LOG --facts h264.regmap.table");
    h264_script_close();
    h264_pwr_snap(&ps);
    h264_pwr_note("exit", &ps);
    t_end();
}
