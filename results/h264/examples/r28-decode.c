// R28: final decode.  The embedded 6-frame 128x64 libx264 stream (IDR + 5 P, constrained
// baseline, one reference, one slice per MB row: code/streams/r26-ip-128x64.h264, command
// r26-ip-128x64.cmd.txt, ffprobe r26-ip-128x64.ffprobe.txt, ffmpeg's decode
// r26-ip-128x64.i420) decoded by the codec hardware driven only by our code: R27's
// sequence (r27-dec-seq.h: R24's per-slice launches, the P launch values from R26, the
// SINT OUTPIC map with map entry 0 = table entry 0), the decoder VCE program and data from
// start.elf under the VCE microcode ruling (code/vce/dec-prog.bin, dec-data.bin;
// CRC-checked, DMA-copied and read back before every slice), every register write done
// and printed by our VPU script program.  Frame f goes into its own picture P[f]; for
// f > 0, table entries 0..15 are P[f-1] (the reference, R27.ref_slot: entry 0) and entry
// 16 is P[f] (the output, R27-20261123-164138).  No firmware codec service: the mailbox
// only locks GPU memory and runs our VPU program.  Two runs, each after its own power-up:
//   control (first): every write of the decode except the VCE launches (R28_UNSTARTED);
//            the 6 picture buffers must stay all zero (BULK r28_ctl_f0..f5)
//   decode:  the full sequence; BULK r28_f0..f5
//   then the codec is powered off and the VCE memories read back by DMA (the vce_load
//   control; last in the program, LESSONS: a codec-off read upsets the mailbox afterwards).
//   R28.stream     the embedded stream's name, length and CRC32 against the file's
//   R28.vce_load   source and read-back CRCs equal on every load; codec off: 0xDEADBEEF
//   R28.decode     zero confirmed (word reads); per slice: stopped in the timeout (reason 7),
//                  STRM_POS on the rbsp_stop_one_bit, no DERR, MBs counted out; control zero
//   R28.byte_match tools/check-decode.py --r28 on this log (laptop)
//   R28.image_clean the make (elf-runs.py --strict) and pi-install
#include "host.h"
#include "host-facts.h"
#include "host-dma.h"
#include "dtest.h"
#include "device-facts.h"
#include "h264-power.h"
#include "h264-script.h"
#include "h264-enc.h"
#include "h264-dec.h"
#include "vce-dec-prog.h"
#include "vce-dec-data.h"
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

#define R28_UNSTARTED 1
#define MCI_TAIL_PAD  4u            // R28-20261123-172541: frame 2's 144-byte access unit lost its last NAL
static int dec_unstarted;
#include "r27-dec-seq.h"

// each picture on its own 4 KiB boundary: the codec drops the low 12 bits of a picture base
// (R28-20261123-172541: P1 at 0x31800 decoded wrong where the ARM reads it, while frame 2,
// whose reference was 'P1', came out right)
#define PIC_STRIDE   ((PIC_BYTES + 0xFFFu) & ~0xFFFu)
static uint8_t pic[NF][PIC_STRIDE] __attribute__((aligned(4096)));
static const char *rec_name[2][NF] = {
    { "r28_f0", "r28_f1", "r28_f2", "r28_f3", "r28_f4", "r28_f5" },
    { "r28_ctl_f0", "r28_ctl_f1", "r28_ctl_f2", "r28_ctl_f3", "r28_ctl_f4", "r28_ctl_f5" },
};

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
typedef struct { unsigned n, done, r7, pos, derr, mbs, pos_derr, load; } slsum_t;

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
    }
}

static int sl_ok(const slsum_t *t) {
    return t->n == SL_PER_FRAME && t->done == t->n && t->r7 == t->n && t->pos == t->n && t->derr == 0 &&
           t->mbs == t->n && t->load == t->n;
}

static void sl_print(const char *tag, unsigned f, const frec_t *r) {
    for(unsigned j = 0; j < r->nsl; j++) {
        const slrec_t *q = &r->sl[j];
        t_note("%s: frame %d slice %d: VCE stopped %d, STATUS %x (reason %d); STRM_POS %x stop bit %x (equal %d)",
               tag, f, j, q->vdone, q->vst, (q->vst >> 16) & 0x1F, q->spos, q->exp_pos, q->spos == q->exp_pos);
        t_note("%s: frame %d slice %d: STRM_STAT %x (DERR %d); MBs left %d, issued %d of %d; VCE load ok %d", tag, f,
               j, q->sstat, (q->sstat & DF_H264_SINT_STRM_STAT_DERR) != 0, q->d14c, q->d13c, q->nmb,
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
    h264_dec_load_t ld;
    int ld_ok;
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
    if(r->up) {
        // the first VCE load, recorded for R28.vce_load (dec_frame loads again before every slice)
        r->ld_ok = h264_dec_vce_load(ch, &r->ld) == 0;
    }
    int ok = r->up && r->zero_ok && r->ld_ok;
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
    t_begin("R28");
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

    // ---- R28.stream
    uint32_t scrc = our_crc32(STREAM, STREAM_SIZE), rcrc = our_crc32(blob_r26_ref, BLOB_R26_REF_SIZE);
    t_note("stream: embedded %s, %d bytes crc32 %x (file %d bytes crc32 %x, equal=%d)", STREAM_FILE, STREAM_SIZE,
           scrc, BLOB_R26_IP_SIZE, BLOB_R26_IP_CRC32, scrc == BLOB_R26_IP_CRC32);
    t_note("ffmpeg's decode streams/r26-ip-128x64.i420 embedded for the Pi-side compare: %d bytes crc32 %x (file %x, "
           "equal=%d)", BLOB_R26_REF_SIZE, rcrc, BLOB_R26_REF_CRC32, rcrc == BLOB_R26_REF_CRC32);
    int parsed = scrc == BLOB_R26_IP_CRC32 && rcrc == BLOB_R26_REF_CRC32 && dec_prepare() == 0 && nfrm == NF;
    for(unsigned f = 0; parsed && f < NF; f++)
        parsed &= frm_n[f] == SL_PER_FRAME && (slc[frm_first[f]].nal_type == 5) == (f == 0);
    t_check("R28.stream", parsed, "%s: %d bytes crc32 %x, file's %x (equal %d); %d frames of %d slices, "
            "frame 0 IDR then P", STREAM_FILE, STREAM_SIZE, scrc, BLOB_R26_IP_CRC32, scrc == BLOB_R26_IP_CRC32,
            nfrm, SL_PER_FRAME);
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
    one_run(ch, 1, rc);
    one_run(ch, 0, ra);

    // ---- R28.vce_load control: the codec is powered off now; the same DMA read-back
    h264_dec_rb_t rb;
    int rb_rc = h264_dec_vce_readback(ch, &rb);
    int vctl_ok = rb_rc == 0 && rb.prog_crc != VCE_DEC_PROG_CRC32 && rb.data_crc != VCE_DEC_DATA_CRC32 &&
                  rb.prog_dead == VCE_DEC_PROG_LEN / 4 && rb.data_dead == VCE_DEC_DATA_LEN / 4;
    unsigned nload = 0, nload_ok = 0;
    for(unsigned f = 0; f < NF; f++) {
        nload += ra->ss[f].n;
        nload_ok += ra->ss[f].load;
    }
    int vpos_ok = ra->ld_ok && ra->ld.src_ok && ra->ld.dma_ok && ra->ld.prog_ok && ra->ld.data_ok &&
                  nload == NF * SL_PER_FRAME && nload_ok == nload;
    t_note("R28.vce_load: codec off: read-back %x/%x, 0xDEADBEEF words %d/%d of %d/%d", rb.prog_crc, rb.data_crc,
           rb.prog_dead, rb.data_dead, VCE_DEC_PROG_LEN / 4, VCE_DEC_DATA_LEN / 4);
    t_check("R28.vce_load", vpos_ok && vctl_ok,
            "source crc32 %x/%x, read-back %x/%x (recorded %x/%x); per-slice reloads equal %d of %d; codec off "
            "all 0xDEADBEEF, not equal %d", ra->ld.fw_prog_crc, ra->ld.fw_data_crc, ra->ld.rb_prog_crc,
            ra->ld.rb_data_crc, VCE_DEC_PROG_CRC32, VCE_DEC_DATA_CRC32, nload_ok, nload, vctl_ok);
    t_fact("h264.vce.prog_mem.offset", "R28.vce_load", ra->ld.prog_ok, rb.prog_dead == VCE_DEC_PROG_LEN / 4, "%x",
           ra->ld.rb_prog_crc);
    t_fact("h264.vce.data_mem.offset", "R28.vce_load", ra->ld.data_ok, rb.data_dead == VCE_DEC_DATA_LEN / 4, "%x",
           ra->ld.rb_data_crc);

    // ---- R28.decode
    unsigned fr_ok = 0, nz_min = 0xFFFFFFFF, dsum = 0;
    for(unsigned f = 0; f < NF; f++) {
        int ok = ra->ok[f] && sl_ok(&ra->ss[f]);
        fr_ok += ok;
        if(ra->nz[f] < nz_min)
            nz_min = ra->nz[f];
        dsum += ra->diff[f];
        t_note("decode frame %d: %d slices, reason 7 %d, on stop bit %d, DERR %d, MBs out %d, VCE loads ok %d: %s; "
               "Pi-side diff vs ffmpeg %d bytes", f, ra->ss[f].n, ra->ss[f].r7,
               ra->ss[f].pos, ra->ss[f].derr, ra->ss[f].mbs, ra->ss[f].load, ok ? "ok" : "NOT ok", ra->diff[f]);
    }
    int pos_ok = ra->up && ra->zero_ok && ra->all_ok && fr_ok == NF && nz_min > 0;
    int ctl_ok = rc->up && rc->zero_ok && rc->ld_ok && rc->nz_all == 0;
    t_check("R28.decode", pos_ok && ctl_ok,
            "6 buffers zero-confirmed %d; frames with every slice reason 7 on its stop bit, no DERR, MBs out: %d "
            "of %d; min non-zero bytes %d; Pi diff vs ffmpeg %d; control: zero-confirmed %d, non-zero %d",
            ra->zero_ok, fr_ok, NF, nz_min, dsum, rc->zero_ok, rc->nz_all);
    const char *f_dec[] = { "soc.h264.power_on_sequence", "h264.regmap.table", "h264.mainctl.offset",
                            "h264.mainctl.rst_mask", "h264.sint.base_offset", "h264.decsd.pictbase.offset",
                            "h264.dec.complete_sequence", "vpu.alias.l2_coherent" };
    for(unsigned i = 0; i < sizeof f_dec / sizeof f_dec[0]; i++)
        t_fact(f_dec[i], "R28.decode", pos_ok, ctl_ok, "%d-of-%d-frames", fr_ok, NF);
    // the stripe word (column height) never enters an address in a one-column (W = 128) picture
    // (R27 lessons): the decode can't test it, so its verdict is left INCONCLUSIVE
    t_fact("h264.decsd.stripe.offset", "R28.decode", pos_ok, W > 128 && ctl_ok, "written-W%d-not-sensitive", W);
    unsigned pd = 0, pdo = 0;
    for(unsigned f = 0; f < NF; f++) {
        pd += ra->ss[f].pos_derr;
        pdo += ra->ss[f].pos;
    }
    t_fact("h264.sint.strm_stat.derr", "R28.decode", pd == 0, pos_ok && ctl_ok && pdo > 0, "%d-DERR-on-%d-clean-slices",
           pd, pdo);
    t_fact("h264.sint.dma_len.offset", "R28.decode", pos_ok, ctl_ok, "%d-slices-on-stop-bit", pdo);
    t_note("R28.byte_match laptop: tools/check-decode.py --r28 --log LOG --facts h264.regmap.table");
    h264_script_close();
    h264_pwr_snap(&ps);
    h264_pwr_note("exit", &ps);
    t_end();
}
