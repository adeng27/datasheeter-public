// R27: our decoder sequence for a multi-frame IDR + P stream (included by
// r27-decode-ip.c).  R24's accepted per-slice sequence (r22-dec-seq.h with R24's
// settings: one VCE launch per slice, slice 0 first in every frame, SINT DMA
// length = the NAL's bytes, in-patch +0x130 = the first MB's deblocking edges,
// the VCE program and data reloaded before every slice), without the experiment
// branches, run once per frame into the picture the caller's table names:
//   - every slice NAL of the stream parsed (IDR type 5 and non-IDR type 1, H.264
//     7.3.3 for nal_ref_idc != 0, baseline, no reordering/MMCO in this stream:
//     the parser stops on one);
//   - the picture-base table written from the caller's 17 entries
//     (vcfw.dec.picture_slot_setup), stripe words for all three groups;
//   - P slices launched with what the firmware's own decode of this stream had
//     in the P launches and not in the I ones (R26-20261123-161542, dec-trace-diff
//     --r26: "row r I/P"): VCE r2 0xB10 -> 0x14B10 (bits 16, 14), in-patch
//     +0x120 5 -> 8, +0x154 0 -> 5, +0x158 3, +0x15C 0x19 -> 0x1E, +0x1A4 0 -> -1,
//     +0x1B0 0x2B14 -> 0x16B18, +0x1B8 -1 -> 0.  Our choice: the I values stay R24's.
// No firmware codec service: the mailbox only locks GPU memory and runs our VPU
// script program.

#define RING_BYTES   32768u          // our choice: the MCI write pointer runs on across submits in one
                                     // power-up and stops at the high-water mark (R27-20261123-163726: the
                                     // 10th frame of the ref_slot loop got an empty 8 KiB ring)
#define TOPCTX_BYTES 0x36C0u         // "h264_top_context", 0x36B0 bytes, 64-aligned (VPU 0x0ED1D1EC)
#define MBINFO_BYTES 8192u           // per-MB info, 160 bytes per MB (VPU 0x0ED0EBAE notes; 32 MBs)
#define LOWRAM_BYTES 0x8000u
#define MBI_OFF      0x148u          // R21: the firmware's +0x190 pointer ends in 0x148 (our choice to copy)
#define MBI_GAP      0xC8u           // +0x18C - +0x190 (R21)
#define MAINCTL_V    (((unsigned)sh.chroma_qp_off & 0x1Fu) << 16)   // QPC_OFFSET (R21 0x1E0000)
#define VCE_R2_I     0xB10u          // R21: VCE r2 pre-launch, I slices
#define VCE_R2_P     0x14B10u        // R26: firmware P launches 0x14B1x where I had 0xB1x
#define ST_CLO_BUS   0x7E003004u
#define GCKENAA_DEC  0x0C1CDDF1u     // R21
#define GCKENAB_DEC  0x1u            // R21
#ifndef WPRD_CTL_V
#define WPRD_CTL_V   0u
#endif
#ifndef VCC_TOPBITS
#define VCC_TOPBITS  DF_VPU_ALIAS_L2_COHERENT
#endif
// zero bytes the MCI source gets after the access unit, at least (R28: with an access unit of
// a multiple of 16 bytes and no zero tail, its last NAL never reached the ring,
// R28-20261123-172541 slice 11; R27's frames 0/1 had 4/8 bytes of tail and worked)
#ifndef MCI_TAIL_PAD
#define MCI_TAIL_PAD 0u
#endif
#define NSLC_MAX     24u             // slice NALs in the stream (6 frames x 4 rows)
#define NFRM_MAX     6u
#define SL_PER_FRAME 4u

static uint8_t  ring[RING_BYTES] __attribute__((aligned(4096)));
static uint8_t  topctx[TOPCTX_BYTES] __attribute__((aligned(4096)));
static uint8_t  mbinfo[MBINFO_BYTES] __attribute__((aligned(4096)));
static uint32_t patch120[0x28 / 4], patch148[0x88 / 4], patch1d4[0x84 / 4], patch258[0x18C / 4];
static uint8_t  lowsave[LOWRAM_BYTES];
static uint8_t  sbuf[4096] __attribute__((aligned(4096)));   // MCI source copy (one access unit)
static int      quiet;               // 1: the register and VCE-data writes are not printed
// set-up words an experiment may vary (defaults: R27's values)
static uint32_t dec_gck_a = GCKENAA_DEC, dec_gck_b = GCKENAB_DEC, dec_vcc_top = VCC_TOPBITS, dec_vcc_fme = 0x700,
                dec_vcc_ntl = 0, dec_vcc_setup = 18;
// SINT OPIC_MEM +0xCC0..+0xCFC (Kona RDB) for P slices: what the firmware's P path leaves there
// (R26-20261123-161542 p0.after-f1..f5: 8 words 0, then 8 words 0xFFFFFFFF; after the IDR frame
// it still holds its power-up words, so I slices don't write it).  Written as 0x0ED11E66..
// 0x0ED11EAA does: +0xC64 |= 1, the 16 words, +0xC64 &= ~1, the 16 words again.  Read as the
// reference list (entry 0 = table entry 0); dec_opic_on = 0 leaves it out (R27 attempt 1)
static uint32_t dec_opic[16] = { 0, 0, 0, 0, 0, 0, 0, 0, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u };
static int      dec_opic_on = 1;

static struct {
    unsigned wmb, hmb, log2_fn, poc_type, log2_poc, dbf_present, entropy;
    int pic_init_qp, chroma_qp_off;
} sh;

typedef struct {
    unsigned nal_off, nal_len, nal_type, frame, first_mb, slice_type, frame_num, hdr_bits, disable_dbf;
    int qp_delta, qp;
    uint32_t peek;
} slc_t;
static slc_t slc[NSLC_MAX];
static unsigned nslc, nfrm, frm_first[NFRM_MAX], frm_n[NFRM_MAX], au_start[NFRM_MAX], au_end[NFRM_MAX];

// per slice of the last frame decoded
typedef struct {
    int vdone, have_pos, patch_ok, load_ok;
    uint32_t vst, spos, sstat, d124, d128, d13c, d14c, peek;
    unsigned ring_off, exp_pos, nmb;
} slrec_t;
typedef struct {
    int ok, script_ok, mci_ok;
    unsigned nsl, lowdiff;
    uint32_t mainctl_poll;
    slrec_t sl[SL_PER_FRAME];
} frec_t;

// ---- bit reader over the raw NAL bytes (no 00 00 03 in this stream's slice headers)
static const uint8_t *bp;
static unsigned bpos;
static unsigned u(unsigned n) {
    unsigned v = 0;
    while(n--) {
        v = (v << 1) | ((bp[bpos >> 3] >> (7 - (bpos & 7))) & 1);
        bpos++;
    }
    return v;
}
static unsigned ue(void) {
    unsigned z = 0;
    while(!u(1) && z < 31)
        z++;
    return (1u << z) - 1 + u(z);
}
static int se(void) {
    unsigned k = ue();
    return k & 1 ? (int)((k + 1) / 2) : -(int)(k / 2);
}

// the NAL units of the stream, in order: calls <f> with offset (header byte) and length
static unsigned nal_list(unsigned *off, unsigned *len, unsigned max) {
    const uint8_t *d = STREAM;
    unsigned n = STREAM_SIZE, s = 0, k, c = 0;
    for(k = 0; k + 3 < n; k++)
        if(d[k] == 0 && d[k + 1] == 0 && d[k + 2] == 1) {
            if(s && c < max) {
                unsigned e = k;
                while(e > s && d[e - 1] == 0)
                    e--;
                off[c] = s;
                len[c++] = e - s;
            }
            s = k + 3;
        }
    if(s && c < max) {
        off[c] = s;
        len[c++] = n - s;
    }
    return c;
}

// slice header (7.3.3) for nal_ref_idc != 0, single PPS, baseline, no FMO: into <x>
static int parse_slice(slc_t *x) {
    bp = STREAM + x->nal_off; bpos = 8;
    x->nal_type = bp[0] & 31;
    x->first_mb = ue();
    x->slice_type = ue();
    ue();                            // pic_parameter_set_id
    x->frame_num = u(sh.log2_fn);
    if(x->nal_type == 5)
        ue();                        // idr_pic_id
    if(sh.poc_type == 0)
        u(sh.log2_poc);
    unsigned st = x->slice_type % 5;
    if(st == 0) {                    // P
        if(u(1))                     // num_ref_idx_active_override_flag
            ue();
        if(u(1))                     // ref_pic_list_modification_flag_l0: not in this stream
            return -1;
    }
    if(x->nal_type == 5)
        u(2);                        // no_output_of_prior_pics, long_term_reference
    else if(u(1))                    // adaptive_ref_pic_marking_mode_flag: not in this stream
        return -1;
    x->qp_delta = se();
    x->qp = sh.pic_init_qp + x->qp_delta;
    x->disable_dbf = 0;
    if(sh.dbf_present) {
        x->disable_dbf = ue();
        if(x->disable_dbf != 1) {
            se();
            se();
        }
    }
    x->hdr_bits = bpos;
    x->peek = u(32);                 // the next 32 bits (past the NAL end for a short slice)
    return 0;
}

static int dec_prepare(void) {
    static unsigned no[64], nl[64];
    unsigned nn = nal_list(no, nl, 64), so = 0, po = 0;
    for(unsigned k = 0; k < nn; k++) {
        unsigned t = STREAM[no[k]] & 31;
        if(t == 7 && !so)
            so = no[k];
        if(t == 8 && !po)
            po = no[k];
    }
    if(!so || !po)
        return -1;
    // SPS (7.3.2.1.1), baseline: no chroma_format / scaling fields
    bp = STREAM + so; bpos = 8;
    unsigned prof = u(8);
    u(16); ue();
    sh.log2_fn = ue() + 4;
    sh.poc_type = ue();
    if(sh.poc_type == 0)
        sh.log2_poc = ue() + 4;
    else if(sh.poc_type == 1)
        return -1;
    unsigned nref = ue();
    u(1);
    sh.wmb = ue() + 1;
    sh.hmb = ue() + 1;
    unsigned fmo = u(1);
    // PPS (7.3.2.2)
    bp = STREAM + po; bpos = 8;
    ue(); ue();
    sh.entropy = u(1);
    u(1);
    unsigned nsg = ue();
    ue(); ue();
    unsigned wp = u(1);
    u(2);
    sh.pic_init_qp = 26 + se();
    se();
    sh.chroma_qp_off = se();
    sh.dbf_present = u(1);
    t_note("parse: SPS profile %d, %dx%d MBs, max_num_ref_frames %d, frame_mbs_only %d, log2_max_frame_num %d, "
           "poc type %d; PPS entropy %d, slice groups %d, weighted_pred %d, pic_init_qp %d, chroma_qp_offset %d, "
           "deblocking control %d", prof, sh.wmb, sh.hmb, nref, fmo, sh.log2_fn, sh.poc_type, sh.entropy, nsg + 1,
           wp, sh.pic_init_qp, sh.chroma_qp_off, sh.dbf_present);
    if(sh.wmb * 16 != W || sh.hmb * 16 != H || !fmo || sh.entropy || nsg || wp)
        return -1;
    // every slice NAL; a new frame starts at first_mb 0
    nslc = nfrm = 0;
    for(unsigned k = 0; k < nn && nslc < NSLC_MAX; k++) {
        unsigned t = STREAM[no[k]] & 31;
        if(t != 1 && t != 5)
            continue;
        slc_t *x = &slc[nslc];
        x->nal_off = no[k];
        x->nal_len = nl[k];
        if((STREAM[no[k]] >> 5) == 0 || parse_slice(x))
            return -1;
        if(x->first_mb == 0) {
            if(nfrm == NFRM_MAX)
                break;
            frm_first[nfrm] = nslc;
            frm_n[nfrm++] = 0;
        }
        if(!nfrm || frm_n[nfrm - 1] == SL_PER_FRAME)
            return -1;
        x->frame = nfrm - 1;
        frm_n[nfrm - 1]++;
        t_note("parse: slice %d: frame %d, NAL type %d at stream byte %d, %d bytes, first_mb %d, slice_type %d, "
               "frame_num %d, QP %d, disable_dbf %d, slice data at NAL bit %d", nslc, x->frame, t, x->nal_off,
               x->nal_len, x->first_mb, x->slice_type, x->frame_num, x->qp, x->disable_dbf, x->hdr_bits);
        nslc++;
    }
    // access units, fed to the MCI one per frame as the firmware does (R26): frame 0 from the
    // stream start (SPS, PPS, SEI), frame f from the start code of its first slice, each up to
    // the next frame's (R27-20261123-163454: with the whole stream in one MCI submit the
    // first P slice never appeared in the ring)
    for(unsigned f = 0; f < nfrm; f++) {
        unsigned b = slc[frm_first[f]].nal_off - 3;
        while(f && b && STREAM[b - 1] == 0)
            b--;
        au_start[f] = f ? b : 0;
        if(f)
            au_end[f - 1] = b;
    }
    if(nfrm)
        au_end[nfrm - 1] = STREAM_SIZE;
    for(unsigned f = 0; f < nfrm; f++)
        t_note("parse: frame %d access unit: stream bytes %d..%d (%d bytes)", f, au_start[f], au_end[f],
               au_end[f] - au_start[f]);
    t_note("parse: %d slices in %d frames; ring bus %x..%x, top context bus %x (%d bytes), MB info bus %x (%d bytes)",
           nslc, nfrm, BUS(ring), BUS(ring) + RING_BYTES - 1, BUS(topctx), TOPCTX_BYTES, BUS(mbinfo), MBINFO_BYTES);
    return 0;
}

// in-patch blocks for slice <k> (vcfw.dec.vce.launch: data +0x120 0x28 bytes, +0x148 0x88,
// +0x1D4 0x84, +0x258 0x18C).  I: R24's launch values; P: the R26 deltas named above.
static void slice_patch(unsigned k) {
    const slc_t *x = &slc[k];
    unsigned nmb = sh.wmb * sh.hmb, f = x->frame;
    unsigned end = k + 1 < frm_first[f] + frm_n[f] ? slc[k + 1].first_mb : nmb, n = end - x->first_mb;
    int p = x->slice_type % 5 == 0;
    const uint32_t p120[10] = { p ? 8 : 5, x->first_mb % sh.wmb, x->first_mb / sh.wmb, 0,
                                2u | (x->first_mb / sh.wmb ? 4u : 0) | (x->first_mb % sh.wmb ? 8u : 0),
                                0, 0xFFFFFFFF, 0, 0, 0 };
    const uint32_t p148[34] = { 7, n, nmb, p ? 5 : 0, p ? 3 : 0, p ? 0x1E : 0x19, 0x200, 0, 0xFFFFFFFF,
                                0x2222, 0xE, 0xE, 0x1000, 0x1000, 0x722, x->qp, x->nal_len * 8 - x->hdr_bits,
                                BUSC(mbinfo) + MBI_OFF + MBI_GAP + x->first_mb * 0xA0u,
                                BUSC(mbinfo) + MBI_OFF + x->first_mb * 0xA0u, 0x50, 0, 0, 0, p ? 0xFFFFFFFF : 0,
                                0, 0, p ? 0x16B18 : 0x2B14, n / sh.wmb - 1, p ? 0 : 0xFFFFFFFF, 0, 0, nmb,
                                BUS(topctx), 1 };
    memcpy(patch120, p120, sizeof patch120);
    memcpy(patch148, p148, sizeof patch148);
    memset(patch1d4, 0, sizeof patch1d4);
    memset(patch258, 0, sizeof patch258);
}

static void print_patch(const char *tag, unsigned off, const uint32_t *w, unsigned len) {
    if(quiet)
        return;
    for(unsigned k = 0; k < len / 4; k += 6) {
        printk("%s VCE-data write", tag);
        for(unsigned j = k; j < k + 6 && j < len / 4; j++)
            printk(" +%x=%x", off + 4 * j, w[j]);
        printk("\n");
    }
}

static void print_writes(const h264_script_t *s, const char *tag) {
    if(!quiet)
        h264_enc_print_writes(s, tag);
}

// R31: a program that defines DEC_OWN_LOAD loads its own VCE program and parameters instead
// (launch PC DEC_ENTRY_PC, the four words read after each slice at DEC_STAT_W0..W3)
#ifndef DEC_ENTRY_PC
#define DEC_ENTRY_PC 0x9A4u           // vcfw.dec.vce.descriptor entry
#define DEC_STAT_W0  0x124u
#define DEC_STAT_W1  0x128u
#define DEC_STAT_W2  0x13Cu
#define DEC_STAT_W3  0x14Cu
#endif
#ifdef DEC_OWN_LOAD
static int DEC_OWN_LOAD(unsigned ch, unsigned k, slrec_t *q, const char *tag);
#endif
static int load_patch(unsigned ch, unsigned k, slrec_t *q, const char *tag) {
#ifdef DEC_OWN_LOAD
    return DEC_OWN_LOAD(ch, k, q, tag);
#endif
    h264_dec_load_t ld;
    memset(&ld, 0, sizeof ld);
    slice_patch(k);
    q->load_ok = h264_dec_vce_load(ch, &ld) == 0 && ld.prog_ok && ld.data_ok;
    q->patch_ok = h264_dec_vce_patch(ch, 0x120, patch120, sizeof patch120) == 0 &&
                  h264_dec_vce_patch(ch, 0x148, patch148, sizeof patch148) == 0 &&
                  h264_dec_vce_patch(ch, 0x1D4, patch1d4, sizeof patch1d4) == 0 &&
                  h264_dec_vce_patch(ch, 0x258, patch258, sizeof patch258) == 0;
    print_patch(tag, 0x120, patch120, sizeof patch120);
    print_patch(tag, 0x148, patch148, sizeof patch148);
    print_patch(tag, 0x1D4, patch1d4, sizeof patch1d4);
    print_patch(tag, 0x258, patch258, sizeof patch258);
    return q->load_ok && q->patch_ok ? 0 : -1;
}

static unsigned nz_ring(void) {
    unsigned c = 0;
    for(unsigned o = 0; o < RING_BYTES; o++)
        c += ring[o] != 0;
    return c;
}

static void gck(h264_script_t *s, int dec) {
    h264_s_write(s, REG(DF_H264_GCKENAA_OFF), dec ? dec_gck_a : DF_H264_GCKENAA_VALID_MASK);
    h264_s_write(s, REG(DF_H264_GCKENAB_OFF), dec ? dec_gck_b : 0xFFF);
}

static void sint_reset(h264_script_t *s) {
    h264_s_write(s, REG(DF_H264_SINT_STRM_STAT_OFF), 0x10300);
    h264_s_poll(s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 16, 0, POLL_LIMIT);
}

// the picture-base table (vcfw.dec.picture_slot_setup): entry n luma = tab[n], chroma =
// tab[n] + PIC_C_OFF; stripe word of each group = (p << 16) | (p << 2) | 1 unless
// <stripe_off> has the group's bit set (then 0)
static void table_writes(h264_script_t *s, const uint32_t *tab, unsigned stripe_off) {
    uint32_t st = (PIC_P << 16) | (PIC_P << 2) | 1;
    for(unsigned n = 0; n < NSLOT; n++) {
        if(n % 8 == 0)
            h264_s_write(s, REG(DF_H264_DECSD_STRIPE_OFF + 4 * (n >> 3)), stripe_off & (1u << (n >> 3)) ? 0 : st);
        h264_s_write(s, REG(DF_H264_DECSD_PICTBASE_OFF + 8 * n), tab[n]);
        h264_s_write(s, REG(DF_H264_DECSD_PICTBASE_OFF + 8 * n + 4), tab[n] + PIC_C_OFF);
    }
}

// the slice's rbsp_stop_one_bit as a SINT stream position (R24): (ring offset & 3) * 8 +
// the bit's index in the NAL
static unsigned stop_bit_pos(unsigned k, unsigned ring_off) {
    const uint8_t *n = STREAM + slc[k].nal_off;
    unsigned i = slc[k].nal_len;
    while(i && !n[i - 1])
        i--;
    if(!i)
        return 0;
    unsigned b = n[i - 1], tz = 0;
    while(!(b & (1u << tz)))
        tz++;
    return (ring_off & 3) * 8 + (i - 1) * 8 + (7 - tz);
}

// decode frame <f> of the stream into the picture the table's entries name; the VCE
// program and data are loaded before every slice.  The codec must be powered up.
static int dec_frame(unsigned ch, unsigned f, const uint32_t *tab, unsigned stripe_off, frec_t *r,
                     const char *tag) {
    memset(r, 0, sizeof *r);
    const volatile uint8_t *low = (const volatile uint8_t *)0x0u + 0;   // ARM RAM 0..LOWRAM
    for(unsigned i = 0; i < LOWRAM_BYTES; i++)
        lowsave[i] = low[i];
    memset(topctx, 0, sizeof topctx);
    memset(mbinfo, 0, sizeof mbinfo);
    dev_barrier();
    unsigned k0 = frm_first[f];
    r->nsl = frm_n[f];
    t_note("%s: frame %d (%d slices from slice %d), table entry 0 %x .. 15 %x, 16 %x, stripe groups off %x", tag, f,
           r->nsl, k0, tab[0], tab[15], tab[16], stripe_off);
    if(load_patch(ch, k0, &r->sl[0], tag))
        return -1;

    h264_script_t s;
    h264_script_init(&s);
    gck(&s, 1);
    // sequence activation (0x0ED1D142, 0x0ED1D166)
    h264_s_write(&s, REG(0x104), (sh.hmb << 20) | (sh.wmb << 4));
    h264_s_write(&s, REG(DF_H264_MAINCTL_OFF), MAINCTL_V);
    h264_s_write(&s, REG(0xC64), 6);
    // per-frame reset vcfw.dec.frame_reset (0x0EDFE67C), ctx[64] = 0 (our choice)
    h264_s_write(&s, REG(0x4408B0), dec_vcc_ntl);
    h264_s_write(&s, REG(0x4408C4), dec_vcc_fme);
    // VCCACHECTL TOPBITS (31:1, Kona RDB): the firmware writes (pic & 0x30000000) | 0xC0000000, the
    // uncached alias its 0xC pictures are in; ours are written through the 0x4 alias, so 0x4 here
    // (our choice: X-R27VAR-20261123-170508 gave the same frame 1 with 0x4 and 0xC)
    h264_s_write(&s, REG(0x4408CC), dec_vcc_top);
    h264_s_write(&s, REG(0x4408D8), dec_vcc_setup);
    h264_s_rmw(&s, REG(0x40804), 1u << 28, 1u << 28);
    h264_s_write(&s, REG(DF_H264_MAINCTL_OFF), MAINCTL_V);
    h264_s_rmw(&s, REG(DF_H264_MAINCTL_OFF), 1, 1);
    unsigned i_m0 = h264_s_poll(&s, REG(DF_H264_MAINCTL_OFF), 1, 0, POLL_LIMIT);
    h264_s_write(&s, REG(0xC80), 0x2000);
    h264_s_write(&s, REG(0xC30), 0);
    h264_s_write(&s, REG(0xC94), 0);
    h264_s_write(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 0x100);
    h264_s_write(&s, REG(0xC74), 0);
    h264_s_write(&s, REG(0xC64), 0);
    h264_s_write(&s, REG(0x104), (sh.hmb << 20) | (sh.wmb << 4));
    h264_s_write(&s, REG(DF_H264_MAINCTL_OFF), MAINCTL_V);
    h264_s_write(&s, REG(0xC64), 6);
    table_writes(&s, tab, stripe_off);
    // picture start (0x0ED0E974)
    h264_s_poll(&s, REG(DF_H264_STATUS_OFF), 0xFFC, 0xFFC, POLL_LIMIT);
    h264_s_write(&s, REG(0x104), (H << 16) | W);
    h264_s_write(&s, REG(0x700), 0);
    h264_s_write(&s, REG(0x72C), 0);
    h264_s_write(&s, REG(0x724), 16);
    h264_s_write(&s, REG(0x730), 0);
    h264_s_write(&s, REG(0xC80), 0);
    h264_s_write(&s, REG(0xC24), 0);
    h264_s_write(&s, REG(0xC24), 0x1000);
    h264_s_write(&s, REG(0xC24), 0x2000);
    print_writes(&s, tag);
    int ok = h264_script_run(&s) == 0 && s.fill_ok;
    r->mainctl_poll = s.res[i_m0].aux;
    // stream input DMA, the MCI submit (0x0EDFCC60): this frame's access unit
    unsigned au_n = au_end[f] - au_start[f];
    memset(sbuf, 0, sizeof sbuf);
    memcpy(sbuf, STREAM + au_start[f], au_n);
    memset(ring, 0, sizeof ring);
    dev_barrier();
    h264_script_init(&s);
    gck(&s, 0);
    h264_s_write(&s, REG(0x101C), BUS(ring));
    h264_s_write(&s, REG(0x1020), RING_BYTES);
    h264_s_write(&s, REG(0x1024), (RING_BYTES & ~0xFFFu) - 0x1000);
    h264_s_write(&s, REG(0x1000), 0x3FF014A);
    h264_s_write(&s, REG(0x1004), 0xB4);
    h264_s_write(&s, REG(0x1014), BUS(sbuf));
    h264_s_write(&s, REG(0x1018), (au_n + MCI_TAIL_PAD + 15u) & ~15u);
    unsigned i_mci = h264_s_poll(&s, REG(0x1008), 8, 8, POLL_LIMIT);
    h264_s_write(&s, REG(0x1008), 8);
    gck(&s, 1);
    print_writes(&s, tag);
    ok &= h264_script_run(&s) == 0 && s.fill_ok;
    r->mci_ok = ok && !(s.res[i_mci].aux & H264_SCRIPT_TIMEOUT);
    r->script_ok = ok;
    dev_barrier();
    unsigned from = 0, vdone = 0;
    for(unsigned j = 0; j < r->nsl && ok; j++) {
        unsigned k = k0 + j;
        const slc_t *x = &slc[k];
        slrec_t *q = &r->sl[j];
        if(j > 0 && load_patch(ch, k, q, tag)) {
            ok = 0;
            break;
        }
        // the slice's NAL in the ring, searched forward from the previous one (R25; short
        // P NALs compared over their own bytes only)
        unsigned cmp = x->nal_len < 16 ? x->nal_len : 16, nal = 0xFFFFFFFF;
        for(unsigned o = from; o + cmp <= RING_BYTES; o++)
            if(memcmp(ring + o, STREAM + x->nal_off, cmp) == 0) {
                nal = o;
                break;
            }
        q->ring_off = nal;
        if(nal == 0xFFFFFFFF) {
            unsigned last = 0;
            for(unsigned o = 0; o < RING_BYTES; o++)
                if(ring[o])
                    last = o;
            t_note("%s: slice %d: NAL not found in the ring from +%x (ring %d bytes non-zero, last at +%x; MCI "
                   "source %d bytes crc32 %x); stopping", tag, k, from, nz_ring(), last, au_n, our_crc32(sbuf, au_n));
            // the ring from the search start and the NAL looked for (R32 diagnostic)
            printk("%s ring +%x..+%x:", tag, from, last + 1);
            for(unsigned o = from; o <= last + 1 && o < RING_BYTES; o++)
                printk(" %x", ring[o]);
            printk("\n%s NAL %d (%d bytes):", tag, k, x->nal_len);
            for(unsigned o = 0; o < x->nal_len && o < 32; o++)
                printk(" %x", STREAM[x->nal_off + o]);
            printk("\n");
            ok = 0;
            break;
        }
        from = nal + x->nal_len;
        q->exp_pos = stop_bit_pos(k, nal);
        q->nmb = (k + 1 < k0 + r->nsl ? slc[k + 1].first_mb : sh.wmb * sh.hmb) - x->first_mb;
        int p = x->slice_type % 5 == 0;
        uint32_t r2 = p ? VCE_R2_P : VCE_R2_I;
        unsigned skip = (nal & 3) * 8 + x->hdr_bits;
        uint32_t sa = BUS(ring) + (nal & ~3u), sl = x->nal_len + (nal & 3);
        h264_script_init(&s);
        sint_reset(&s);
        sint_reset(&s);
        h264_s_write(&s, REG(0xC08), BUS(ring));
        h264_s_write(&s, REG(0xC0C), BUS(ring) + RING_BYTES - 1);
        sint_reset(&s);
        h264_s_write(&s, REG(0xC00), sa);
        h264_s_write(&s, REG(0xC04), sl);
        h264_s_poll(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1, 1, POLL_LIMIT);
        for(unsigned b = skip; b; b -= b > 16 ? 16 : b)
            h264_s_write(&s, REG(DF_H264_SINT_GET_SYMB_OFF), b > 16 ? 16 : b);
        unsigned i_pk = h264_s_read(&s, REG(0xC1C));
        h264_s_poll(&s, REG(DF_H264_STATUS_OFF), 0xFFC, 0xFFC, POLL_LIMIT);
        h264_s_write(&s, REG(0x724), 16);
        h264_s_write(&s, REG(0x730), 0);
        if(p && dec_opic_on) {
            h264_s_rmw(&s, REG(DF_H264_SINT_VEC_REFPIC_OFF), 1, 1);
            for(unsigned w = 0; w < 16; w++)
                h264_s_write(&s, REG(DF_H264_SINT_OPIC_MEM_OFF + 4 * w), dec_opic[w]);
            h264_s_rmw(&s, REG(DF_H264_SINT_VEC_REFPIC_OFF), 1, 0);
            for(unsigned w = 0; w < 16; w++)
                h264_s_write(&s, REG(DF_H264_SINT_OPIC_MEM_OFF + 4 * w), dec_opic[w]);
        }
        // WPRD_CTL (Kona RDB +0x340) = r7 before the builder, 0x0ED11F5E (fw-decode-trace.md
        // section 7): 0 without weighted prediction, as this stream's PPS.  R22/R24 never wrote it;
        // the +0x300 group powers up random (R4).  Written as the firmware does; frame 1's noise in
        // R27 attempt 1 came from the missing OUTPIC map (dec_opic), not from this word
        h264_s_write(&s, REG(0x340), WPRD_CTL_V);
        // entropy-stage set-up (0x0ED0EF3C)
        h264_s_write(&s, REG(DF_H264_SINT_QP_OFF), x->qp);
        h264_s_write(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 0x300);
        h264_s_write(&s, REG(0xC90), BUS(topctx));
        h264_s_write(&s, REG(0xCB0), ((sh.wmb - 1) << 16) | ((x->first_mb / sh.wmb) << 8) | (x->first_mb % sh.wmb));
        h264_s_write(&s, REG(0xC80), (r2 & ~0xFu) | (1u << 13));
        h264_s_poll(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 11, 0, POLL_LIMIT);
        // VCE launch (vcfw.dec.vce.launch, vcfw.vce.start_sequence with k = 7)
        h264_s_write(&s, VCE(DF_H264_VCE_REGS_OFF + 0), 0);
        h264_s_write(&s, VCE(DF_H264_VCE_REGS_OFF + 4), 0x7F000000u);
        h264_s_write(&s, VCE(DF_H264_VCE_REGS_OFF + 8), r2);
        h264_s_write(&s, REG(DF_H264_GCKENAA_OFF), dec_gck_a);
        h264_s_write(&s, REG(DF_H264_GCKENAB_OFF), dec_gck_b);
        h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
        h264_s_write(&s, VCE(DF_H264_VCE_PC_PF0_OFF), DEC_ENTRY_PC);
        h264_s_write(&s, VCE(DF_H264_VCE_REG24_OFF), 0xFF);
        h264_s_write(&s, VCE(DF_H264_VCE_REG24_OFF + 4), 0x20 | (1u << 7));
#ifdef R28_UNSTARTED
        // R28 control: every write except the VCE launch (the RUNNING poll then returns at once)
        if(!dec_unstarted)
#endif
#ifdef R30_STEP
        // R30: a stepped slice gets no SET_RUN here; dec_step() single-steps it after this script
        if(!dec_step_on(f, j))
#endif
        h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), DF_H264_VCE_CONTROL_SET_RUN);
        unsigned i_v = h264_s_poll(&s, VCE(DF_H264_VCE_STATUS_OFF), DF_H264_VCE_STATUS_RUNNING, 0, VCE_LIMIT);
        print_writes(&s, tag);
        ok = h264_script_run(&s) == 0 && s.fill_ok;
        q->peek = s.res[i_pk].value;
        q->vst = s.res[i_v].value;
#ifdef R30_STEP
        // R30: every slice: a stepped one is stepped to its stop, an unstepped one has its PCs read
        if(ok)
            ok = dec_slice_hook(ch, f, j, &q->vst) == 0;
#endif
        q->vdone = ok && !(s.res[i_v].aux & H264_SCRIPT_TIMEOUT) && q->vst != BUS_DEAD;
        vdone = q->vdone;
        // the post-run of 0x0ED0EEC8 (between slices; after the last, the completion below)
        h264_script_init(&s);
        if(!q->vdone)
            h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
        unsigned i_e = h264_s_read(&s, REG(DF_H264_SINT_STRM_POS_OFF));
        h264_s_read(&s, REG(DF_H264_SINT_STRM_STAT_OFF));
        h264_s_read(&s, VCE(DF_H264_VCE_DATA_MEM_OFF + DEC_STAT_W0));
        h264_s_read(&s, VCE(DF_H264_VCE_DATA_MEM_OFF + DEC_STAT_W1));
        h264_s_read(&s, VCE(DF_H264_VCE_DATA_MEM_OFF + DEC_STAT_W2));
        h264_s_read(&s, VCE(DF_H264_VCE_DATA_MEM_OFF + DEC_STAT_W3));
        if(j + 1 < r->nsl) {
            h264_s_write(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 17);
            h264_s_poll(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 11, 0, POLL_LIMIT);
        }
        print_writes(&s, tag);
        ok = ok && h264_script_run(&s) == 0 && s.fill_ok;
        q->spos = s.res[i_e].value;
        q->sstat = s.res[i_e + 1].value;
        q->d124 = s.res[i_e + 2].value;
        q->d128 = s.res[i_e + 3].value;
        q->d13c = s.res[i_e + 4].value;
        q->d14c = s.res[i_e + 5].value;
        q->have_pos = ok;
        uint32_t pmask = x->nal_len * 8 - x->hdr_bits >= 32 ? 0xFFFFFFFFu :
                         ~(0xFFFFFFFFu >> (x->nal_len * 8 - x->hdr_bits));
        t_note("%s: slice %d (%c, MB %d..%d): ring +%x, SINT %x len %x, %d bits skipped, peek %x (ours %x, "
               "equal in the NAL's bits %d); VCE STATUS %x (reason %d, done %d)", tag, k, p ? 'P' : 'I',
               x->first_mb, x->first_mb + q->nmb - 1, nal, sa, sl, skip, q->peek, x->peek,
               (q->peek & pmask) == (x->peek & pmask), q->vst, (q->vst >> 16) & 0x1F, q->vdone);
        t_note("%s: slice %d: STRM_POS %x, stop bit %x (equal %d); STRM_STAT %x (DERR %d); VCE data +0x124 %x "
               "+0x128 %x +0x13C %x +0x14C %x", tag, k, q->spos, q->exp_pos, q->spos == q->exp_pos, q->sstat,
               (q->sstat & DF_H264_SINT_STRM_STAT_DERR) != 0, q->d124, q->d128, q->d13c, q->d14c);
        if(!q->vdone)
            ok = 0;
    }

    // after the run (0x0ED0EEC8) and completion (0x0EDFD86C)
    h264_script_init(&s);
    if(!vdone)
        h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
    h264_s_write(&s, REG(DF_H264_GCKENAA_OFF), DF_H264_GCKENAA_VALID_MASK);
    h264_s_write(&s, REG(DF_H264_GCKENAB_OFF), 0xFFF);
    h264_s_write(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 17);
    unsigned i_p1 = h264_s_poll(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 11, 0, POLL_LIMIT);
    unsigned i_be = h264_s_poll(&s, REG(DF_H264_STATUS_OFF), 0xA00, 0xA00, POLL_LIMIT);
    unsigned i_dr = h264_enc_s_drain(&s, POLL_LIMIT);
    unsigned i_vs = h264_s_read(&s, VCE(DF_H264_VCE_STATUS_OFF));
    h264_s_read(&s, VCE(DF_H264_VCE_PC_PF0_OFF));
    h264_s_read(&s, REG(0x110));
    for(unsigned k = 0x4408C0; k <= 0x4408D8; k += 4)
        h264_s_read(&s, REG(k));
    h264_s_rmw(&s, REG(DF_H264_VCCACHECTL_OFF), 1, 1);
    h264_s_write(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 17);
    h264_s_poll(&s, REG(DF_H264_SINT_STRM_STAT_OFF), 1u << 11, 0, POLL_LIMIT);
    h264_s_rmw(&s, REG(DF_H264_MAINCTL_OFF), 1, 1);
    unsigned i_m1 = h264_s_poll(&s, REG(DF_H264_MAINCTL_OFF), 1, 0, POLL_LIMIT);
    print_writes(&s, tag);
    int ok2 = h264_script_run(&s) == 0 && s.fill_ok;
    t_note("%s: completion: bit-11 poll aux %x; +0x110 &0xA00 poll %x aux %x; drain aux %x/%x/%x; VCE STATUS %x PC %x; "
           "+0x110 %x; MAINCTL poll aux %x", tag, s.res[i_p1].aux, s.res[i_be].value, s.res[i_be].aux,
           s.res[i_dr].aux, s.res[i_dr + 1].aux, s.res[i_dr + 2].aux, s.res[i_vs].value, s.res[i_vs + 1].value,
           s.res[i_vs + 2].value, s.res[i_m1].aux);
    t_note("%s: VCCACHE +0x4408C0..+0x4408D8: %x %x %x %x %x %x %x", tag, s.res[i_vs + 3].value,
           s.res[i_vs + 4].value, s.res[i_vs + 5].value, s.res[i_vs + 6].value, s.res[i_vs + 7].value,
           s.res[i_vs + 8].value, s.res[i_vs + 9].value);
    dev_barrier();
    unsigned first = 0xFFFFFFFF;
    for(unsigned i = 0; i < LOWRAM_BYTES; i++)
        if(low[i] != lowsave[i]) {
            r->lowdiff++;
            if(first == 0xFFFFFFFF)
                first = i;
        }
    volatile uint8_t *lw = (volatile uint8_t *)0x0u + 0;
    for(unsigned i = 0; i < LOWRAM_BYTES; i++)
        lw[i] = lowsave[i];
    dev_barrier();
    if(r->lowdiff)
        t_note("%s: ARM RAM 0..%x: %d bytes changed during the decode (first at %x), restored", tag, LOWRAM_BYTES,
               r->lowdiff, first);
    r->ok = ok && ok2 && vdone;
    return r->ok ? 0 : -1;
}
