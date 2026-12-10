// R40: the final own-enc-vce run.  R17's 6-frame encode (128x64, the box moved by (4, 2) per
// frame, the counter showing the frame number; frame 0 IDR, frames 1..5 P, each referencing the
// previous frame's reconstruction) with our own encoder VCE program vce/src/r40-enc.vasm
// (assembled by tools/vce-as.py in the same make) in place of enc-a-prog, bit-identical to the
// enc-a-prog encode of the same frames in the same log.
//
// R17's path for every frame (our SPS/PPS/slice headers through the symbol generator, our
// register sequence run by our VPU script program, the VCE launched at PC 0xC with R17's
// registers), three times, each in its own power cycle with freshly generated frames and the
// output buffer zeroed and confirmed zero first:
//   control  our program loaded, no PUTSYM and no VCE start for all six frames;
//   ref      enc-a-prog / enc-a-data loaded from start.elf's RAM copy after a CRC32 check, as R17;
//   ours     enc-a-data alone (the VCE's codec-address table, docs/vce-isa.md) from start.elf's RAM
//            copy after a CRC32 check, then our program DMA'd to VCE program memory +0 and our data
//            image to data +0x200, all read back by DMA; no part of enc-a-prog is loaded.
//
//   R40.image_clean  build log (elf-runs.py --strict on our program, its data image, this image
//                    and the VPU script image; control: enc-a-prog is one region of start.elf).
//   R40.vce_load     positive: our program's size / CRC32 in this image equal the build's; for
//                    the extracted files (enc-a-data in every run, enc-a-prog in ref) name, start.elf
//                    offset, length, recorded and source CRC32; every load's DMA read-back CRC32 equal; control: after the
//                    final power-off the read-back of our program / data image is all 0xDEADBEEF.
//   R40.encode6      positive: ours encodes all six frames (every ARM write printed, each frame's
//                    VCE stop within the timeout), its stream (BULK r40_h264) has the same length
//                    and crc32 as ref's (BULK r40_h264_ref); control: the buffer stays all zero
//                    (BULK r40_ctl).
//   R40.decode6      laptop: tools/check-encode.py on this log's BULK records.
#include "host.h"
#include "host-facts.h"
#include "host-dma.h"
#include "dtest.h"
#include "device-facts.h"
#include "h264-power.h"
#include "h264-script.h"
#include "h264-bits.h"
#include "h264-frame.h"
#include "h264-enc.h"
#include "h264-dec.h"
#include "our-crc32.h"
#include "vce-enc-a-prog.h"
#include "vce-enc-a-data.h"
#ifdef X_R40_ALT_HDR
#include X_R40_ALT_HDR              // experiments X-R40PAD / X-R40NOSKIP: the same source assembled otherwise
#define VCEOWN_R40_ENC_PROG_LEN   VCEOWN_R40_ENC_PAD_PROG_LEN
#define VCEOWN_R40_ENC_PROG_CRC32 VCEOWN_R40_ENC_PAD_PROG_CRC32
#define VCEOWN_R40_ENC_DATA_LEN   VCEOWN_R40_ENC_PAD_DATA_LEN
#define VCEOWN_R40_ENC_DATA_CRC32 VCEOWN_R40_ENC_PAD_DATA_CRC32
#define VCEOWN_R40_ENC_DATA_OFF   VCEOWN_R40_ENC_PAD_DATA_OFF
#define VCEOWN_R40_ENC_ENTRY      VCEOWN_R40_ENC_PAD_ENTRY
#define vceown_r40_enc_prog       vceown_r40_enc_pad_prog
#define vceown_r40_enc_data       vceown_r40_enc_pad_data
#else
#include "vceown-r40-enc.h"
#endif

// zlib/IEEE CRC-32 computed bit by bit, as R14: no libpi table in the image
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

#define OWN(x)       VCEOWN_R40_ENC_##x
#define W            128u            // R17: 128x64
#define H            64u
#define NF           6u              // R17: IDR + five P
#define QP           10u             // as R14/R16/R17
#define FRAME_SPAN   8192u           // R17: frame f's bitstream at f * FRAME_SPAN
#define OUT_BYTES    (NF * FRAME_SPAN)
#define OUT_WORDS    (OUT_BYTES / 4)
#define SEND_PIC     (H264_ENC_PIC_C_OFF + H264_FRAME_COL * (H / 2))   // luma + chroma rows
#define PIC_SLOT     ((H264_ENC_PIC_BYTES + 0xFFFu) & ~0xFFFu)   // 4 KiB-aligned picture slots
#define VCE_LIMIT    2000000u        // as R17
#define POLL_LIMIT   100000u
#define STALL_LIMIT  50000u
#define REG(off)     (DF_H264_BASE_BUS + (off))
#define VCE(off)     (DF_H264_VCE_BASE_BUS + (off))
#define BUS(p)       ((uint32_t)(p) | DF_VPU_ALIAS_L2_COHERENT)
#define BUS_DEAD     0xDEADBEEFu
#define REASON(st)   (((st) & DF_H264_VCE_STATUS_REASON_MASK) >> 16)

enum { M_CONTROL, M_REF, M_OURS };
static const char *const mname[] = { "control", "ref", "ours" };

static uint8_t  slot[NF][PIC_SLOT] __attribute__((aligned(4096)));
static uint32_t outb[OUT_WORDS] __attribute__((aligned(4096)));
static uint32_t cand[H264_ENC_CAND_BYTES / 4] __attribute__((aligned(4096)));
static uint8_t  sendb[3][OUT_BYTES];
static unsigned sendn[3];
static uint32_t r10a[H264_ENC_R10_WORDS] __attribute__((aligned(64)));
static uint8_t  hdr[NF][96];
static unsigned hdr_bits[NF], hdr_bytes0;

static uint8_t *in_at(unsigned f) {
    return slot[f];
}

// the codec leaves frame f's reconstruction over its input (R17)
static uint8_t *rec_at(unsigned f) {
    return slot[f];
}

static unsigned nonzero(const volatile uint32_t *p, unsigned n) {
    unsigned c = 0;
    for(unsigned i = 0; i < n; i++)
        c += p[i] != 0;
    return c;
}

typedef struct {
    int load_ok, own_ok, gates_ok, done, drained, flushed, s_ok;
    uint32_t vce_v, vce_aux, bits_vce, bits_end, bad_addr, status, r1, vce_status;
    uint32_t bits_open, bits;
    uint32_t ref_crc0, ref_crc1;
    unsigned stalls;
    h264_enc_load_t ld;
    h264_own_load_t own;
} frame_t;

typedef struct {
    int power_ok, zero_ok, off_ok;
    unsigned nz;
    frame_t f[NF];
} run_t;

// enc-a-data (the VCE's codec-address table, extracted) and then our program and data image into VCE
// memory (ours / control); no part of enc-a-prog is loaded
static int own_load(const char *tag, unsigned f, unsigned dma_ch, frame_t *r) {
    int rc = h264_enc_vce_load_data(dma_ch, &r->ld);
    rc |= h264_vce_own_load(dma_ch, vceown_r40_enc_prog, OWN(PROG_LEN), vceown_r40_enc_data, OWN(DATA_OFF),
                            OWN(DATA_LEN), &r->own);
    int ok = rc == 0 && r->ld.src_ok && r->ld.data_ok && r->own.prog_ok && r->own.data_ok &&
             r->own.prog_crc == OWN(PROG_CRC32) && r->own.data_crc == OWN(DATA_CRC32) &&
             r->own.rb_prog_crc == OWN(PROG_CRC32) && r->own.rb_data_crc == OWN(DATA_CRC32);
    t_note("%s f%d: our VCE program r40-enc %d bytes crc32 %x, program memory read back by DMA crc32 %x "
           "(equal %d)", tag, f, r->own.prog_len, r->own.prog_crc, r->own.rb_prog_crc, r->own.prog_ok);
    t_note("%s f%d: our data image %d bytes at +%x crc32 %x, read back crc32 %x (equal %d); load ok=%d", tag, f,
           r->own.data_len, OWN(DATA_OFF), r->own.data_crc, r->own.rb_data_crc, r->own.data_ok, ok);
    return ok;
}

// R17's frame() with <mode> choosing what is loaded and whether the VCE starts
static void frame(const char *tag, int mode, unsigned f, unsigned dma_ch, frame_t *r) {
    int control = mode == M_CONTROL;
    memset(r, 0, sizeof *r);
    h264_enc_cfg_t c = { W, H, QP, BUS(in_at(f)), f ? BUS(rec_at(f - 1)) : 0,
                         BUS(outb) + f * FRAME_SPAN, FRAME_SPAN, 0, 0, H / 16, 1, f != 0,
                         f ? BUS(cand) : 0 };
    c.r10_bus = h264_enc_r10_init(r10a);
    t_note("%s f%d: %s; current picture %x (CbCr %x), reference %x, reconstruction expected at "
           "%x, output %x..%x, FME_AUTOADDR area %x, VCE reg10 area %x", tag, f,
           f ? "P slice" : "IDR slice", c.in_bus, c.in_bus + H264_ENC_PIC_C_OFF, c.rec_bus,
           BUS(rec_at(f)), c.out_bus, c.out_bus + c.out_bytes, c.cand_bus, c.r10_bus);
    if(f)
        r->ref_crc0 = our_crc32(rec_at(f - 1), SEND_PIC);

    h264_script_t s;
    h264_script_init(&s);
    h264_enc_s_gates(&s);
    h264_enc_print_writes(&s, tag);
    r->gates_ok = h264_script_run(&s) == 0 && s.fill_ok;
    t_note("%s f%d: gates GCKENAB %x GCKENAA %x, VCE STATUS %x", tag, f, s.res[3].value,
           s.res[4].value, s.res[5].value);
    int use_ref = mode == M_REF;
#ifdef X_R40_MIX
    if(mode == M_OURS && ((x_mix >> f) & 1))
        use_ref = 1;                     // experiment X-R40MIX: enc-a-prog for this frame
#endif
    if(use_ref) {
        r->load_ok = r->gates_ok && h264_enc_vce_load(dma_ch, &r->ld) == 0;
        r->own_ok = 1;
#ifdef X_R40_PATCH
        if(r->load_ok)
            r->load_ok = X_R40_PATCH(dma_ch, tag, f) == 0;   // experiment X-R40PATCH
#endif
    } else {
        r->own_ok = r->gates_ok && own_load(tag, f, dma_ch, r);
        r->load_ok = r->own_ok;
    }

    h264_script_init(&s);
    unsigned i_open = h264_enc_s_open(&s, &c);
    unsigned i_b0 = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
    unsigned i_cache = h264_enc_s_frame(&s, &c);
    h264_enc_s_bits(&s, hdr[f], hdr_bits[f], !control);
    unsigned i_bh = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
    h264_enc_print_writes(&s, tag);
    int ok1 = h264_script_run(&s) == 0 && s.fill_ok;
    r->bits_open = s.res[i_b0].value;
    t_note("%s f%d: BUFADDR load poll %x aux %x; BITS_WRITTEN at open %d; VCCACHE poll %x aux %x; "
           "BITS_WRITTEN after headers %d (posted %d)", tag, f, s.res[i_open].value,
           s.res[i_open].aux, r->bits_open, s.res[i_cache].value, s.res[i_cache].aux,
           s.res[i_bh].value, control ? 0 : hdr_bits[f]);

    h264_script_init(&s);
    unsigned i_vce;
#ifdef X_R40_STEP
    // experiment X-R40STEP: R38's launch with no SET_RUN for the stepped frame, then X_R40_STEP
    int stepped = x_stepping && mode == M_OURS && f == x_step_frame;
    if(stepped) {
        h264_enc_s_vce(&s, &c, 0, 0);
        h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
        h264_s_write(&s, VCE(DF_H264_VCE_PC_PF0_OFF), DF_VCFW_ENC_VCE_A_ENTRY_PC);
        h264_s_write(&s, VCE(DF_H264_VCE_REG24_OFF), 0xFF);
        i_vce = h264_s_read(&s, VCE(DF_H264_VCE_STATUS_OFF));
    } else
#endif
    i_vce = h264_enc_s_vce(&s, &c, !control && r->load_ok, STALL_LIMIT);
    unsigned i_bw0 = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
    h264_enc_print_writes(&s, tag);
    ok1 &= h264_script_run(&s) == 0 && s.fill_ok;
    r->vce_v = s.res[i_vce].value;
    r->vce_aux = s.res[i_vce].aux;
#ifdef X_R40_STEP
    if(stepped && ok1) {
        uint32_t st = 0;
        unsigned hs = 0;
        ok1 = X_R40_STEP(dma_ch, tag, &st, &hs) == 0;
        r->vce_v = st;
        r->vce_aux = ok1 ? 0 : H264_SCRIPT_TIMEOUT;
        r->stalls = hs;
    }
#endif
    t_note("%s f%d: VCE %s: first wait poll %x aux %x, BITS_WRITTEN %d", tag, f,
           control ? "not started" : "started", r->vce_v, r->vce_aux, s.res[i_bw0].value);
    if(!control && ok1 && (r->vce_aux & H264_SCRIPT_TIMEOUT)) {
        // vcfw.enc.vce_a.stall_callback: ENCSN MARK = 0, wait again
        h264_script_init(&s);
        h264_s_write(&s, REG(DF_H264_SG_BUF_MARK_OFF), 0);
        unsigned i_w2 = h264_s_poll(&s, VCE(DF_H264_VCE_STATUS_OFF),
                                    DF_H264_VCE_STATUS_RUNNING | DF_H264_VCE_STATUS_REASON_MASK,
                                    0, VCE_LIMIT);
        unsigned i_b2 = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
        h264_enc_print_writes(&s, tag);
        ok1 &= h264_script_run(&s) == 0 && s.fill_ok;
        r->vce_v = s.res[i_w2].value;
        r->vce_aux = s.res[i_w2].aux;
        r->stalls++;
        t_note("%s f%d: stall: MARK = 0, second wait poll %x aux %x, BITS_WRITTEN %d", tag, f,
               r->vce_v, r->vce_aux, s.res[i_b2].value);
    }
    r->done = !control && ok1 && !(r->vce_aux & H264_SCRIPT_TIMEOUT) && r->vce_v != BUS_DEAD;

    // drain and the end state (VCE stopped first if it is still running)
    h264_script_init(&s);
    unsigned i_dr = h264_enc_s_drain(&s, POLL_LIMIT);
    unsigned i_st = h264_s_read(&s, VCE(DF_H264_VCE_STATUS_OFF));
    if(!control && !r->done)
        h264_s_write(&s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
    unsigned i_ba = h264_s_read(&s, VCE(DF_H264_VCE_BAD_ADDR_OFF));
    unsigned i_bw = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
    unsigned i_ms = h264_s_read(&s, REG(DF_H264_STATUS_OFF));
    unsigned i_rg = h264_s_read(&s, VCE(DF_H264_VCE_REGS_OFF));
    for(unsigned k = 1; k < 56; k++)
        h264_s_read(&s, VCE(DF_H264_VCE_REGS_OFF + 4 * k));
    unsigned i_pc = h264_s_read(&s, VCE(DF_H264_VCE_PC_PF0_OFF + 12));   // EX0 (R38)
    h264_enc_print_writes(&s, tag);
    ok1 &= h264_script_run(&s) == 0 && s.fill_ok;
    r->drained = 1;
    for(unsigned k = 0; k < 3; k++) {
        t_note("%s f%d: drain poll %d: %x aux %x", tag, f, k, s.res[i_dr + k].value,
               s.res[i_dr + k].aux);
        r->drained &= !(s.res[i_dr + k].aux & H264_SCRIPT_TIMEOUT);
    }
    for(unsigned k = 0; k < (mode == M_OURS ? 56u : 16u); k += 8)
        t_note("%s f%d: VCE regs %d..: %x %x %x %x %x %x %x %x", tag, f, k, s.res[i_rg + k].value,
               s.res[i_rg + k + 1].value, s.res[i_rg + k + 2].value, s.res[i_rg + k + 3].value,
               s.res[i_rg + k + 4].value, s.res[i_rg + k + 5].value, s.res[i_rg + k + 6].value,
               s.res[i_rg + k + 7].value);
    r->bits_vce = s.res[i_bw].value;
    r->vce_status = s.res[i_st].value;
    if(mode == M_OURS)
        t_note("%s f%d: VCE EX0 %x after the run", tag, f, s.res[i_pc].value);
    r->bad_addr = s.res[i_ba].value;
    r->status = s.res[i_ms].value;
    r->r1 = s.res[i_rg + 1].value;
    t_note("%s f%d: VCE %s: poll %x aux %x; after: STATUS %x BAD_ADDR %x; BITS_WRITTEN %d; codec "
           "STATUS %x", tag, f, control ? "not started" : "run", r->vce_v, r->vce_aux,
           s.res[i_st].value, r->bad_addr, r->bits_vce, r->status);

    // rbsp_slice_trailing_bits, end-of-frame VCCACHE request, flush (as R14)
    unsigned zeros = (8 - (r->bits_vce - r->bits_open + 1) % 8) % 8;
    h264_script_init(&s);
    h264_s_write(&s, REG(DF_H264_SG_SYMBOL_OFF), 1u << zeros);
    if(!control)
        h264_s_write(&s, REG(DF_H264_SG_PUTSYM_OFF), zeros + 1);
    h264_s_rmw(&s, REG(DF_H264_VCCACHECTL_OFF), 1, 1);
    unsigned i_cc = h264_s_poll(&s, REG(0x4408D8), 1, 0, POLL_LIMIT);
    if(!control)
        h264_s_write(&s, REG(DF_H264_SG_PUTSYM_OFF), DF_H264_SG_PUTSYM_FLUSH);
    unsigned i_fl = h264_s_poll(&s, REG(DF_H264_SG_STATUS_OFF), DF_H264_SG_STATUS_BUSY, 0,
                                POLL_LIMIT);
    unsigned i_be = h264_s_read(&s, REG(DF_H264_SG_BITS_WRITTEN_OFF));
    unsigned i_ae = h264_s_read(&s, REG(DF_H264_SG_BUF_ADDR_OFF));
    h264_enc_print_writes(&s, tag);
    int ok2 = h264_script_run(&s) == 0 && s.fill_ok;
    r->flushed = ok2 && !(s.res[i_fl].aux & H264_SCRIPT_TIMEOUT);
    r->bits_end = s.res[i_be].value;
    r->bits = r->bits_end - r->bits_open;
    t_note("%s f%d: trailing 1 + %d zero bits; VCCACHE poll %x aux %x; flush poll %x aux %x; "
           "BITS_WRITTEN %d BUFADDR %x", tag, f, zeros, s.res[i_cc].value, s.res[i_cc].aux,
           s.res[i_fl].value, s.res[i_fl].aux, r->bits_end, s.res[i_ae].value);
    r->s_ok = r->gates_ok && ok1 && ok2;
    dev_barrier();
    if(f)
        r->ref_crc1 = our_crc32(rec_at(f - 1), SEND_PIC);
    t_note("%s f%d: completion: done=%d (within the timeout) stalls %d drained=%d flushed=%d "
           "BITS_WRITTEN %d - %d at open = %d bits this frame; reference crc32 before %x after %x "
           "(unchanged=%d)", tag, f, r->done, r->stalls, r->drained, r->flushed, r->bits_end,
           r->bits_open, r->bits, r->ref_crc0, r->ref_crc1, r->ref_crc0 == r->ref_crc1);
}

static void run(const char *tag, int mode, unsigned dma_ch, run_t *r) {
    memset(r, 0, sizeof *r);
    // the codec writes its reconstruction over the input: fresh frames and slots every run
    for(unsigned f = 0; f < NF; f++)
        h264_frame_gen_col128(in_at(f), W, H, f, H264_ENC_PIC_C_OFF, H264_ENC_PIC_BYTES);
    memset(cand, 0, sizeof cand);
    for(unsigned i = 0; i < OUT_WORDS; i++)
        outb[i] = 0;
    dev_barrier();
    unsigned nz = nonzero(outb, OUT_WORDS);
    r->zero_ok = nz == 0 && nonzero(cand, H264_ENC_CAND_BYTES / 4) == 0;
    t_note("%s: output buffer ARM %x bus %x: %d bytes zeroed, read back all %d words: %d non-zero "
           "(confirmed zero=%d); FME_AUTOADDR area %x zeroed", tag, (uint32_t)outb, BUS(outb),
           OUT_BYTES, OUT_WORDS, nz, r->zero_ok, BUS(cand));
    int on = h264_power_on();
    h264_pwr_snap_t ps;
    h264_pwr_snap(&ps);
    h264_pwr_note(tag, &ps);
    r->power_ok = on == 0;
    for(unsigned f = 0; f < NF; f++) {
        frame(tag, mode, f, dma_ch, &r->f[f]);
        dev_barrier();
    }
    dev_barrier();
    r->nz = nonzero(outb, OUT_WORDS);
    t_note("%s: output buffer after: %d non-zero words of %d", tag, r->nz, OUT_WORDS);
    r->off_ok = h264_power_off() == 0;
    t_note("%s: power off ok=%d", tag, r->off_ok);
    // the stream: each frame's bytes from its part of the buffer, concatenated (taken right
    // after this run); the control sends its whole buffer
    unsigned n = 0;
    for(unsigned f = 0; f < NF && mode != M_CONTROL; f++) {
        unsigned b = r->f[f].bits % 8 == 0 && r->f[f].bits / 8 <= FRAME_SPAN ? r->f[f].bits / 8 : 0;
        memcpy(sendb[mode] + n, (const uint8_t *)outb + f * FRAME_SPAN, b);
        t_note("%s f%d: %d bits = %d bytes at buffer +%x, crc32 %x", tag, f, r->f[f].bits, b,
               f * FRAME_SPAN, our_crc32(sendb[mode] + n, b));
        n += b;
    }
    if(mode == M_CONTROL) {
        memcpy(sendb[mode], outb, OUT_BYTES);
        n = OUT_BYTES;
    }
    sendn[mode] = n;
    t_note("%s: stream %d bytes crc32 %x", tag, n, our_crc32(sendb[mode], n));
}

void notmain(void) {
    t_begin("R40");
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
    host_dma_channels(&mask);
    int ch = host_dma_pick(mask);
    int img = ch > 0 && h264_script_open() == 0;
    t_note("DMA channel %d (mask %x); script program ok=%d", ch, mask, img);
    if(!img) {
        t_end();
        return;
    }

    // our VCE program as built (gen/vceown-r40-enc.h) and as it is in this image
    uint32_t pcrc = our_crc32(vceown_r40_enc_prog, OWN(PROG_LEN));
    uint32_t dcrc = our_crc32(vceown_r40_enc_data, OWN(DATA_LEN));
    int img_ok = pcrc == OWN(PROG_CRC32) && dcrc == OWN(DATA_CRC32);
    t_note("our VCE program vce/src/r40-enc.vasm: build printed %d bytes crc32 %x, data image %d bytes at "
           "+%x crc32 %x; in this image: crc32 %x / %x (equal %d); entry %x (launch PC %x)", OWN(PROG_LEN),
           OWN(PROG_CRC32), OWN(DATA_LEN), OWN(DATA_OFF), OWN(DATA_CRC32), pcrc, dcrc, img_ok, OWN(ENTRY),
           DF_VCFW_ENC_VCE_A_ENTRY_PC);

    // headers: frame 0 SPS, PPS, IDR slice header; frame f > 0 P slice header (frame_num f)
    unsigned ns = h264_sps_annexb(hdr[0], sizeof hdr[0], W / 16, H / 16, 10);
    unsigned np = ns ? h264_pps_annexb(hdr[0] + ns, sizeof hdr[0] - ns, QP) : 0;
    unsigned nh = np ? h264_idr_slice_header(hdr[0] + ns + np, sizeof hdr[0] - ns - np, 0) : 0;
    hdr_bits[0] = nh ? (ns + np) * 8 + nh : 0;
    hdr_bytes0 = ns + np;
    int hdr_ok = hdr_bits[0] != 0;
    for(unsigned f = 1; f < NF; f++) {
        hdr_bits[f] = h264_p_slice_header(hdr[f], sizeof hdr[f], f);
        hdr_ok &= hdr_bits[f] != 0;
    }
    t_note("headers: f0 SPS %d + PPS %d bytes + IDR slice header %d bits = %d bits; P slice "
           "headers (frame_num 1..%d) %d bits each", ns, np, nh, hdr_bits[0], NF - 1, hdr_bits[1]);
    if(!hdr_ok) {
        t_end();
        return;
    }

    // the frames, in the codec's layout, sent before any encode
    for(unsigned f = 0; f < NF; f++) {
        h264_frame_gen_col128(in_at(f), W, H, f, H264_ENC_PIC_C_OFF, H264_ENC_PIC_BYTES);
        unsigned bx, by;
        h264_frame_box(W, H, f, &bx, &by);
        t_note("frame %d: %dx%d col128 (CbCr at +%x), box at (%d,%d), counter %d, sent %d bytes "
               "crc32 %x", f, W, H, H264_ENC_PIC_C_OFF, bx, by, f, SEND_PIC,
               our_crc32(in_at(f), SEND_PIC));
        char nm[32];
        snprintk(nm, sizeof nm, "r40_frame%d_col128", f);
        host_bulk_tx(nm, in_at(f), SEND_PIC);
    }

#ifdef X_R40_MAIN
    X_R40_MAIN(ch);
    h264_script_close();
    t_end();
    return;
#endif
    static run_t rr[3];
    for(int m = M_CONTROL; m <= M_OURS; m++)
        run(mname[m], m, ch, &rr[m]);
    run_t *rc = &rr[M_CONTROL], *rf = &rr[M_REF], *ro = &rr[M_OURS];
    host_bulk_tx("r40_ctl", sendb[M_CONTROL], sendn[M_CONTROL]);
    if(sendn[M_REF])
        host_bulk_tx("r40_h264_ref", sendb[M_REF], sendn[M_REF]);
    if(sendn[M_OURS])
        host_bulk_tx("r40_h264", sendb[M_OURS], sendn[M_OURS]);
    int starts = sendn[M_OURS] >= hdr_bytes0;
    for(unsigned i = 0; starts && i < hdr_bytes0; i++)
        starts &= sendb[M_OURS][i] == hdr[0][i];

    // R40.vce_load control: the codec is powered off now; the same read-back
    h264_own_rb_t rb;
    int rb_rc = h264_vce_own_readback(ch, OWN(PROG_LEN), OWN(DATA_OFF), OWN(DATA_LEN), &rb);
    int lctl = rb_rc == 0 && rb.prog_crc != OWN(PROG_CRC32) && rb.data_crc != OWN(DATA_CRC32) &&
               rb.prog_dead == OWN(PROG_LEN) / 4 && rb.data_dead == OWN(DATA_LEN) / 4;
    int lpos = img_ok;
    for(unsigned f = 0; f < NF; f++)
        lpos &= ro->f[f].own_ok && rc->f[f].own_ok && ro->f[f].ld.data_ok && rf->f[f].ld.src_ok && rf->f[f].ld.dma_ok &&
                rf->f[f].ld.prog_ok && rf->f[f].ld.data_ok;
    t_check("R40.vce_load", lpos && lctl,
            "prog %d B crc32 %x (build %x), data %d B crc32 %x; image and all read-backs equal=%d; "
            "codec off: read-back %x/%x, DEADBEEF words %d/%d of %d/%d", OWN(PROG_LEN), pcrc, OWN(PROG_CRC32),
            OWN(DATA_LEN), dcrc, lpos, rb.prog_crc, rb.data_crc, rb.prog_dead, rb.data_dead, OWN(PROG_LEN) / 4,
            OWN(DATA_LEN) / 4);
    t_fact("h264.vce.prog_mem.offset", "R40.vce_load", lpos, lctl, "%x", ro->f[NF - 1].own.rb_prog_crc);
    t_fact("h264.vce.data_mem.offset", "R40.vce_load", lpos, lctl, "%x", ro->f[NF - 1].own.rb_data_crc);

    int ours_ok = ro->power_ok && ro->zero_ok && ro->off_ok, ref_ok = rf->power_ok && rf->zero_ok && rf->off_ok;
    int ctl_ok = rc->power_ok && rc->zero_ok && rc->off_ok && rc->nz == 0;
    int r1_ok = ro->f[0].r1 == 0;
    for(unsigned f = 0; f < NF; f++) {
        frame_t *o = &ro->f[f], *p = &rf->f[f];
        int stop0 = (o->vce_status & (DF_H264_VCE_STATUS_RUNNING | DF_H264_VCE_STATUS_REASON_MASK)) == 0;
        ours_ok &= o->s_ok && o->load_ok && o->done && o->drained && o->flushed && o->bad_addr == 0 && stop0 &&
                   o->bits > hdr_bits[f] && o->bits % 8 == 0 && o->bits / 8 <= FRAME_SPAN;
        ref_ok &= p->s_ok && p->load_ok && p->done && p->drained && p->flushed && p->bad_addr == 0 &&
                  p->bits > hdr_bits[f];
        ctl_ok &= rc->f[f].s_ok && rc->f[f].own_ok;
        if(f)
            r1_ok &= o->r1 == 1u << 17;
        printk("encode6 f%d %s: ref %d bits stalls %d; ours %d bits stalls %d VCE STATUS %x (stop reason 0 %d)\n", f,
               f ? "P" : "IDR", p->bits, p->stalls, o->bits, o->stalls, o->vce_status, stop0);
    }
    uint32_t crc_ref = our_crc32(sendb[M_REF], sendn[M_REF]), crc_ours = our_crc32(sendb[M_OURS], sendn[M_OURS]);
    int same = sendn[M_OURS] == sendn[M_REF] && crc_ours == crc_ref && sendn[M_REF] > 0;
    for(unsigned i = 0; same && i < sendn[M_REF]; i++)
        same &= sendb[M_OURS][i] == sendb[M_REF][i];
    printk("encode6 summary: ref %d bytes crc32 %x; ours %d bytes crc32 %x; equal %d; control non-zero words %d\n",
           sendn[M_REF], crc_ref, sendn[M_OURS], crc_ours, same, rc->nz);
    t_check("R40.encode6", ours_ok && ref_ok && same && starts && r1_ok && ctl_ok,
            "ours %d B crc32 %x, starts SPS+PPS=%d, r1 ok=%d, 6 frames ok=%d; enc-a-prog %d B crc32 %x "
            "ok=%d; equal=%d; control (VCE unstarted): %d non-zero words",
            sendn[M_OURS], crc_ours, starts, r1_ok, ours_ok, sendn[M_REF], crc_ref, ref_ok, same, rc->nz);
    int pos = ours_ok && ref_ok && same && starts && r1_ok;
    t_fact("vcfw.enc.vce_a.regs", "R40.encode6", pos, ctl_ok, "r1=%x/%x", ro->f[0].r1, ro->f[1].r1);
    t_fact("vcfw.enc.picture_bases", "R40.encode6", pos, ctl_ok, "own-prog-6-frames");
    t_fact("vcfw.enc.pre_vce_intra", "R40.encode6", pos, ctl_ok, "own-prog-p-words");
    t_fact("vcfw.enc.slice_header_sw", "R40.encode6", pos, ctl_ok, "%d+%d-bits", hdr_bits[0], hdr_bits[1]);
    t_fact("h264.regmap.table", "R40.encode6", pos, ctl_ok, "%d-bytes", sendn[M_OURS]);
    t_fact("vpu.alias.l2_coherent", "R40.encode6", pos, ctl_ok, "%x", DF_VPU_ALIAS_L2_COHERENT);
    h264_script_close();
    h264_pwr_snap(&ps);
    h264_pwr_note("exit", &ps);
    t_end();
}
