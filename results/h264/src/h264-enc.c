// Our H.264 intra encoder driver (include/h264-enc.h).  Every register
// sequence below is our own code following what the disassembly of start.elf
// shows its encoder doing (facts vcfw.enc.*, firmware.toml); the VCE program
// and data are the firmware's, loaded into VCE memory as data.
#include "h264-enc.h"
#include "host-dma.h"
#include "dtest.h"
#include "device-facts.h"
#include "our-crc32.h"
#include "vce-enc-a-prog.h"
#include "vce-enc-a-data.h"

#define REG(off)     (DF_H264_BASE_BUS + (off))
#define VCE(off)     (DF_H264_VCE_BASE_BUS + (off))
#define BUS(p)       ((uint32_t)(p) | DF_VPU_ALIAS_L2_COHERENT)

// vcfw.enc.gcke_masks: GCKENAB 0xB7A | bit 0, GCKENAA 0x0C00D9C0 | 0x40400 | bit 0, plus
// the CABAC bit R11 saw live (GCKENAA 0x0C04DDD1, GCKENAB 0xB7B).
#define GCK_A        0x0C04DDD1u
#define GCK_B        0x00000B7Bu
// vcfw.enc.vce_a.param_block: 0x118 bytes at data memory +0x61C (zero for a first slice)
#define PARAM_OFF    0x61Cu
#define PARAM_LEN    0x118u
#define ENCSP_CTL10  0xE88u          // vcfw.enc.frame_reset with ctx[0xB908] = 0 (X-R12CAP2 read 0xE88)
#define ENCICL_FLAGS 0xC000u         // vcfw.enc.slice_setup: R11 ENCICL 0xC0400040, bits 15:14 of the height half
#define PIC_P        (H264_ENC_PIC_BYTES >> 7)   // vcfw.enc.picture_bases: p = pic[8] >> 7

// zeros for the parameter block, in .bss (cleared at boot): as a const array it was a
// 0x118-byte zero fill in .rodata, a 64-byte run of start.elf in the image (R14.image_clean)
static uint32_t zero_blk[PARAM_LEN / 4] __attribute__((aligned(32)));
static uint32_t rb_prog[VCE_ENC_A_PROG_LEN / 4] __attribute__((aligned(32)));
static uint32_t rb_data[VCE_ENC_A_DATA_LEN / 4 + 1] __attribute__((aligned(32)));

// vcfw.enc.qscale: s = {80,90,101,113,127,143}[QP % 6] << (QP / 6); reg4 = s | s << 16
static uint32_t qscale(unsigned qp) {
    static const uint32_t t[6] = { 80, 90, 101, 113, 127, 143 };
    uint32_t v = t[qp % 6] << (qp / 6);
    return v | v << 16;
}

void h264_enc_vce_regs(const h264_enc_cfg_t *c, uint32_t r[16]) {
    unsigned wmb = c->w / 16;
    for(unsigned i = 0; i < 16; i++)
        r[i] = 0;
    // vcfw.enc.vce_a.regs; the values the firmware's baseline IDR left (X-R12CAP1/2 U-REG)
    // are noted where the disassembly leaves them open.
    r[0] = 0;                 // descriptor A reg0 (vcfw.enc.vce_a.entry_pc notes)
    r[1] = c->p ? 1u << 17 : 0; // slice flags: bit 17 P slice (R15 baseline P frames: 0x20000);
                              // ctx[0xB908] = 0 (ENCSP +0x10 read 0xE88), firmware IDR left 0
    r[2] = 0 | 1u << 8;       // picture indices: input 0, reconstruction 1 (firmware 0x100)
    r[3] = c->qp;             // ctx[0xD26C]: firmware 0xA with its QP 10 stream
    r[4] = qscale(c->qp);     // firmware 0xFE00FE = qscale(10)
    r[5] = wmb * c->rows;     // MBs in this run: wMB * rows (the firmware's copy is counted down to -1)
    r[6] = wmb;               // firmware 4
    r[7] = 0;                 // first MB
    r[8] = 0x10000;
    r[9] = 0x200000;          // ctx[316]: firmware 0x200000
    r[10] = c->r10_bus;       // our {3, pointer} area (firmware's is on its stack)
    // r11..r15 = 0 (r14: gp[4088] = 0 path, r15 = ctx[0xB634]: firmware left 0)
}

uint32_t h264_enc_r10_init(volatile uint32_t *a) {
    for(unsigned i = 0; i < H264_ENC_R10_WORDS; i++)
        a[i] = 0;
    a[4] = 3;
    a[5] = BUS(&a[0]);
    dev_barrier();
    return BUS(&a[4]);
}

void h264_enc_s_gates(h264_script_t *s) {
    h264_s_write(s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
    h264_s_write(s, REG(DF_H264_GCKENAB_OFF), GCK_B);
    h264_s_write(s, REG(DF_H264_GCKENAA_OFF), GCK_A);
    h264_s_read(s, REG(DF_H264_GCKENAB_OFF));
    h264_s_read(s, REG(DF_H264_GCKENAA_OFF));
    h264_s_read(s, VCE(DF_H264_VCE_STATUS_OFF));
}

static int dma(unsigned ch, uint32_t dst, uint32_t src, uint32_t n) {
    host_dma_diag_t d;
    memset(&d, 0, sizeof d);
    return host_dma_copy(ch, dst, src, n, HOST_DMA_TI_RAM, HOST_DMA_TIMEOUT_US, &d) == HOST_DMA_OK;
}

// DMA read-back of the regions program A and data A occupy, CRC32 of each and the
// number of 0xDEADBEEF words (what the fabric returns with the block down, R7)
int h264_enc_vce_readback(unsigned ch, h264_enc_rb_t *r) {
    memset(r, 0, sizeof *r);
    memset(rb_prog, 0xC3, sizeof rb_prog);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = dma(ch, HW_RAM_BUS(rb_prog), VCE(DF_H264_VCE_PROG_MEM_OFF), VCE_ENC_A_PROG_LEN) &&
                dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF), VCE_ENC_A_DATA_LEN);
    dev_barrier();
    r->prog_crc = our_crc32(rb_prog, VCE_ENC_A_PROG_LEN);
    r->data_crc = our_crc32(rb_data, VCE_ENC_A_DATA_LEN);
    for(unsigned i = 0; i < VCE_ENC_A_PROG_LEN / 4; i++)
        r->prog_dead += rb_prog[i] == 0xDEADBEEFu;
    for(unsigned i = 0; i < VCE_ENC_A_DATA_LEN / 4; i++)
        r->data_dead += rb_data[i] == 0xDEADBEEFu;
    r->prog_w0 = rb_prog[0];
    r->data_w0 = rb_data[0];
    t_note("VCE read-back by DMA (dma ok=%d): program memory %x..+%x crc32 %x (%d of %d words "
           "0xDEADBEEF, word 0 %x); data memory %x..+%x crc32 %x (%d of %d words 0xDEADBEEF, "
           "word 0 %x)", r->dma_ok, VCE(DF_H264_VCE_PROG_MEM_OFF), VCE_ENC_A_PROG_LEN, r->prog_crc,
           r->prog_dead, VCE_ENC_A_PROG_LEN / 4, r->prog_w0, VCE(DF_H264_VCE_DATA_MEM_OFF),
           VCE_ENC_A_DATA_LEN, r->data_crc, r->data_dead, VCE_ENC_A_DATA_LEN / 4, r->data_w0);
    return r->dma_ok ? 0 : -1;
}

int h264_enc_vce_load(unsigned ch, h264_enc_load_t *r) {
    memset(r, 0, sizeof *r);
    // the firmware image sits at its link address in VC RAM, readable by the ARM
    // (H6: host-vcram, image identical to start.elf's PT_LOAD segments)
    const uint8_t *fp = (const uint8_t *)VCE_ENC_A_PROG_VC, *fd = (const uint8_t *)VCE_ENC_A_DATA_VC;
    r->fw_prog_crc = our_crc32(fp, VCE_ENC_A_PROG_LEN);
    r->fw_data_crc = our_crc32(fd, VCE_ENC_A_DATA_LEN);
    r->src_ok = r->fw_prog_crc == VCE_ENC_A_PROG_CRC32 && r->fw_data_crc == VCE_ENC_A_DATA_CRC32;
    t_note("VCE load source: data file %s, start.elf offset %x, length %x, recorded crc32 %x; "
           "source VC %x crc32 %x (equal=%d)", VCE_ENC_A_PROG_NAME, VCE_ENC_A_PROG_FILE_OFF,
           VCE_ENC_A_PROG_LEN, VCE_ENC_A_PROG_CRC32, VCE_ENC_A_PROG_VC, r->fw_prog_crc,
           r->fw_prog_crc == VCE_ENC_A_PROG_CRC32);
    t_note("VCE load source: data file %s, start.elf offset %x, length %x, recorded crc32 %x; "
           "source VC %x crc32 %x (equal=%d)", VCE_ENC_A_DATA_NAME, VCE_ENC_A_DATA_FILE_OFF,
           VCE_ENC_A_DATA_LEN, VCE_ENC_A_DATA_CRC32, VCE_ENC_A_DATA_VC, r->fw_data_crc,
           r->fw_data_crc == VCE_ENC_A_DATA_CRC32);
    if(!r->src_ok) {
        t_note("VCE load refused: source crc32 differs from the data file");
        return -1;
    }
    // vcfw.vce.loadprogram_copy / loaddata_copy
    r->dma_ok = dma(ch, VCE(DF_H264_VCE_PROG_MEM_OFF), HW_RAM_BUS(fp), VCE_ENC_A_PROG_LEN) &&
                dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF), HW_RAM_BUS(fd), VCE_ENC_A_DATA_LEN);
    // read back what landed, before the parameter block is cleared
    h264_enc_rb_t rb;
    r->dma_ok &= h264_enc_vce_readback(ch, &rb) == 0;
    r->rb_prog_crc = rb.prog_crc;
    r->rb_data_crc = rb.data_crc;
    r->prog_ok = rb.prog_crc == VCE_ENC_A_PROG_CRC32;
    r->data_ok = rb.data_crc == VCE_ENC_A_DATA_CRC32;
    t_note("VCE load: %s read back crc32 %x (= recorded %x: %d); %s read back crc32 %x (= recorded "
           "%x: %d)", VCE_ENC_A_PROG_NAME, rb.prog_crc, VCE_ENC_A_PROG_CRC32, r->prog_ok,
           VCE_ENC_A_DATA_NAME, rb.data_crc, VCE_ENC_A_DATA_CRC32, r->data_ok);
    // then the parameter block (in-patch), zero for a first slice, checked by read-back
    r->dma_ok = r->dma_ok && dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF + PARAM_OFF), HW_RAM_BUS(zero_blk),
                                 PARAM_LEN);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = r->dma_ok && dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF + PARAM_OFF),
                                 PARAM_LEN);
    dev_barrier();
    unsigned bad = 0;
    for(unsigned i = 0; i < PARAM_LEN / 4; i++)
        bad += rb_data[i] != 0;
    r->param_ok = bad == 0;
    t_note("VCE load: parameter block +%x..+%x zeroed, read back %d non-zero words (ok=%d); dma %d",
           PARAM_OFF, PARAM_OFF + PARAM_LEN - 1, bad, r->param_ok, r->dma_ok);
    return r->dma_ok && r->prog_ok && r->data_ok && r->param_ok ? 0 : -1;
}

// (R40) enc-a-data alone: the VCE's codec-address table for ldio / stio with b bit 0 set (docs/vce-isa.md),
// copied from the firmware's RAM copy after the CRC32 check and read back, then the parameter block
// zeroed as above; VCE program memory is not touched (prog_ok reports "not loaded" as 1)
int h264_enc_vce_load_data(unsigned ch, h264_enc_load_t *r) {
    memset(r, 0, sizeof *r);
    const uint8_t *fd = (const uint8_t *)VCE_ENC_A_DATA_VC;
    r->fw_data_crc = our_crc32(fd, VCE_ENC_A_DATA_LEN);
    r->src_ok = r->fw_data_crc == VCE_ENC_A_DATA_CRC32;
    t_note("VCE data load source: data file %s, start.elf offset %x, length %x, recorded crc32 %x; "
           "source VC %x crc32 %x (equal=%d); no program loaded", VCE_ENC_A_DATA_NAME, VCE_ENC_A_DATA_FILE_OFF,
           VCE_ENC_A_DATA_LEN, VCE_ENC_A_DATA_CRC32, VCE_ENC_A_DATA_VC, r->fw_data_crc, r->src_ok);
    if(!r->src_ok) {
        t_note("VCE data load refused: source crc32 differs from the data file");
        return -1;
    }
    r->dma_ok = dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF), HW_RAM_BUS(fd), VCE_ENC_A_DATA_LEN);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = r->dma_ok && dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF), VCE_ENC_A_DATA_LEN);
    dev_barrier();
    r->rb_data_crc = our_crc32(rb_data, VCE_ENC_A_DATA_LEN);
    r->data_ok = r->dma_ok && r->rb_data_crc == VCE_ENC_A_DATA_CRC32;
    r->prog_ok = 1;
    r->dma_ok = r->dma_ok && dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF + PARAM_OFF), HW_RAM_BUS(zero_blk),
                                 PARAM_LEN);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = r->dma_ok && dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF + PARAM_OFF),
                                 PARAM_LEN);
    dev_barrier();
    unsigned bad = 0;
    for(unsigned i = 0; i < PARAM_LEN / 4; i++)
        bad += rb_data[i] != 0;
    r->param_ok = bad == 0;
    t_note("VCE data load: %s read back crc32 %x (= recorded %x: %d); parameter block +%x..+%x zeroed, "
           "%d non-zero words; dma %d", VCE_ENC_A_DATA_NAME, r->rb_data_crc, VCE_ENC_A_DATA_CRC32, r->data_ok,
           PARAM_OFF, PARAM_OFF + PARAM_LEN - 1, bad, r->dma_ok);
    return r->dma_ok && r->data_ok && r->param_ok ? 0 : -1;
}

unsigned h264_enc_s_open(h264_script_t *s, const h264_enc_cfg_t *c) {
    h264_s_write(s, REG(DF_H264_SG_BUF_START_OFF), c->out_bus | 1);
    h264_s_write(s, REG(DF_H264_SG_BUF_END_OFF), c->out_bus + c->out_bytes);
    h264_s_write(s, REG(DF_H264_SG_BUF_ADDR_OFF), c->out_bus);
    h264_s_write(s, REG(DF_H264_SG_BUF_MARK_OFF), c->out_bus + c->out_bytes);
    h264_s_write(s, REG(DF_H264_SG_PUTSYM_OFF), DF_H264_SG_PUTSYM_LOADADDR);
    return h264_s_poll(s, REG(DF_H264_SG_BUF_ADDR_OFF), 0xFFFFFFFFu, c->out_bus, 1000);
}

static void picture(h264_script_t *s, unsigned n, uint32_t pic) {
    // vcfw.enc.picture_bases (0x0EDF6920)
    uint32_t stripe = (PIC_P << 16) | (PIC_P << 2) | 1;
    h264_s_write(s, REG(0x40900), stripe);
    h264_s_write(s, REG(0x40C00 + 8 * n), pic);
    h264_s_write(s, REG(0x40C04 + 8 * n), pic + H264_ENC_PIC_C_OFF);
    h264_s_write(s, REG(0x60044C + 4 * n), pic);
    if(n == 0)
        h264_s_write(s, REG(0x600460), pic + H264_ENC_PIC_C_OFF);
    h264_s_write(s, REG(0x600448), stripe);
}

unsigned h264_enc_s_frame(h264_script_t *s, const h264_enc_cfg_t *c) {
    unsigned wmb = c->w / 16, hmb = c->h / 16;
    // vcfw.enc.frame_reset (0x0EDF674E)
    h264_s_write(s, REG(DF_H264_VCCNTL_OFF), 0x80000000u);
    h264_s_write(s, REG(0x4408C4), 0x900);
    h264_s_write(s, REG(0x4408D8), 18);
    h264_s_rmw(s, REG(0x40804), 1u << 28, 1u << 28);
    h264_s_write(s, REG(0x500100), 0);
    h264_s_write(s, REG(0x500104), 0);
    h264_s_write(s, REG(0x104), 0);
    h264_s_write(s, REG(DF_H264_MAINCTL_OFF), 0);
    h264_s_write(s, REG(0x601034), 0);
    h264_s_write(s, REG(0x60041C), 0xFF);
    h264_s_write(s, REG(0x600470), 0);
    h264_s_write(s, REG(0x600474), 0);
    h264_s_write(s, REG(0x504010), ENCSP_CTL10);
    // vcfw.enc.picture_bases: input (0); a second picture only if given (n != 0 adds the
    // VCCACHE request + busy wait).  The firmware's IDR sets only n = 0 (R11/X-R12CAP2:
    // FME_REFBASE0 +0x450 kept its reset value 0x1000).
    picture(s, 0, c->in_bus);
    unsigned ip = h264_s_read(s, REG(0x4408D8));
    if(c->rec_bus) {
        picture(s, 1, c->rec_bus);
        h264_s_write(s, REG(DF_H264_VCCACHECTL_OFF), c->rec_bus | 1);
        ip = h264_s_poll(s, REG(0x4408D8), 1, 0, 100000);
    }
    // vcfw.enc.fme_frame_regs (0x0EDF69A0), I pass
    h264_s_write(s, REG(0x600420), (hmb << 20) + wmb);
    h264_s_write(s, REG(0x600468), c->p ? 15 : 5);
    // vcfw.enc.slice_setup (0x0ED1BAC0): ctx[456] = 1 (reg2), ctx[460] = 0
    h264_s_write(s, REG(0x6010C0), 1u << 16);
    h264_s_rmw(s, REG(0x8064), 1, 1);
    h264_s_write(s, REG(0x80C0), 0);
    h264_s_rmw(s, REG(0x8064), 1, 0);
    h264_s_write(s, REG(0x80C0), 0x100);
    h264_s_write(s, REG(0x724), 0);
    h264_s_write(s, REG(0x500100), c->w | (c->h | ENCICL_FLAGS) << 16);
    h264_s_write(s, REG(0x600420), (hmb << 20) | (wmb << 4));
    return ip;
}

void h264_enc_s_bits(h264_script_t *s, const uint8_t *b, unsigned nbits, int putsym) {
    unsigned pos = 0;
    while(pos < nbits) {
        unsigned n = nbits - pos > 16 ? 16 : nbits - pos;
        uint32_t v = 0;
        for(unsigned i = 0; i < n; i++, pos++)
            v = v << 1 | ((b[pos / 8] >> (7 - pos % 8)) & 1);
        h264_s_write(s, REG(DF_H264_SG_SYMBOL_OFF), v);
        if(putsym)
            h264_s_write(s, REG(DF_H264_SG_PUTSYM_OFF), n);
    }
}

unsigned h264_enc_s_vce(h264_script_t *s, const h264_enc_cfg_t *c, int start, uint32_t limit) {
    uint32_t r[16];
    h264_enc_vce_regs(c, r);
    // the slice encoder's MB range (0x0EDC3824-0x0EDC383E): (MBs - 1) << 16 | y << 8 | x
    if(c->mbctl)
        h264_s_write(s, REG(0x600464), (c->w / 16 * c->rows - 1) << 16 | c->row0 << 8);
    // vcfw.enc.pre_vce_intra (0x0ED160CE): FME_SEARCHSIZE, FRAMESIZE = ENCICL value
    h264_s_write(s, REG(0x600424), 0xFFFF);
    h264_s_write(s, REG(0x104), c->w | (c->h | ENCICL_FLAGS) << 16);
    if(c->p) {
        unsigned wmb = c->w / 16, hmb = c->h / 16;
        // our choice: lambda = the low half of qscale(QP).  The firmware's P frames at QP 20
        // left FME_LAMBDA +0x41C = 0x328 = qscale(20) & 0xFFFF (R15-20261119-155117.log).
        uint32_t lam = qscale(c->qp) & 0xFFFF;
        // vcfw.enc.pre_vce_intra, P part (0x0ED16118-0x0ED1623E): MINIMODE EXTRACOST_MODE1..3
        // = lambda >> 8, >> 8, >> 7; +0x3000/+0x3004/+0x340 default branch (0x0ED161C2);
        // MINIMODE_SETTINGS +0x601034 = 3 (ctx[260] <= 1 branch, R15 read 3)
        h264_s_write(s, REG(0x60101C), lam >> 8);
        h264_s_write(s, REG(0x601020), lam >> 8);
        h264_s_write(s, REG(0x601024), lam >> 7);
        h264_s_write(s, REG(0x3000), 0x100401);
        h264_s_write(s, REG(0x3004), 0);
        h264_s_write(s, REG(0x340), 1);
        h264_s_write(s, REG(0x601034), 3);
        // vcfw.enc.fme_auto_rows (0x0ECDBDF4, FME_VERSION 0xFE24 < 0xFE2C branch)
        h264_s_write(s, REG(0x600424), 0xFFFF);
        h264_s_write(s, REG(0x600450), c->rec_bus);
        h264_s_write(s, REG(0x60041C), lam);
        h264_s_write(s, REG(0x600470), (4 * wmb + 4) << 16 | 4 | (2 - 1));
        h264_s_write(s, REG(0x600474), c->cand_bus);
        h264_s_write(s, REG(0x600400), 0x600);
        h264_s_write(s, REG(0x600404), 0);
        h264_s_write(s, REG(0x600478), 0x800080 | (hmb - 1));
    }
    for(unsigned i = 0; i < 16; i++)
        h264_s_write(s, VCE(DF_H264_VCE_REGS_OFF + 4 * i), r[i]);
    if(!start)
        return h264_s_read(s, VCE(DF_H264_VCE_STATUS_OFF));
    // vcfw.vce.start_sequence; program A: no +0x28 write (vcfw.enc.vce_a.flags)
    h264_s_write(s, VCE(DF_H264_VCE_CONTROL_OFF), 0);
    h264_s_write(s, VCE(DF_H264_VCE_PC_PF0_OFF), DF_VCFW_ENC_VCE_A_ENTRY_PC);
    h264_s_write(s, VCE(DF_H264_VCE_REG24_OFF), 0xFF);
    h264_s_write(s, VCE(DF_H264_VCE_CONTROL_OFF), DF_H264_VCE_CONTROL_SET_RUN);
    return h264_s_poll(s, VCE(DF_H264_VCE_STATUS_OFF),
                       DF_H264_VCE_STATUS_RUNNING | DF_H264_VCE_STATUS_REASON_MASK, 0, limit);
}

unsigned h264_enc_s_drain(h264_script_t *s, uint32_t limit) {
    unsigned i = h264_s_poll(s, REG(0x4408E0), 0xC0C0C0C0u, 0, limit);
    h264_s_poll(s, REG(0x4408E4), 0xC0C0C0C0u, 0, limit);
    h264_s_poll(s, REG(0x4408C4), 0x7Fu << 19, 0, limit);
    return i;
}

void h264_enc_print_writes(const h264_script_t *s, const char *tag) {
    for(unsigned i = 0; i < s->n; i++) {
        const h264_op_t *o = &s->ops[i];
        unsigned op = o->op & 0xFF;
        if(op != H264_OP_WRITE && op != H264_OP_RMW)
            continue;
        int vce = o->addr >= DF_H264_VCE_BASE_BUS && o->addr < DF_H264_VCE_BASE_BUS + 0x100000;
        uint32_t off = o->addr - (vce ? DF_H264_VCE_BASE_BUS : DF_H264_BASE_BUS);
        if(op == H264_OP_WRITE)
            printk("%s op %d write %s+%x=%x\n", tag, i, vce ? "VCE" : "", off, o->value);
        else
            printk("%s op %d rmw %s+%x mask %x = %x\n", tag, i, vce ? "VCE" : "", off, o->mask,
                   o->value);
    }
}
