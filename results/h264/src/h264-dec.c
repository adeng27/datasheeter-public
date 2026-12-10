// Our H.264 decoder driver (include/h264-dec.h): VCE program/data loading.
// The VCE program and data are the firmware's, loaded into VCE memory as data
// after their CRC32 matched our data files; nothing here executes them.
#include "h264-dec.h"
#include "host-dma.h"
#include "dtest.h"
#include "device-facts.h"
#include "our-crc32.h"
#include "vce-dec-prog.h"
#include "vce-dec-data.h"

#define VCE(off)     (DF_H264_VCE_BASE_BUS + (off))

static uint32_t rb_prog[VCE_DEC_PROG_LEN / 4 + 1] __attribute__((aligned(32)));
// (R40: at least 4 KiB, so an own load can zero data memory below an image at +0x1000)
#define RB_DATA_WORDS (VCE_DEC_DATA_LEN / 4 + 1 > 0x400 ? VCE_DEC_DATA_LEN / 4 + 1 : 0x400)
static uint32_t rb_data[RB_DATA_WORDS] __attribute__((aligned(32)));

static int dma(unsigned ch, uint32_t dst, uint32_t src, uint32_t n) {
    host_dma_diag_t d;
    memset(&d, 0, sizeof d);
    return host_dma_copy(ch, dst, src, n, HOST_DMA_TI_RAM, HOST_DMA_TIMEOUT_US, &d) == HOST_DMA_OK;
}

int h264_dec_vce_readback(unsigned ch, h264_dec_rb_t *r) {
    memset(r, 0, sizeof *r);
    memset(rb_prog, 0xC3, sizeof rb_prog);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = dma(ch, HW_RAM_BUS(rb_prog), VCE(DF_H264_VCE_PROG_MEM_OFF), VCE_DEC_PROG_LEN) &&
                dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF), VCE_DEC_DATA_LEN);
    dev_barrier();
    r->prog_crc = our_crc32(rb_prog, VCE_DEC_PROG_LEN);
    r->data_crc = our_crc32(rb_data, VCE_DEC_DATA_LEN);
    for(unsigned i = 0; i < VCE_DEC_PROG_LEN / 4; i++)
        r->prog_dead += rb_prog[i] == 0xDEADBEEFu;
    for(unsigned i = 0; i < VCE_DEC_DATA_LEN / 4; i++)
        r->data_dead += rb_data[i] == 0xDEADBEEFu;
    r->prog_w0 = rb_prog[0];
    r->data_w0 = rb_data[0];
    t_note("VCE read-back by DMA (dma ok=%d): program memory %x..+%x crc32 %x (%d of %d words "
           "0xDEADBEEF, word 0 %x)", r->dma_ok, VCE(DF_H264_VCE_PROG_MEM_OFF), VCE_DEC_PROG_LEN,
           r->prog_crc, r->prog_dead, VCE_DEC_PROG_LEN / 4, r->prog_w0);
    t_note("VCE read-back by DMA: data memory %x..+%x crc32 %x (%d of %d words 0xDEADBEEF, "
           "word 0 %x)", VCE(DF_H264_VCE_DATA_MEM_OFF), VCE_DEC_DATA_LEN, r->data_crc,
           r->data_dead, VCE_DEC_DATA_LEN / 4, r->data_w0);
    return r->dma_ok ? 0 : -1;
}

int h264_dec_vce_load(unsigned ch, h264_dec_load_t *r) {
    memset(r, 0, sizeof *r);
    // the firmware image sits at its link address in VC RAM, readable by the ARM (H6)
    const uint8_t *fp = (const uint8_t *)VCE_DEC_PROG_VC, *fd = (const uint8_t *)VCE_DEC_DATA_VC;
    r->fw_prog_crc = our_crc32(fp, VCE_DEC_PROG_LEN);
    r->fw_data_crc = our_crc32(fd, VCE_DEC_DATA_LEN);
    r->src_ok = r->fw_prog_crc == VCE_DEC_PROG_CRC32 && r->fw_data_crc == VCE_DEC_DATA_CRC32;
    t_note("VCE load source: data file %s, start.elf offset %x, length %x, recorded crc32 %x; "
           "source VC %x crc32 %x (equal=%d)", VCE_DEC_PROG_NAME, VCE_DEC_PROG_FILE_OFF,
           VCE_DEC_PROG_LEN, VCE_DEC_PROG_CRC32, VCE_DEC_PROG_VC, r->fw_prog_crc,
           r->fw_prog_crc == VCE_DEC_PROG_CRC32);
    t_note("VCE load source: data file %s, start.elf offset %x, length %x, recorded crc32 %x; "
           "source VC %x crc32 %x (equal=%d)", VCE_DEC_DATA_NAME, VCE_DEC_DATA_FILE_OFF,
           VCE_DEC_DATA_LEN, VCE_DEC_DATA_CRC32, VCE_DEC_DATA_VC, r->fw_data_crc,
           r->fw_data_crc == VCE_DEC_DATA_CRC32);
    if(!r->src_ok) {
        t_note("VCE load refused: source crc32 differs from the data file");
        return -1;
    }
    // vcfw.vce.loadprogram_copy / loaddata_copy
    r->dma_ok = dma(ch, VCE(DF_H264_VCE_PROG_MEM_OFF), HW_RAM_BUS(fp), VCE_DEC_PROG_LEN) &&
                dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF), HW_RAM_BUS(fd), VCE_DEC_DATA_LEN);
    h264_dec_rb_t rb;
    r->dma_ok &= h264_dec_vce_readback(ch, &rb) == 0;
    r->rb_prog_crc = rb.prog_crc;
    r->rb_data_crc = rb.data_crc;
    r->prog_ok = rb.prog_crc == VCE_DEC_PROG_CRC32;
    r->data_ok = rb.data_crc == VCE_DEC_DATA_CRC32;
    t_note("VCE load: %s read back crc32 %x (= recorded %x: %d); %s read back crc32 %x (= recorded "
           "%x: %d)", VCE_DEC_PROG_NAME, rb.prog_crc, VCE_DEC_PROG_CRC32, r->prog_ok,
           VCE_DEC_DATA_NAME, rb.data_crc, VCE_DEC_DATA_CRC32, r->data_ok);
    return r->dma_ok && r->prog_ok && r->data_ok ? 0 : -1;
}

int h264_dec_vce_patch(unsigned ch, uint32_t off, const void *src, uint32_t len) {
    if(len > sizeof rb_data || (len & 3))
        return -1;
    dev_barrier();
    int ok = dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF + off), HW_RAM_BUS(src), len);
    memset(rb_data, 0xC3, len);
    dev_barrier();
    ok = ok && dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF + off), len);
    dev_barrier();
    ok = ok && memcmp(rb_data, src, len) == 0;
    t_note("VCE data patch +%x..+%x (%d bytes) from %x: crc32 %x, read back equal=%d", off,
           off + len - 1, len, HW_RAM_BUS(src), our_crc32(src, len), ok);
    return ok ? 0 : -1;
}

// ---- our own VCE program (R31): built from vce/src/*.vasm by tools/vce-as.py in the make
int h264_vce_own_load(unsigned ch, const uint32_t *prog, unsigned plen, const uint32_t *data, uint32_t doff,
                      unsigned dlen, h264_own_load_t *r) {
    memset(r, 0, sizeof *r);
    if(plen > sizeof rb_prog || dlen > sizeof rb_data || (plen & 3) || (dlen & 3))
        return -1;
    r->prog_len = plen;
    r->data_len = dlen;
    r->prog_crc = our_crc32(prog, plen);
    r->data_crc = our_crc32(data, dlen);
    dev_barrier();
    r->dma_ok = dma(ch, VCE(DF_H264_VCE_PROG_MEM_OFF), HW_RAM_BUS(prog), plen) &&
                dma(ch, VCE(DF_H264_VCE_DATA_MEM_OFF + doff), HW_RAM_BUS(data), dlen);
    memset(rb_prog, 0xC3, sizeof rb_prog);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = r->dma_ok && dma(ch, HW_RAM_BUS(rb_prog), VCE(DF_H264_VCE_PROG_MEM_OFF), plen) &&
                dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF + doff), dlen);
    dev_barrier();
    r->rb_prog_crc = our_crc32(rb_prog, plen);
    r->rb_data_crc = our_crc32(rb_data, dlen);
    r->prog_ok = r->dma_ok && r->rb_prog_crc == r->prog_crc;
    r->data_ok = r->dma_ok && r->rb_data_crc == r->data_crc;
    return r->prog_ok && r->data_ok ? 0 : -1;
}

// the same regions read back only (no copy), counting 0xDEADBEEF words: usable with the block down (R32)
int h264_vce_own_readback(unsigned ch, unsigned plen, uint32_t doff, unsigned dlen, h264_own_rb_t *r) {
    memset(r, 0, sizeof *r);
    if(plen > sizeof rb_prog || dlen > sizeof rb_data || (plen & 3) || (dlen & 3))
        return -1;
    memset(rb_prog, 0xC3, sizeof rb_prog);
    memset(rb_data, 0xC3, sizeof rb_data);
    dev_barrier();
    r->dma_ok = dma(ch, HW_RAM_BUS(rb_prog), VCE(DF_H264_VCE_PROG_MEM_OFF), plen) &&
                dma(ch, HW_RAM_BUS(rb_data), VCE(DF_H264_VCE_DATA_MEM_OFF + doff), dlen);
    dev_barrier();
    r->prog_crc = our_crc32(rb_prog, plen);
    r->data_crc = our_crc32(rb_data, dlen);
    for(unsigned i = 0; i < plen / 4; i++)
        r->prog_dead += rb_prog[i] == 0xDEADBEEFu;
    for(unsigned i = 0; i < dlen / 4; i++)
        r->data_dead += rb_data[i] == 0xDEADBEEFu;
    r->prog_w0 = rb_prog[0];
    r->data_w0 = rb_data[0];
    return r->dma_ok ? 0 : -1;
}
