#ifndef __H264_DEC_H__
#define __H264_DEC_H__
// Our H.264 decoder driver: the register sequence start.elf's decoder uses for
// one slice (facts vcfw.dec.*, firmware.toml), written from our own source and
// run as op lists by our VPU script program (h264-script.h).  The slice-data
// decoding is the hardware's: the decoder VCE program and data (extracted from
// start.elf under the VCE microcode ruling, code/vce/extract.toml dec-prog /
// dec-data) are DMA-copied into VCE memory by the ARM and launched here.  No
// firmware function is called.
#include "host.h"
#include "h264-script.h"

typedef struct {
    uint32_t fw_prog_crc, fw_data_crc;     // CRC32 of the firmware's loaded copies (VC RAM)
    uint32_t rb_prog_crc, rb_data_crc;     // CRC32 of the DMA read-back after the copy
    int src_ok, prog_ok, data_ok, dma_ok;
} h264_dec_load_t;

typedef struct {
    uint32_t prog_crc, data_crc;
    unsigned prog_dead, data_dead;         // words reading 0xDEADBEEF
    uint32_t prog_w0, data_w0;
    int dma_ok;
} h264_dec_rb_t;

// check the firmware's loaded decoder VCE program / data against the data files'
// CRC32s (no load on a mismatch), DMA them into VCE program / data memory and
// read both regions back by DMA.  The VCE must be stopped and gated on.  0 if
// everything matched.
int  h264_dec_vce_load(unsigned dma_ch, h264_dec_load_t *r);
// DMA read-back of the regions dec-prog / dec-data occupy (printed); usable with
// the block down (the control).
int  h264_dec_vce_readback(unsigned dma_ch, h264_dec_rb_t *r);
// DMA <len> bytes (multiple of 4) from ARM RAM <src> into VCE data memory at
// <off> and read them back; 0 if the read-back equals the source.
int  h264_dec_vce_patch(unsigned dma_ch, uint32_t off, const void *src, uint32_t len);
// our own VCE program: <plen> bytes at <prog> into VCE program memory +0, <dlen> bytes of its
// data image into data memory +<doff>, both read back by DMA; 0 if both read-backs equal
typedef struct {
    unsigned prog_len, data_len;
    uint32_t prog_crc, data_crc;           // CRC32 of what we load
    uint32_t rb_prog_crc, rb_data_crc;     // CRC32 of the DMA read-back
    int dma_ok, prog_ok, data_ok;
} h264_own_load_t;
int  h264_vce_own_load(unsigned dma_ch, const uint32_t *prog, unsigned plen, const uint32_t *data,
                       uint32_t doff, unsigned dlen, h264_own_load_t *r);
// read back <plen> bytes of program memory and <dlen> bytes of data memory at +<doff> by DMA
// (no copy), with the 0xDEADBEEF word counts; usable with the block down (R32's control)
typedef struct {
    uint32_t prog_crc, data_crc, prog_w0, data_w0;
    unsigned prog_dead, data_dead;
    int dma_ok;
} h264_own_rb_t;
int  h264_vce_own_readback(unsigned dma_ch, unsigned plen, uint32_t doff, unsigned dlen, h264_own_rb_t *r);
#endif
