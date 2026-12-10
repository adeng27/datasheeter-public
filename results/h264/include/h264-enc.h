#ifndef __H264_ENC_H__
#define __H264_ENC_H__
// Our H.264 intra encoder driver: the register sequence start.elf's encoder
// uses for one frame (facts vcfw.enc.*, firmware.toml), written from our own
// source, run as op lists by our VPU script program (h264-script.h).  The
// macroblock layer is the hardware's: VCE program A (extracted from start.elf
// under the VCE microcode ruling, code/vce/extract.toml) loaded into VCE
// memory by ARM DMA and launched here.  No firmware function is called.
#include "host.h"
#include "h264-script.h"

#define H264_ENC_PIC_BYTES  0x5800u   // one picture: column stride pic[8] = p << 7, p = 0xB0
                                      // (vcfw.enc.picture_bases; R11 FME +0x448 = 0xB002C1)
#define H264_ENC_PIC_C_OFF  0x3000u   // CbCr after luma (R11: FME_CURBASE_UV - FME_CURBASE)
#define H264_ENC_R10_WORDS  8u        // our VCE reg10 area (see h264_enc_r10_init)
#define H264_ENC_CAND_BYTES 4096u     // our choice: FME_AUTOADDR area, row stride 4 * wMB + 4
                                      // (vcfw.enc.fme_auto_rows); ours is zeroed, no CME run

typedef struct {
    unsigned w, h, qp;          // pixels (multiples of 16, w <= 128); slice QP
    uint32_t in_bus, rec_bus;   // input / second picture (0x4 alias, PIC_BYTES each; rec 0 = none)
                                // in_bus 4 KiB aligned: the reconstruction goes to in_bus
                                // & ~0xFFF (q.h264.p_recon_mismatch, R17-20261119-165112)
    uint32_t out_bus, out_bytes;// bitstream buffer (0x4 alias)
    uint32_t r10_bus;           // the area h264_enc_r10_init filled (0x4 alias)
    unsigned row0, rows;        // this VCE run's MB rows (one run per chunk of rows)
    int mbctl;                  // write CMB_CTL +0x600464 = (MBs - 1) << 16 | y << 8 | x per run
    int p;                      // P slice: rec_bus is the reference picture (FME +0x450), VCE r1
                                // bit 17, the P-only pre-VCE writes and the FME auto set-up
    uint32_t cand_bus;          // P: FME_AUTOADDR buffer (H264_ENC_CAND_BYTES, 0x4 alias)
} h264_enc_cfg_t;

typedef struct {
    uint32_t fw_prog_crc, fw_data_crc;     // CRC32 of the firmware's loaded copies (VC RAM)
    uint32_t rb_prog_crc, rb_data_crc;     // CRC32 of the DMA read-back after the copy
    int src_ok;                            // source CRC32s equal the data files' (else no load)
    int prog_ok, data_ok;                  // read-back CRC32s equal the data files'
    int param_ok;                          // parameter block reads back zero
    int dma_ok;
} h264_enc_load_t;

typedef struct {
    uint32_t prog_crc, data_crc;           // CRC32 of program A's / data A's regions
    unsigned prog_dead, data_dead;         // words reading 0xDEADBEEF
    uint32_t prog_w0, data_w0;
    int dma_ok;
} h264_enc_rb_t;

// VCE register values for program A (vcfw.enc.vce_a.regs): index 0..15.
void h264_enc_vce_regs(const h264_enc_cfg_t *c, uint32_t r[16]);
// fill the 8-word area reg10 points at: words 0..3 scratch (0), word 4 = 3,
// word 5 = bus address of word 0 (X-R12CAP2: firmware's {3, reg10 - 16}).
// Returns the bus address of word 4 (what reg10 gets).
uint32_t h264_enc_r10_init(volatile uint32_t *area);

// VCE stopped and both gate words on (vcfw.enc.gcke_masks: B first, then A).
void h264_enc_s_gates(h264_script_t *s);
// check the firmware's loaded VCE program A / data A against the data files'
// CRC32s (no load on a mismatch), DMA them into VCE program / data memory, read
// both regions back by DMA and compare their CRC32s with the data files', then
// zero the parameter block and read it back.  The VCE must be stopped and gated
// on.  0 if everything matched.
int  h264_enc_vce_load(unsigned dma_ch, h264_enc_load_t *r);
// (R40) enc-a-data alone (the VCE's codec-address table), then the parameter block zeroed
int  h264_enc_vce_load_data(unsigned dma_ch, h264_enc_load_t *r);
// DMA read-back of the VCE program / data memory regions program A and data A
// occupy (printed); usable with the block down (the control).
int  h264_enc_vce_readback(unsigned dma_ch, h264_enc_rb_t *r);
// symbol generator buffer open (vcfw.enc.encsn_open) with MARK = END (R10),
// then the 0x7000 load and a poll until BUFADDR reads the buffer.
// Returns the poll's op index.
unsigned h264_enc_s_open(h264_script_t *s, const h264_enc_cfg_t *c);
// frame reset, picture bases (input index 0, reconstruction index 1), FME frame
// registers and the slice set-up (vcfw.enc.frame_reset, .picture_bases,
// .fme_frame_regs, .slice_setup).  Returns the VCCACHE poll's op index (a
// VCCACHESETUP read if there is no second picture).
unsigned h264_enc_s_frame(h264_script_t *s, const h264_enc_cfg_t *c);
// post <nbits> bits of <b> (MSB first) through SYMBOL/PUTSYM, at most 16
// bits per write (vcfw.enc.putbits).  If <putsym> is 0 the PUTSYM writes are
// left out (the control).
void h264_enc_s_bits(h264_script_t *s, const uint8_t *b, unsigned nbits, int putsym);
// pre-VCE writes (vcfw.enc.pre_vce_intra; for a P slice also its P-only words and
// the FME auto set-up, vcfw.enc.fme_auto_rows), VCE registers 0..15 and, if
// <start>, the start sequence (vcfw.vce.start_sequence) followed by a poll
// for not RUNNING with stop reason 0 (vcfw.enc.vce_a.flags).  Returns the
// poll's op index (or the index of a STATUS read if not started).
unsigned h264_enc_s_vce(h264_script_t *s, const h264_enc_cfg_t *c, int start, uint32_t limit);
// VCCACHE drain polls (vcfw.enc.post_vce_drain); returns the first's index.
unsigned h264_enc_s_drain(h264_script_t *s, uint32_t limit);
// print every write and RMW of <s> as "<tag> +off=value" (codec offsets
// relative to the codec base, VCE ones as VCE+off).
void h264_enc_print_writes(const h264_script_t *s, const char *tag);
#endif
