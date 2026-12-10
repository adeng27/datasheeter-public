#ifndef __H264_BITS_H__
#define __H264_BITS_H__
// Software writer for H.264 parameter sets and headers (the goal lets our
// software write SPS/PPS/slice headers).  Syntax: ITU-T H.264 7.3.1 (NAL
// unit), 7.3.2.1.1 (SPS), 7.2 (ue(v)/u(n)), 7.3.2.11 (rbsp_trailing_bits).
#include <stdint.h>

typedef struct { uint8_t *p; unsigned cap, bits; int overflow; } h264_bw_t;

void h264_bw_init(h264_bw_t *w, uint8_t *buf, unsigned cap);
void h264_bw_u(h264_bw_t *w, unsigned n, uint32_t v);     // u(n), n <= 32
void h264_bw_ue(h264_bw_t *w, uint32_t v);                // ue(v)
void h264_bw_se(h264_bw_t *w, int32_t v);                 // se(v)
void h264_bw_trailing(h264_bw_t *w);                      // rbsp_trailing_bits
unsigned h264_bw_bytes(const h264_bw_t *w);

// Annex B start code + constrained-baseline SPS NAL (profile_idc 66,
// constraint_set0/1, level_idc <level>, sps_id 0, log2_max_frame_num 4,
// POC type 2, 1 ref frame, frame_mbs_only, direct_8x8_inference, no
// cropping, no VUI) for a w_mbs x h_mbs frame.  Returns the byte count
// (0 if it did not fit).  The RBSP has no 00 00 0x run for these sizes, so
// no emulation-prevention byte is needed; the function returns 0 if one would be.
unsigned h264_sps_annexb(uint8_t *out, unsigned cap, unsigned w_mbs, unsigned h_mbs,
                         unsigned level);

// start code + PPS NAL (7.3.2.2): ids 0, CAVLC, one slice group, 1 ref,
// pic_init_qp <init_qp>, qs 26, chroma offset 0, deblocking_filter_control_present
// 1, no constrained intra, no redundant_pic_cnt.  Bytes, 0 on overflow or if an
// emulation-prevention byte would be needed.
unsigned h264_pps_annexb(uint8_t *out, unsigned cap, unsigned init_qp);
// start code + NAL header (type 5) + IDR slice header for the SPS/PPS above:
// first_mb 0, slice_type 7 (I), frame_num 0, <idr_pic_id>, no marking flags,
// slice_qp_delta 0, deblocking idc 0 with zero offsets.  Not byte aligned:
// returns the bit count (slice data follows directly), 0 on error.
unsigned h264_idr_slice_header(uint8_t *out, unsigned cap, unsigned idr_pic_id);
// start code + NAL header (nal_ref_idc 2, type 1) + P slice header for the same
// SPS/PPS: first_mb 0, slice_type 5 (P), <frame_num>, PPS's one reference
// (no override), no list modification, sliding-window marking, slice_qp_delta 0,
// deblocking idc 0 with zero offsets (7.3.3).  Bit count, 0 on error.
unsigned h264_p_slice_header(uint8_t *out, unsigned cap, unsigned frame_num);
#endif
