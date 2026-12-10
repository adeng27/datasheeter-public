#ifndef __H264_FRAME_H__
#define __H264_FRAME_H__
// Test-pattern frames (goal: a box and a number on a flat background),
// generated as planar I420: Y w*h, then Cb and Cr (w/2)*(h/2) each.
#include "host.h"

#define H264_FRAME_BG_Y   0x40u     // our choice: background
#define H264_FRAME_BOX_Y  0xC0u     // our choice: box
#define H264_FRAME_NUM_Y  0xF0u     // our choice: digits
#define H264_FRAME_BG_C   0x80u     // our choice: neutral chroma
#define H264_FRAME_BOX_CB 0x50u     // our choice: box chroma
#define H264_FRAME_BOX_CR 0xB0u
#define H264_FRAME_BOX    16u       // our choice: box side (pixels)

// frame <n> (0..999) of <w>x<h> (multiples of 16): the box's top-left corner
// moves by (4n, 2n) from (8, 8) (wrapping inside the frame), the number n is
// drawn in 3x5 digits scaled by 4 at the bottom right.  Returns the bytes
// written (w*h*3/2).
unsigned h264_frame_gen(uint8_t *i420, unsigned w, unsigned h, unsigned n);
// The same frame in the codec's input layout (R11.input_layout, X-R12CAP2 picture
// copy): one 128-byte-wide column, luma (x, y) at p[128 y + x], interleaved CbCr
// (Cb first) at p[c_off + 128 cy + 2 cx].  w <= 128.  The rest of <bytes> is
// zero.  Returns <bytes>, 0 if the layout does not fit.
#define H264_FRAME_COL 128u
unsigned h264_frame_gen_col128(uint8_t *p, unsigned w, unsigned h, unsigned n,
                               unsigned c_off, unsigned bytes);
// box top-left corner of frame <n> (what h264_frame_gen used).
void h264_frame_box(unsigned w, unsigned h, unsigned n, unsigned *x, unsigned *y);

#endif
