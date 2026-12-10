// Test-pattern frames (h264-frame.h).  Pure pixel generation: no codec work.
#include "h264-frame.h"

#define DIG_W 3u
#define DIG_H 5u
#define DIG_S 4u                     // our choice: digit scale
// 3x5 digits, one row per 3 bits (bit 2 = left column)
static const uint8_t font[10][DIG_H] = {
    {7,5,5,5,7}, {2,6,2,2,7}, {7,1,7,4,7}, {7,1,7,1,7}, {5,5,7,1,1},
    {7,4,7,1,7}, {7,4,7,5,7}, {7,1,1,1,1}, {7,5,7,5,7}, {7,5,7,1,7},
};

void h264_frame_box(unsigned w, unsigned h, unsigned n, unsigned *x, unsigned *y) {
    *x = (8 + 4 * n) % (w - H264_FRAME_BOX);
    *y = (8 + 2 * n) % (h - H264_FRAME_BOX);
}

// pixel positions: luma (x, y) at Y[y * ys + x], chroma (x, y) at Cb/Cr[y * cs + x * cx]
typedef struct { uint8_t *Y, *Cb, *Cr; unsigned ys, cs, cx; } lay_t;

static void gen(const lay_t *L, unsigned w, unsigned h, unsigned n) {
    uint8_t *Y = L->Y, *Cb = L->Cb, *Cr = L->Cr;
    unsigned ys = L->ys, cs = L->cs, cx = L->cx;
    unsigned bx, by;
    h264_frame_box(w, h, n, &bx, &by);
    for(unsigned y = 0; y < h; y++)
        for(unsigned x = 0; x < w; x++) {
            int in = x >= bx && x < bx + H264_FRAME_BOX && y >= by && y < by + H264_FRAME_BOX;
            Y[y * ys + x] = in ? H264_FRAME_BOX_Y : H264_FRAME_BG_Y;
        }
    for(unsigned y = 0; y < h / 2; y++)
        for(unsigned x = 0; x < w / 2; x++) {
            int in = 2 * x >= bx && 2 * x < bx + H264_FRAME_BOX &&
                     2 * y >= by && 2 * y < by + H264_FRAME_BOX;
            Cb[y * cs + x * cx] = in ? H264_FRAME_BOX_CB : H264_FRAME_BG_C;
            Cr[y * cs + x * cx] = in ? H264_FRAME_BOX_CR : H264_FRAME_BG_C;
        }
    // digits of n, right-aligned, 2 px from the right and bottom edges
    unsigned digs[3], nd = 0, v = n % 1000;
    do { digs[nd++] = v % 10; v /= 10; } while(v);
    unsigned cw = (DIG_W + 1) * DIG_S, x0 = w - 2 - nd * cw, y0 = h - 2 - DIG_H * DIG_S;
    for(unsigned i = 0; i < nd; i++) {
        unsigned d = digs[nd - 1 - i], dx = x0 + i * cw;
        for(unsigned r = 0; r < DIG_H * DIG_S; r++)
            for(unsigned c = 0; c < DIG_W * DIG_S; c++)
                if(font[d][r / DIG_S] & (4u >> (c / DIG_S)))
                    Y[(y0 + r) * ys + dx + c] = H264_FRAME_NUM_Y;
    }
}

unsigned h264_frame_gen(uint8_t *p, unsigned w, unsigned h, unsigned n) {
    lay_t L = { p, p + w * h, p + w * h + (w / 2) * (h / 2), w, w / 2, 1 };
    gen(&L, w, h, n);
    return w * h * 3 / 2;
}

unsigned h264_frame_gen_col128(uint8_t *p, unsigned w, unsigned h, unsigned n,
                               unsigned c_off, unsigned bytes) {
    if(w > H264_FRAME_COL || c_off < H264_FRAME_COL * h ||
       bytes < c_off + H264_FRAME_COL * (h / 2))
        return 0;
    for(unsigned i = 0; i < bytes; i++)
        p[i] = 0;
    lay_t L = { p, p + c_off, p + c_off + 1, H264_FRAME_COL, H264_FRAME_COL, 2 };
    gen(&L, w, h, n);
    return bytes;
}
