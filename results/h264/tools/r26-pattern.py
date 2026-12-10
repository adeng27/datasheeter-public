#!/usr/bin/env python3
"""R26: the changing test pattern for the decode stream, written as raw I420
frames to stdout for ffmpeg (-f rawvideo -pix_fmt yuv420p).  The R17 idea: a
textured background, a box that moves every frame and a frame counter (two
digits, 3x5 cells of 4x4 pixels).  Deterministic (no randomness).

usage: r26-pattern.py W H NFRAMES > frames.i420
"""
import sys

# 3x5 digit cells, rows top to bottom, bit 2 = left column
FONT = {0: (7, 5, 5, 5, 7), 1: (2, 6, 2, 2, 7), 2: (7, 1, 7, 4, 7), 3: (7, 1, 7, 1, 7),
        4: (5, 5, 7, 1, 1), 5: (7, 4, 7, 1, 7), 6: (7, 4, 7, 5, 7), 7: (7, 1, 1, 1, 1),
        8: (7, 5, 7, 5, 7), 9: (7, 5, 7, 1, 7)}


def frame(w, h, f):
    y = bytearray(w * h)
    for r in range(h):
        for c in range(w):
            y[r * w + c] = (40 + c + r // 2 + ((c // 8 + r // 8) % 2) * 24) & 0xFF
    bx, by, bs = 8 + 12 * f, 16 + 4 * f, 24          # the box moves right and down
    for r in range(by, min(by + bs, h)):
        for c in range(bx, min(bx + bs, w)):
            edge = r in (by, by + bs - 1) or c in (bx, bx + bs - 1)
            y[r * w + c] = 16 if edge else 220
    for k, d in enumerate((f // 10 % 10, f % 10)):     # the counter, top right
        x0 = w - 36 + 16 * k
        for rr, bits in enumerate(FONT[d]):
            for cc in range(3):
                if bits >> (2 - cc) & 1:
                    for r in range(4 + 4 * rr, 8 + 4 * rr):
                        for c in range(x0 + 4 * cc, x0 + 4 * cc + 4):
                            y[r * w + c] = 235
    cw, ch = w // 2, h // 2
    cb, cr = bytearray(cw * ch), bytearray(cw * ch)
    for r in range(ch):
        for c in range(cw):
            inbox = bx // 2 <= c < (bx + bs) // 2 and by // 2 <= r < (by + bs) // 2
            cb[r * cw + c] = 90 if inbox else (128 + c - cw // 2) & 0xFF
            cr[r * cw + c] = 200 if inbox else (128 + r - ch // 2) & 0xFF
    return bytes(y + cb + cr)


def main():
    w, h, n = (int(a) for a in sys.argv[1:4])
    out = sys.stdout.buffer
    for f in range(n):
        out.write(frame(w, h, f))


if __name__ == '__main__':
    main()
