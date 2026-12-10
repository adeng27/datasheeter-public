#!/usr/bin/env python3
"""Minimal VideoCore IV scalar disassembler, for reading start.elf.

Encodings follow the vendored vasm 1.8c vidcore back end
(docs/platform/vasm-1.8c-pitubedirect/cpus/vidcore/cpu.c, eval_instruction
L676-1100, and opcodes.h for the operation numbers).  Only the scalar forms
are decoded; vector (0xF...) instructions are shown as raw halfwords.

usage: vc4-dis.py ELF ADDR [COUNT]       disassemble COUNT insns at VPU ADDR
       vc4-dis.py ELF --file OFF [COUNT] same, at an ELF file offset
Reading only: the output is used to learn register sequences, never copied.
"""
import struct
import sys

CC = ["eq", "ne", "cs", "cc", "mi", "pl", "vs", "vc", "hi", "ls", "ge", "lt", "gt", "le", "", "f"]
AR = ("mov cmn add bic mul eor sub and mvn ror cmp rsb btst or extu max bset min bclr adds2 "
      "bchg adds4 adds8 adds16 exts neg lsr clz lsl brev asr abs mulhds mulhdsu mulhdus mulhdu "
      "divs divsu divus divu adds subs shls clamp16 adds32 adds64 adds128 adds256 count subs2 "
      "subs4 subs8 subs16 subs32 subs64 subs128 subs256").split()
MW = ["ld", "st", "ldh", "sth", "ldb", "stb", "ldhs", "sths"]


def rn(r):
    return {24: "gp", 25: "sp", 26: "lr", 30: "sr", 31: "pc"}.get(r, "r%d" % r)


def sx(v, bits):
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def ar(op):
    return AR[op] if op < len(AR) else "fop%d" % op


def load(path):
    d = open(path, "rb").read()
    phoff, = struct.unpack_from("<I", d, 0x1C)
    phentsize, phnum = struct.unpack_from("<HH", d, 0x2A)
    segs = []
    for i in range(phnum):
        t, off, va, pa, fs, ms, fl, al = struct.unpack_from("<8I", d, phoff + i * phentsize)
        if t == 1 and fs:
            segs.append((va, off, fs))
    return d, segs


def v2f(segs, a):
    for va, off, fs in segs:
        if va <= a < va + fs:
            return off + a - va
    return None


def f2v(segs, o):
    for va, off, fs in segs:
        if off <= o < off + fs:
            return va + o - off
    return None


def dis1(d, o, pc):
    h0, = struct.unpack_from("<H", d, o)
    if h0 < 0x8000:
        n = 2
        if h0 < 0x0020:
            s = {0: "bkpt", 1: "nop", 2: "sleep", 3: "user", 4: "ei", 5: "di", 0xA: "rti"}.get(h0, "fix16 %#x" % h0)
        elif h0 == 0x005A:
            s = "rts"
        elif 0x0040 <= h0 < 0x0080:
            s = ("b" if h0 < 0x60 else "bl") + " " + rn(h0 & 31)
        elif 0x0080 <= h0 < 0x00C0:
            s = ("tbb" if h0 < 0xA0 else "tbs") + " " + rn(h0 & 31)
        elif 0x0200 <= h0 < 0x0400:
            kind = ["pop", "push", "pop", "push"][(h0 >> 7) & 3]
            base = [0, 6, 16, 24][(h0 >> 5) & 3]
            cnt = h0 & 31
            s = "%s %s-%s%s" % (kind, rn(base), rn(base + cnt),
                                ", pc" if (h0 & 0x0180) == 0x0100 else ", lr" if (h0 & 0x0180) == 0x0180 else "")
        elif 0x0400 <= h0 < 0x0800:
            s = "%s %s, (sp+%d)" % (MW[(h0 >> 9) & 1], rn(h0 & 15), ((h0 >> 4) & 31) * 4)
        elif 0x0800 <= h0 < 0x1000:
            s = "%s %s, (%s)" % (MW[(h0 >> 8) & 7], rn(h0 & 15), rn((h0 >> 4) & 15))
        elif 0x1000 <= h0 < 0x1800:
            s = "lea %s, (sp+%d)" % (rn(h0 & 31), sx((h0 >> 5) & 63, 6) * 4)
        elif 0x1800 <= h0 < 0x2000:
            s = "b%s %#x" % (CC[(h0 >> 7) & 15], pc + sx(h0 & 127, 7) * 2)
        elif h0 < 0x4000:
            s = "%s %s, (%s+%d)" % (MW[(h0 >> 12) & 1], rn(h0 & 15), rn((h0 >> 4) & 15), ((h0 >> 8) & 15) * 4)
        elif h0 < 0x6000:
            s = "%s %s, %s" % (ar((h0 >> 8) & 31), rn(h0 & 15), rn((h0 >> 4) & 15))
        else:
            s = "%s %s, #%d" % (ar(((h0 >> 9) & 15) * 2), rn(h0 & 15), (h0 >> 4) & 31)
        return n, s
    if h0 < 0xE000:
        h1, = struct.unpack_from("<H", d, o + 2)
        n = 4
        if h0 < 0x9000:
            # vasm EN_ADDCMPB32: cc<<24, rd<<16, ra (reg or imm4)<<20, bits 15:14 variant
            cc = CC[(h0 >> 8) & 15]
            rd = h0 & 15
            a4 = (h0 >> 4) & 15
            ra = "#%d" % sx(a4, 4) if h1 & 0x4000 else rn(a4)
            if h1 & 0x8000:
                rb = "#%d" % ((h1 >> 8) & 63)
                off = sx(h1 & 0xFF, 8) * 2
            else:
                rb = rn((h1 >> 10) & 15)
                off = sx(h1 & 0x3FF, 10) * 2
            s = "addcmpb%s %s, %s, %s, %#x" % (cc, rn(rd), ra, rb, pc + off)
        elif h0 < 0xA000:
            if h0 & 0x80:
                off = sx((((h0 >> 8) & 15) << 24) | ((h0 & 0x7F) << 17) | (h1 << 1), 28)
                s = "bl %#x" % (pc + off)
            else:
                off = sx(((h0 & 0x7F) << 17) | (h1 << 1), 24)
                s = "b%s %#x" % (CC[(h0 >> 8) & 15], pc + off)
        elif 0xB000 <= h0 < 0xC000:
            # 32-bit forms with a 16-bit immediate (op rd, #imm16; add rd, rs, #imm16;
            # lea rd, pc+imm16): layout as in the herman hermitage ISA notes, checked
            # against the uses below (mov r1, #0x2f before the bit writer).
            rd = h0 & 31
            imm = sx(h1, 16)
            if (h0 & 0xFFE0) == 0xBFE0:
                s = "lea %s, %#x" % (rn(rd), pc + imm)
            elif h0 < 0xB400:
                s = "%s %s, #%#x" % (ar((h0 >> 5) & 31), rn(rd), h1 if (h0 >> 5) & 31 == 0 else imm)
            else:
                s = "add %s, %s, #%d" % (rn(rd), rn((h0 >> 5) & 31), imm)
        elif h0 < 0xC000:
            w = (h0 >> 5) & 7
            rd = h0 & 31
            top = h0 >> 8
            if top in (0xA0, 0xA1):
                cc = CC[(h1 >> 7) & 15]
                if h1 & 0x40:
                    s = "%s%s %s, (%s+%d)" % (MW[w], cc, rn(rd), rn(h1 >> 11), sx(h1 & 31, 5))
                else:
                    s = "%s%s %s, (%s+%s)" % (MW[w], cc, rn(rd), rn(h1 >> 11), rn(h1 & 31))
            elif top in (0xA2, 0xA3):
                off = sx(((h0 >> 8) & 1) << 11 | (h1 & 0x7FF), 12)
                s = "%s %s, (%s+%d)" % (MW[w], rn(rd), rn(h1 >> 11), off)
            elif top in (0xA4, 0xA5):
                s = "%s %s, %s(%s)%s" % (MW[w], rn(rd), "--" if top == 0xA4 else "", rn(h1 >> 11),
                                         "++" if top == 0xA5 else "")
            elif 0xA8 <= top <= 0xAB:
                base = ["gp", "sp", "pc", "r0"][top - 0xA8]
                off = sx(h1, 16)
                if base == "pc":
                    s = "%s %s, (pc%+d) ; =%#x" % (MW[w], rn(rd), off, pc + off)
                else:
                    s = "%s %s, (%s%+d)" % (MW[w], rn(rd), base, off)
            else:
                s = "mem32 %#06x %#06x" % (h0, h1)
        else:
            op = (h0 >> 5) & 63
            rd = h0 & 31
            ra = h1 >> 11
            cc = CC[(h1 >> 7) & 15]
            if h1 & 0x40:
                b = "#%d" % sx(h1 & 63, 6)
            else:
                b = rn(h1 & 31)
            s = "%s%s %s, %s, %s" % (ar(op), cc, rn(rd), rn(ra), b)
        return n, s
    if h0 < 0xF800:
        imm, = struct.unpack_from("<I", d, o + 2)
        top = h0 >> 8
        rd = h0 & 31
        if top == 0xE5:
            s = "lea %s, %#x" % (rn(rd), (pc + sx(imm, 32)) & 0xFFFFFFFF)
        elif top in (0xE6, 0xE7):
            w = (h0 >> 5) & 7
            s = "%s %s, (%s%+d)" % (MW[w], rn(rd), rn(imm >> 27), sx(imm & 0x7FFFFFF, 27))
        elif 0xE8 <= top <= 0xEB:
            s = "%s %s, #%#x" % (ar((h0 >> 5) & 31), rn(rd), imm)
        elif 0xEC <= top <= 0xEF:
            s = "add %s, %s, #%#x" % (rn(rd), rn((h0 >> 5) & 31), imm)
        else:
            s = "vec48 %#06x %#010x" % (h0, imm)
        return 6, s
    return 10, "vec80 %#06x" % h0


def main():
    a = sys.argv[1:]
    d, segs = load(a[0])
    if a[1] == "--file":
        o = int(a[2], 0)
        pc = f2v(segs, o)
        rest = a[3:]
    else:
        pc = int(a[1], 0)
        o = v2f(segs, pc)
        rest = a[2:]
    cnt = int(rest[0], 0) if rest else 40
    for _ in range(cnt):
        n, s = dis1(d, o, pc)
        raw = " ".join("%04x" % struct.unpack_from("<H", d, o + i)[0] for i in range(0, min(n, 6), 2))
        print("%08x  %-16s %s" % (pc, raw, s))
        o += n
        pc += n


if __name__ == "__main__":
    main()
