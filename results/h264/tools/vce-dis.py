#!/usr/bin/env python3
"""VCE disassembler, trace reader and probe checker (R30).

usage: vce-dis.py --trace LOG [--dump]      the stepped dec-prog slices of an R30 log
       vce-dis.py --probes LOG              the one-instruction probes of an R30 log
       vce-dis.py --dis vce/dec-prog.bin [--from A --to B]
       vce-dis.py --emit-probes OUT.h       the probe table the R30 program runs
       vce-dis.py --trace LOG --bulk r33_trace --prog vce/enc-a-prog.bin --coverage 0=I,1=P
       vce-dis.py --r36 LOG [--ref R30LOG]  R36: dec-prog stepped in the firmware's own decode
       vce-dis.py --r37 LOG                 R37: the same per feature stream, and the 29 words'
                                            coverage table
                                            R33: the stepped enc-a-prog frames, and every word the
                                            disassembler cannot name with the frames that ran it

--trace   reads BULK r30_trace (row and total CRC-32 checked), splits it into the
          stepped slices (header 'VTR1', frame, slice, codec word offsets, then per
          step: step, STATUS, PC_PF0, PC_EX0, changed-register masks, values) and
          prints per slice the steps, the distinct PCs executed against dec-prog's
          length, per PC the registers and codec words it changed, and the
          disassembly of every executed word with the count it cannot name.
--probes  reads the PROBE lines and prints, per probe, the operation this model
          predicts and whether the hardware's registers / data words / PCs match.

The instruction model (docs/vce-isa.md cites the evidence for each part):
  31:24 op   23:18 d   17:12 a   11:0 b
  d, a: registers r0..r63 (r63 reads 0 as a source, writes to it are dropped).
  b: 12-bit immediate, or an address / branch target "rot(b)" =
     (b & 0xFFC) + ((b & 3) << 11)   (a 13-bit byte address, word aligned).
"""
import argparse
import os
import re
import struct
import sys
import zlib

DEC_PROG = 'vce/dec-prog.bin'
M32 = 0xFFFFFFFF
NOP = 0xE8FFF000      # op e8 d=63 a=63 b=0 (R29: runs on; the commonest word)
HALT = 0x00FFF000     # R29: halts at once, reason 0
PROBE_PC = 0x200
TARGET = 0x400        # probe branch target (halt words there)


def rot(b):
    return ((b & 0xFFC) + ((b & 3) << 11)) & 0x1FFF


def unrot(addr):
    """the b field for a word address (the form dec-prog uses: bits 1:0 = addr bits 12:11)"""
    return (addr & 0x7FC) | ((addr >> 11) & 3)


def fields(w):
    return w >> 24, (w >> 18) & 63, (w >> 12) & 63, w & 0xFFF


# ---- the model: op -> (mnemonic, kind, function)
# kind: alu (d = f(a, b)), ld (d = mem), ldio, st, stio, br, cmp, halt
def _sx(v):
    return v - (1 << 32) if v & 0x80000000 else v


def _sx16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


# The op byte is a base operation (bits 7:2) and a predicate (bits 1:0): 00 always, 10 only if
# the flag is clear (".f"), 11 only if it is set (".t"); 01 is not understood (op 71, d1).
# The flag is STATUS bit 25; compares set it (probes 63..147, trace model check).
PRED = {0: '', 1: '.c1', 2: '.f', 3: '.t'}
ALU = {
    0x80: ('shl', lambda a, b: (a << (b & 31)) & M32),       # probes 0..3
    0x88: ('asr', lambda a, b: (_sx(a) >> (b & 31)) & M32),  # probes 28, 29
    0x90: ('shr', lambda a, b: a >> (b & 31)),               # probes 4, 5
    0x94: ('shrb', lambda a, b: b >> (a & 31)),              # probes 30, 31: b shifted by a (round 4)
    0xb0: ('add', lambda a, b: (a + b) & M32),               # probes 6, 7
    0xb4: ('sub', lambda a, b: (a - b) & M32),               # probes 8..11
    0xc4: ('and', lambda a, b: a & b),                       # probes 12..15
    0xd0: ('or', lambda a, b: a | b),                        # probes 16..19
    0xd4: ('xor', lambda a, b: a ^ b),                       # probes 20, 21 (op d6)
    0xe0: ('sext', lambda a, b: (a | (M32 << (b & 31))) & M32 if (a >> (b & 31)) & 1
           else a & ((2 << (b & 31)) - 1)),                  # probes 34, 35: sign-extend from bit b
    0xe8: ('or', lambda a, b: a | b),                        # probes 22..25 (d = z: nop; a = z: mov)
}
# R34 (one-instruction probes of the ops R30 did not reach; docs/vce-isa.md "R34 opcodes")
ALU34 = {
    0x8c: ('asrb', lambda a, b: (_sx(b) >> (a & 31)) & M32),
    0xa8: ('mul', lambda a, b: (_sx16(a) * _sx16(b)) & M32),    # R34: 16 x 16 signed
    0xbc: ('rsub', lambda a, b: (b - a) & M32),
    0xc0: ('nor', lambda a, b: ~(a | b) & M32),
}
ALU.update(ALU34)
# op 04 with b = base | k: the second operand is the result history s<k> (k = b & 3; s0 = p)
# (b & 0xFE0 selects the operation, b & 7 the history entry; R34: bits 4:3 made no difference)
OP04H = {0x540: ('mul.p', lambda a, q: (_sx16(a) * _sx16(q)) & M32),
         0x580: ('add.p', lambda a, q: (a + q) & M32),
         0x5a0: ('sub.p', lambda a, q: (a - q) & M32),
         0x5c0: ('subc.p', lambda a, q: (a + (~q & M32)) & M32),     # a - q - 1 in every R34 probe
         0x5e0: ('rsub.p', lambda a, q: (q - a) & M32),
         0x560: ('mulh.p', lambda a, q: ((_sx16(a) * _sx16(q)) >> 16) & M32)}
# b & 7 = 0..3: s0..s3; 4..7: a value made from the flag (R34 rounds 2 and 3: 4 = flag, 6 = !flag,
# 7 = -!flag; 5 = -flag, seen only with the flag clear)
OP04K = {4: lambda f: int(f), 5: lambda f: -int(f) & M32, 6: lambda f: int(not f), 7: lambda f: -int(not f) & M32}
OP04KN = {4: 'flag', 5: '-flag', 6: '!flag', 7: '-!flag'}
# multiplies: the register write lands one word late, and the next word still sees the old p
MUL_OPS = lambda base, b: base == 0xa8 or (base == 0x04 and (b & 0xFE0) in (0x540, 0x560))
# narrow loads / stores: base -> (name, bytes)
LDST34 = {0x20: ('ldb', 1), 0x24: ('ldh', 2), 0x30: ('stb', 1), 0x34: ('sth', 2)}
# DMA between VCE data memory and SDRAM: 40/44 take the SDRAM address from r[a], 48/4c move
# r[a-1] bytes at data memory r[a] (from / to that address)
DMA34 = {0x40: 'dma.rdaddr', 0x44: 'dma.wraddr', 0x48: 'dma.rd', 0x4c: 'dma.wr'}


def r34_new(w):
    """the words the R33-era disassembler could not name, by the ops R34 probes"""
    op, d, a, b = fields(w)
    base = op & 0xFC
    if base in (0x20, 0x24, 0x30, 0x34, 0x40, 0x44, 0x48, 0x4c, 0x8c, 0xa8, 0xbc, 0xc0):
        return True
    return base == 0x04 and (b >> 6) in (0x15, 0x16, 0x17)
# op 04: the operation is in b[11:6]; the second operand is p, the previous instruction's result
OP04 = {0x18: ('and.p', lambda a, p: a & p),                # probes 42, 156
        0x1a: ('or.p', lambda a, p: a | p),                 # probes 41, 155, 157
        0x1e: ('fl', None),        # sets the flag from a unit condition: 0 in probes 210, 211, 1 in the trace
        0x0f: ('jr', None),        # probes 26, 206..208: jumps to a + p, one delay slot
        0x00: ('op04.0', None)}                             # probe 27: no visible effect
# codec registers a probe writes: bits that hold a value (h264.sint.top_base: ADDR from bit 6)
IO_MASK = {0xC90: M32 & ~0x3F}
LDST = {0x28: 'ld', 0x2c: 'ldio', 0x38: 'st', 0x3c: 'stio'}
CMPS = {0xf0: 'cmp', 0xf4: 'tst'}
# compare conditions (d field), probes 63..147: eq/ne, signed gt/lt/ge/le, unsigned hi/lo/hs/ls
COND = {0: 'eq', 1: 'eq', 2: 'ne', 3: 'ne', 4: 'gt', 5: 'hi', 6: 'lt', 7: 'lo', 8: 'ge', 9: 'hs',
        10: 'le', 11: 'ls', 12: 'ge', 13: 'hs', 14: 'lt', 15: 'lo'}


def cond_true(c, x, y):
    sx, sy = _sx(x), _sx(y)
    return {'eq': x == y, 'ne': x != y, 'gt': sx > sy, 'hi': x > y, 'lt': sx < sy, 'lo': x < y,
            'ge': sx >= sy, 'hs': x >= y, 'le': sx <= sy, 'ls': x <= y}[COND[c]]


def b34(b):
    """the data-memory address field of the narrow loads / stores, ORed into r[a] (R34).  Bit 11
    clear: a plain byte offset (b 0x86 reads byte 0x86, b 0x272 the halfword at 0x272).  Bit 11
    set: the memory-operand word address memop(b) (b 0x887 stores to byte 0 of word 0x1884).
    r[a] | b, not r[a] + b: r8 = 0x1082 with b 2 read the halfword at 0x1082, r8 = 0x1272 with
    b 0x10 wrote 0x1272."""
    return b if not b & 0x800 else memop(b)


def memop(b):
    """the data-memory word an ALU operand with b bit 11 set reads: (b & 0x7FC) | (b & 3) << 11
    (R34: asrb r1, r8, b 0x875 read the word at 0x874; R30's probes all had b bits 1:0 = 0)"""
    return (b & 0x7FC) | ((b & 3) << 11)


def bop(b):
    return '#%#x' % b if not b & 0x800 else '[%#x]' % memop(b)


def dis(w, pc=None):
    """(text, named) for word w"""
    op, d, a, b = fields(w)
    base, pr = op & 0xFC, PRED[op & 3]
    rn = lambda n: 'z' if n == 63 else f'r{n}'
    if w == NOP:
        return 'nop', True
    if base in ALU:
        return f'{ALU[base][0]}{pr} {rn(d)}, {rn(a)}, {bop(b)}', True
    if base == 0x04 and (b & 0xFE0) in OP04H:
        k = b & 7
        q = 'p' if not k else f's{k}' if k < 4 else OP04KN[k]
        return f'{OP04H[b & 0xFE0][0]}{pr} {rn(d)}, {rn(a)}, {q}', True
    if base in LDST34:
        nm = LDST34[base][0]
        if nm.startswith('ld'):
            return f'{nm}{pr} {rn(d)}, [{rn(a)} | {b34(b):#x}]', True
        src = 'p' if d == 0 else f'#{d - 16}' if d >= 16 else f's{d}'
        return f'{nm}{pr} {src}, [{rn(a)} | {b34(b):#x}]', True
    if base in DMA34:
        if base in (0x40, 0x44):
            return f'{DMA34[base]}{pr} #{d}, {rn(a)}', True
        return f'{DMA34[base]}{pr} #{d}, len {rn(a - d)}, dmem {rn(a)}', True
    if base == 0x04:
        sub = OP04.get(b >> 6, ('op04.%d' % (b >> 6), None))[0]
        if b >> 6 == 0x18 and b & 0x3F != 0x20:
            return f'op04.{b:#05x} {rn(d)}, {rn(a)}, p', False
        if sub == 'jr':
            return f'jr{pr} {rn(a)} + p', True
        if sub == 'fl':
            return f'fl{pr} #{b & 63}, {rn(d)}, {rn(a)}', True
        return f'{sub}{pr} {rn(d)}, {rn(a)}, p', (b >> 6) in OP04
    if base in (0x28, 0x2c):
        return f'{LDST[base]}{pr} {rn(d)}, [{rn(a)} + {rot(b):#x}]', True
    if base in (0x38, 0x3c):
        src = 'p' if d == 0 else f'#{d - 16}' if d >= 16 else f's{d}'
        return f'{LDST[base]}{pr} {src}, [{rn(a)} + {rot(b):#x}]', True
    if base == 0x70:
        t = rot(b)
        tgt = f'{rn(a)} + {t:#x}' if a != 63 else f'{t:#x}'
        return f'b{pr} {tgt}' + (f', link {rn(d)}' if d != 63 else ''), True
    if base in CMPS:
        return f'{CMPS[base]}{pr}.{COND[d & 15]} {rn(a)}, {bop(b)}', d < 16
    if base == 0x00:
        return f'halt{pr}', True
    if base == 0x08:
        return (f'signal{pr} {rn(a)}' if a != 63 else f'signal{pr} #{b:#x}'), True
    if base == 0x0c:
        return f'event{pr} #{b:#x}', True
    return f'.word {w:#010x}', False


def exec1(w, pc, R, flag, p, mrd, endk=0x80, hist=None, dma=None, late=None):
    """execute one word in the model.  R: registers (r63 reads 0), flag, p (previous result),
    mrd(addr) reads data memory.  Returns dict(run, res, flag, p, store=(space, addr, value),
    jump=target, stop=reason) or None if the word is outside the model.
    hist: the result history, hist[k] = s<k> (hist[0] = p); None where unknown.
    dma: a DmaModel (probes) or None (the word is then outside the model).
    late: a list; a multiply's register write is appended there instead (it lands after the next
    word, R34), or None to write it at once."""
    op, d, a, b = fields(w)
    base, pq = op & 0xFC, op & 3
    rv = lambda n: 0 if n == 63 else R[n]
    # predicate 01 (probes 184..185, 215..219): a select, not a skip; see below
    run = pq < 2 or (flag if pq == 3 else not flag)
    out = dict(run=run, res=None, flag=flag, p=p, store=None, jump=None, stop=None)
    if not run:
        return out
    B = b if not b & 0x800 else mrd(memop(b))
    if base == 0x00:
        out['stop'] = 0
    elif base == 0x08:
        code = rv(a) | b
        if code < 8 and (endk >> code) & 1:
            out['stop'] = code
        if code == 8 and dma is not None:
            dma.busy = False                  # R34: the programs follow every transfer with signal #8
    elif base == 0x0c:
        pass                                  # probes 148, 169: no stop, nothing visible
    elif base in ALU:
        out['res'] = ALU[base][1](rv(a), B) if pq != 1 or flag else rv(a)   # .c1: a op b, else a
    elif base == 0x04 and (b & 0xFE0) in OP04H:
        k = b & 7
        if k >= 4:
            q = OP04K[k](flag)
        else:
            q = p if not k else (hist[k] if hist is not None and len(hist) > k else None)
        if q is None:
            return None
        out['res'] = OP04H[b & 0xFE0][1](rv(a), q)
    elif base in LDST34:
        nb = LDST34[base][1]
        addr = (rv(a) | b34(b)) & 0x1FFF
        sh = 8 * (addr & 3 & ~(nb - 1))
        msk = (1 << (8 * nb)) - 1
        if base in (0x20, 0x24):
            out['res'] = (mrd(addr & 0x1FFC) >> sh) & msk
        else:
            if 0 < d < 16:
                if d > 2 or hist is None or len(hist) <= d or hist[d] is None:
                    return None
                v = hist[d]
            else:
                v = p if d == 0 else d - 16
            out['store'] = ('dmem%d' % (8 * nb), addr, v & msk)
    elif base in DMA34:
        if dma is None:
            return None
        if not dma.step(base, d, rv(a), rv(a - d) if a >= d else 0, mrd):
            return None
    elif base == 0x04:
        sub = b >> 6
        if sub not in OP04:
            return None
        # and.p is b = 0x620 exactly (probes 42, 156; dec-prog +0x1158); b = 0x600 gave ~p
        # (X-R31OWNTRACE-20261123-213704: r13 = 0xffffff7f from r12 = 0, p = 0x80)
        if sub == 0x18 and b & 0x3F != 0x20:
            return None
        if OP04[sub][1]:
            out['res'] = OP04[sub][1](rv(a), p)
        elif OP04[sub][0] == 'jr':
            out['jump'] = (rv(a) + p) & 0x3FFC
        elif OP04[sub][0] == 'fl':
            out['flag'] = False            # the unit condition reads false with the units idle (probes)
            return out
    elif base == 0x28:
        out['res'] = mrd((rv(a) | rot(b)) & 0x1FFC)     # R34 probe 171: r8 = 0x604, b 4 read 0x604
    elif base == 0x2c:
        addr = (rv(a) + rot(b)) & 0x1FFC
        if addr != 0x108:
            return None
        out['res'] = 0x80202                  # DEC_VERSION (R3)
    elif base in (0x38, 0x3c):
        # d 16..31 store the constant d - 16 (probes 213, 214, 223, 224); d 1..15 are other
        # sources, not identified (s3 read 0x155 in probe 212 and 0 in 225, s5 0xffffffff in 226)
        if 0 < d < 16:
            return None
        v = p if d == 0 else d - 16
        # st: r[a] | rot(b) (R34 probe 181: r8 = 0x604 with b 4 wrote 0x604); stio not probed
        out['store'] = ('dmem' if base == 0x38 else 'io',
                        ((rv(a) | rot(b)) if base == 0x38 else (rv(a) + rot(b))) & 0x1FFC, v)
    elif base == 0x70:
        if d != 63:
            out['res'] = pc + 8               # link: the word after the delay slot (probe 59)
        if pq == 1:                           # .c1: flag set -> rot(b) alone, clear -> a alone
            out['jump'] = (rot(b) if flag else rv(a)) & 0x3FFC
        else:
            out['jump'] = (rv(a) + rot(b)) & 0x3FFC
    elif base in CMPS:
        if d >= 16:
            return None
        x = rv(a)
        out['flag'] = cond_true(d, x, B) if base == 0xf0 else cond_true(d, x & B, 0)
        out['p'] = (x - B) & M32 if base == 0xf0 else x & B   # hypothesis (probe 175), round 4
        return out
    else:
        return None
    if out['res'] is not None:
        if d != 63:
            if late is not None and MUL_OPS(base, b):
                late.append((d, out['res']))
            else:
                R[d] = out['res']
        if base != 0x70 and not MUL_OPS(base, b):
            out['p'] = out['res']
    return out


# ---- probe inputs (the same table is emitted for the Pi)
def probe_regs():
    r = [0x0E000000 | (n << 16) | (n << 8) | n for n in range(63)]
    r[2] = 0xF0F0A5C3
    r[3] = 7
    r[4] = 0x40
    r[5] = 0xFFFFFFF0
    r[6] = 0x100
    r[7] = TARGET
    return r


def dmem_word(o):
    return 0xA5000000 | o


def W(op, d, a, b):
    return (op << 24) | (d << 18) | (a << 12) | b


def probe_list():
    P = []   # (w0, w1, class, what); w1 may be a list [w1, w2, w3]
    alu_ops = [0x80, 0x82, 0x90, 0xb0, 0xb4, 0xb6, 0xc4, 0xc6, 0xd0, 0xd2, 0xd6, 0xe8, 0xea, 0x04,
               0x88, 0x94, 0xb2, 0xe0]
    for op in alu_ops:
        P.append((W(op, 1, 2, 0x3C6), 0, 'alu', f'op {op:02x} r1 = f(r2, #0x3c6)'))
        P.append((W(op, 1, 2, 0x005), 0, 'alu', f'op {op:02x} r1 = f(r2, #5)'))
    for b in (0x9C0, 0x980, 0x868, 0x808):
        P.append((W(0xe8, 1, 63, b), 0, 'alu-b11', f'op e8 r1 = z + b {b:#x} (bit 11 set)'))
    P.append((W(0xd0, 1, 2, 0x9C0), 0, 'alu-b11', 'op d0 r1 = f(r2, b 0x9c0)'))
    for b in (0x680, 0x620):
        P.append((W(0x04, 1, 2, b), 0, 'alu-b11', f'op 04 r1 = f(r2, b {b:#x}) as dec-prog +0x1370'))
    P.append((W(0xe8, 1, 63, 0), 0, 'alu', 'op e8 r1 = z + 0 (what r63 reads)'))
    P.append((W(0xe8, 63, 2, 0x10), 0, 'alu', 'op e8 z = r2 + 0x10 (write to r63)'))
    # data memory
    P.append((W(0x28, 1, 63, 0x1AC), 0, 'ld', 'ld r1, [0x1ac]'))
    P.append((W(0x28, 1, 4, 0x1AC), 0, 'ld', 'ld r1, [r4 + 0x1ac]'))
    P.append((W(0x28, 1, 63, unrot(0x1A00)), 0, 'ld', 'ld r1, [rot 0x1a00]'))
    P.append((W(0x2a, 1, 63, 0x120), 0, 'ld', 'op 2a r1, [0x120]'))
    P.append((W(0x2a, 1, 4, 0x120), 0, 'ld', 'op 2a r1, [r4 + 0x120]'))
    P.append((W(0x38, 2, 63, 0x400), 0, 'st', 'st r2, [0x400]'))
    P.append((W(0x38, 2, 4, 0x400), 0, 'st', 'st r2, [r4 + 0x400]'))
    P.append((W(0x38, 2, 63, unrot(0x1A00)), 0, 'st', 'st r2, [rot 0x1a00]'))
    P.append((W(0x3a, 2, 63, 0x404), 0, 'st', 'op 3a r2, [0x404]'))
    # codec registers (DEC_VERSION +0x108 = 0x80202, R3; SINT +0xC90 is a plain address word)
    P.append((W(0x2c, 1, 63, unrot(0x108)), 0, 'ldio', 'ldio r1, [0x108] (DEC_VERSION)'))
    P.append((W(0x2e, 1, 63, unrot(0x108)), 0, 'ldio', 'op 2e r1, [0x108]'))
    P.append((W(0x3c, 2, 63, unrot(0xC90)), 0, 'stio', 'stio r2, [0xc90]'))
    P.append((W(0x3e, 6, 63, unrot(0xC90)), 0, 'stio', 'op 3e r6, [0xc90]'))
    # branches (delay slot = the nop at 0x204, targets hold halt words)
    P.append((W(0x70, 63, 63, unrot(TARGET)), 0, 'br', 'b 0x400'))
    P.append((W(0x70, 1, 63, unrot(TARGET)), 0, 'br', 'b 0x400, link r1'))
    P.append((W(0x70, 63, 7, 0), 0, 'br', 'b r7 (0x400)'))
    P.append((W(0x70, 63, 7, unrot(0x10)), 0, 'br', 'b r7 + 0x10'))
    P.append((W(0x73, 63, 63, unrot(TARGET)), 0, 'br', 'op 73 with the reset flags'))
    # compares: the compare at 0x200, then b.t 0x400 (op 73) at 0x204
    bt = W(0x73, 63, 63, unrot(TARGET))
    bf = W(0x72, 63, 63, unrot(TARGET))
    rel = [(6, 0x100, 'r6 0x100 vs 0x100'), (6, 0x0FF, 'r6 0x100 vs 0xff'), (6, 0x101, 'r6 0x100 vs 0x101'),
           (5, 0x010, 'r5 -16 vs 0x10')]
    for c in range(16):
        for a, b, t in rel:
            P.append((W(0xf0, c, a, b), bt, 'cmp', f'op f0 cond {c}: {t}; op 73'))
    for a, b, t in rel[:3]:
        P.append((W(0xf0, 0, a, b), bf, 'cmp', f'op f0 cond 0: {t}; op 72'))
    for op in (0xf2, 0xf4, 0xf6):
        for c in (0, 2):
            for a, b, t in rel[:3]:
                P.append((W(op, c, a, b), bt, 'cmp', f'op {op:02x} cond {c}: {t}; op 73'))
    # stop / signal
    P.append((W(0x0c, 63, 63, 1), 0, 'halt', 'op 0c z, #1 (dec-prog +0x1580)'))
    P.append((W(0x0a, 63, 63, 8), 0, 'halt', 'op 0a z, #8 (dec-prog +0xb74)'))
    P.append((W(0x08, 63, 3, 0), 0, 'halt', 'signal r3 (= 7, endcode 7 enabled)'))
    P.append((W(0x00, 63, 63, 0), 0, 'halt', 'halt (R29)'))
    # round 2 (after R30-20261123-181136): the previous result p, op 04, the .p loads, f2/f6, signal #7
    orp = W(0xe8, 9, 63, 0x155)                     # or r9, z, #0x155: p = 0x155
    P.append((orp, W(0x38, 0, 63, 0x400), 'st', 'or r9 #0x155; st [0x400] (data = p?)'))
    P.append((orp, W(0x38, 2, 4, 0x400), 'st', 'or r9 #0x155; st d=r2 [r4 + 0x400]'))
    P.append((orp, W(0x3c, 0, 63, unrot(0xC90)), 'stio', 'or r9 #0x155; stio [0xc90]'))
    P.append((orp, W(0x04, 1, 2, 0x680), 'alu-p', 'or r9 #0x155; op 04 r1, r2, b 0x680'))
    P.append((orp, W(0x04, 1, 2, 0x620), 'alu-p', 'or r9 #0x155; op 04 r1, r2, b 0x620'))
    P.append((W(0x28, 9, 63, 0x1AC), W(0x04, 1, 2, 0x680), 'alu-p', 'ld r9 [0x1ac]; op 04 r1, r2, b 0x680'))
    P.append((W(0x2a, 1, 63, 0x120), W(0x38, 0, 63, 0x400), 'ld', 'op 2a [0x120]; st [0x400]'))
    P.append((W(0x2a, 1, 63, 0x120), [W(0xe8, 63, 63, 0), W(0x38, 0, 63, 0x400)], 'ld',
              'op 2a [0x120]; nop; st [0x400]'))
    P.append((W(0x2e, 1, 63, unrot(0x108)), W(0x38, 0, 63, 0x400), 'ldio', 'op 2e [0x108]; st [0x400]'))
    for op in (0xf2, 0xf6):
        for c, b in ((0, 0x100), (2, 0x100), (0, 0x0FF)):
            P.append((W(0xe8, 9, 63, 0x100), [W(op, c, 6, b), bt], 'cmp',
                      f'or r9 #0x100; op {op:02x} cond {c} r6 vs {b:#x}; op 73'))
        P.append((W(op, 0, 6, 0x100), bf, 'cmp', f'op {op:02x} cond 0 r6 vs 0x100; op 72'))
    P.append((W(0x0c, 63, 63, 7), 0, 'halt', 'op 0c #7 (endcode 7 enabled)'))
    P.append((W(0x0a, 63, 63, 7), 0, 'halt', 'op 0a #7 (endcode 7 enabled)'))
    # round 3 (after R30-20261123-181617): op bits 25:24 as a predicate on the flag (STATUS bit 25)
    fF0 = W(0xf0, 2, 6, 0x100)                      # cmp.ne r6, #0x100: flag clear
    fF1 = W(0xf0, 0, 6, 0x100)                      # cmp.eq r6, #0x100: flag set
    P.append((fF0, W(0x2a, 1, 63, 0x120), 'ld', 'flag clear; op 2a r1, [0x120]'))
    P.append((fF1, W(0x2a, 1, 63, 0x120), 'ld', 'flag set; op 2a r1, [0x120]'))
    P.append((fF0, W(0x2e, 1, 63, unrot(0x108)), 'ldio', 'flag clear; op 2e r1, [0x108]'))
    P.append((fF1, W(0x2e, 1, 63, unrot(0x108)), 'ldio', 'flag set; op 2e r1, [0x108]'))
    P.append((orp, [fF0, W(0x3a, 0, 63, 0x400)], 'st', 'or r9 #0x155; flag clear; op 3a [0x400]'))
    P.append((orp, [fF1, W(0x3a, 0, 63, 0x400)], 'st', 'or r9 #0x155; flag set; op 3a [0x400]'))
    P.append((fF0, [W(0xf2, 0, 6, 0x100), bt], 'cmp', 'flag clear; op f2 cond 0 r6 vs 0x100; op 73'))
    P.append((fF0, [W(0xf6, 0, 6, 0x0FF), bt], 'cmp', 'flag clear; op f6 cond 0 r6 vs 0xff; op 73'))
    P.append((fF1, W(0x82, 1, 2, 0x005), 'alu', 'flag set; op 82 r1, r2, #5'))
    P.append((fF1, W(0xea, 1, 2, 0x005), 'alu', 'flag set; op ea r1, r2, #5'))
    P.append((fF1, W(0xb6, 1, 2, 0x005), 'alu', 'flag set; op b6 r1, r2, #5'))
    P.append((fF0, W(0x83, 1, 2, 0x005), 'alu', 'flag clear; op 83 r1, r2, #5'))
    P.append((fF1, W(0x83, 1, 2, 0x005), 'alu', 'flag set; op 83 r1, r2, #5'))
    P.append((fF1, W(0x71, 63, 63, unrot(TARGET)), 'br', 'flag set; op 71 0x400'))
    P.append((fF0, W(0x71, 63, 63, unrot(TARGET)), 'br', 'flag clear; op 71 0x400'))
    P.append((orp, W(0x04, 1, 2, 0x782), 'alu-p', 'or r9 #0x155; op 04 r1, r2, b 0x782 (dec-prog +0x115c)'))
    for d in (1, 4, 16):
        P.append((orp, W(0x38, d, 63, 0x400), 'st', f'or r9 #0x155; st d={d} [0x400]'))
    # round 4 (after R30-20261123-182028): new inputs for the fitted ops (94, e0, b2), p after a
    # compare, jr, op04.30, store sources, predicate 01, signal with an immediate in b
    for a_, b_ in ((3, 0x3C6), (1, 0x3C6), (4, 0x3C6), (2, 0x00F)):
        P.append((W(0x94, 1, a_, b_), 0, 'alu', f'op 94 r1 = f(r{a_}, #{b_:#x})'))
    for a_, b_ in ((2, 0x00F), (2, 0x01F), (2, 0x000), (6, 0x008), (6, 0x009)):
        P.append((W(0xe0, 1, a_, b_), 0, 'alu', f'op e0 r1 = f(r{a_}, #{b_:#x})'))
    P.append((fF0, W(0xb2, 1, 2, 0x005), 'alu', 'flag clear; op b2 r1, r2, #5'))
    P.append((fF1, W(0xb2, 1, 2, 0x005), 'alu', 'flag set; op b2 r1, r2, #5'))
    P.append((fF0, W(0xd6, 1, 2, 0x3C6), 'alu', 'flag clear; op d6 r1, r2, #0x3c6'))
    P.append((orp, [W(0xf0, 2, 6, 0x010), W(0x38, 0, 63, 0x400)], 'cmp', 'or r9 #0x155; cmp.ne r6 #0x10; st p'))
    P.append((orp, [W(0xf0, 0, 6, 0x010), W(0x38, 0, 63, 0x400)], 'cmp', 'or r9 #0x155; cmp.eq r6 #0x10; st p'))
    P.append((orp, [W(0xf4, 2, 6, 0x1FF), W(0x38, 0, 63, 0x400)], 'cmp', 'or r9 #0x155; tst.ne r6 #0x1ff; st p'))
    P.append((orp, [W(0xf0, 4, 5, 0x010), W(0x38, 0, 63, 0x400)], 'cmp', 'or r9 #0x155; cmp.gt r5 #0x10; st p'))
    P.append((W(0xe8, 9, 63, 0x040), W(0x04, 1, 7, 0x3C0), 'br', 'or r9 #0x40; op 04 b 0x3c0 a=r7 (jr, p?)'))
    P.append((W(0x04, 63, 7, 0x3C0), W(0xe8, 9, 63, 0x077), 'br', 'op 04 jr r7; or r9 #0x77 (delay slot?)'))
    P.append((W(0x04, 63, 2, 0x3C5), 0, 'br', 'op 04 b 0x3c5 a=r2 (low b bits)'))
    P.append((orp, W(0x04, 1, 9, 0x780), 'alu-p', 'or r9 #0x155; op 04 r1, r9, b 0x780'))
    P.append((fF0, [orp, W(0x04, 0, 9, 0x782), bt], 'alu-p', 'flag clear; or r9; op 04 b 0x782; b.t'))
    P.append((fF1, [orp, W(0x04, 0, 9, 0x782), bt], 'alu-p', 'flag set; or r9; op 04 b 0x782; b.t'))
    for d in (3, 17, 23):
        P.append((orp, W(0x38, d, 63, 0x400), 'st', f'or r9 #0x155; st d={d} [0x400]'))
    P.append((fF0, W(0x71, 63, 63, unrot(0x600)), 'br', 'flag clear; op 71 0x600'))
    P.append((fF0, W(0x71, 63, 7, 0), 'br', 'flag clear; op 71 r7'))
    P.append((fF1, W(0x71, 63, 7, 0), 'br', 'flag set; op 71 r7'))
    P.append((fF0, W(0xd1, 1, 2, 0x005), 'alu', 'flag clear; op d1 r1, r2, #5'))
    P.append((fF1, W(0xd1, 1, 2, 0x005), 'alu', 'flag set; op d1 r1, r2, #5'))
    P.append((W(0x08, 63, 63, 7), 0, 'halt', 'op 08 z, #7 (signal, code in b)'))
    P.append((W(0x08, 63, 4, 3), 0, 'halt', 'op 08 r4 (0x40), #3: a | b = 0x43'))
    P.append((orp, W(0x3c, 0, 63, unrot(0xC90)), 'stio', 'or r9 #0x155; stio [0xc90] (ADDR from bit 6)'))
    # round 5 (after R30-20261123-202706): fresh inputs for the round-4 fits
    orq = W(0xe8, 9, 63, 0x2A4)                     # or r9, z, #0x2a4: p = 0x2a4
    for d in (20, 31, 3, 5):
        P.append((orq, W(0x38, d, 63, 0x404), 'st', f'or r9 #0x2a4; st d={d} [0x404]'))
    P.append((fF0, W(0xd1, 1, 6, 0x0F0), 'alu', 'flag clear; op d1 r1, r6, #0xf0'))
    P.append((fF1, W(0xd1, 1, 6, 0x0F0), 'alu', 'flag set; op d1 r1, r6, #0xf0'))
    P.append((fF0, W(0xb1, 1, 2, 0x100), 'alu', 'flag clear; op b1 r1, r2, #0x100'))
    P.append((fF1, W(0xb1, 1, 2, 0x100), 'alu', 'flag set; op b1 r1, r2, #0x100'))
    P.append((fF0, W(0x71, 63, 7, unrot(0x10)), 'br', 'flag clear; op 71 r7 + 0x10'))
    P.append((fF1, W(0x71, 63, 7, unrot(0x10)), 'br', 'flag set; op 71 r7 + 0x10'))
    P.append((W(0xe8, 9, 63, 0x080), W(0x04, 63, 7, 0x3C0), 'br', 'or r9 #0x80; jr r7 + p'))
    P.append((W(0xe8, 9, 63, 0x200), W(0x04, 63, 7, 0x3C0), 'br', 'or r9 #0x200; jr r7 + p'))
    P.append((fF1, [W(0x04, 11, 6, 0x780), bt], 'alu-p', 'flag set; op 04 b 0x780 d=r11 a=r6; b.t'))
    P.append((fF1, [W(0x04, 0, 2, 0x782), bt], 'alu-p', 'flag set; op 04 b 0x782 a=r2; b.t'))
    P.append((W(0x94, 1, 5, 0x7FF), 0, 'alu', 'op 94 r1 = f(r5 (-16), #0x7ff)'))
    P.append((W(0xe0, 1, 2, 0x3CD), 0, 'alu', 'op e0 r1 = f(r2, #0x3cd)'))
    P.append((orq, [W(0xf4, 0, 2, 0x0F0), W(0x38, 0, 63, 0x404)], 'cmp', 'or r9 #0x2a4; tst.eq r2 #0xf0; st p'))
    return P


def predict(ws, regs, endk=0x80, flag0=False):
    """run our words ws (at PROBE_PC, then nops, halt words elsewhere) in the model:
    (changed regs, dmem writes, io writes, EX0 at the stop, reason) or None if a word is
    outside the model.  endk: the endcode enable bits (+0x28 bits 7:0)."""
    prog = {PROBE_PC + 4 * k: (ws[k] if k < len(ws) and ws[k] else NOP) for k in range(5)}
    R = list(regs) + [0]
    dmem, io = {}, {}
    mrd = lambda o: dmem.get(o, dmem_word(o))
    p, flag = 0, flag0     # previous result (0 at the start, probes 41/42, 50); the flag carries over
                           # from the previous program (STATUS bit 25 before the launch)
    pc, pend = PROBE_PC, None
    for _ in range(32):
        w = prog.get(pc, HALT)
        o = exec1(w, pc, R, flag, p, mrd, endk)
        if o is None:
            return None
        flag, p = o['flag'], o['p']
        if o['stop'] is not None:
            # halt (base 00) stops with EX0 on itself; signal stops one word on (R29, probe 150)
            return _out(R, regs, dmem, io, pc if (w >> 24) & 0xFC == 0 else pc + 4, o['stop'])
        if o['store']:
            sp, addr, v = o['store']
            (dmem if sp == 'dmem' else io)[addr] = v & IO_MASK.get(addr, M32) if sp == 'io' else v
        nxt = pc + 4
        if pend is not None:
            nxt, pend = pend, None          # one delay slot (probes 58..61)
        if o['jump'] is not None:
            pend = o['jump']                # jr: delay slot assumed as b (not measured)
        pc = nxt
    return None


def _out(R, regs, dmem, io, end, reason):
    chg = {n: R[n] for n in range(63) if R[n] != regs[n]}
    return chg, dmem, io, end, reason


def emit_probes(out):
    P = probe_list()
    R = probe_regs()
    with open(out, 'w') as f:
        f.write('// generated by tools/vce-dis.py --emit-probes: the R30 probe table\n')
        f.write('// (our own VCE words; nothing taken from start.elf)\n')
        f.write(f'#define R30_NPROBES {len(P)}u\n#define R30_PROBE_PC {PROBE_PC:#x}u\n')
        f.write(f'#define R30_NOP {NOP:#x}u\n#define R30_HALT {HALT:#x}u\n#define R30_TARGET {TARGET:#x}u\n')
        f.write('static const uint32_t r30_probe_regs[63] = {\n')
        for i in range(0, 63, 6):
            f.write('    ' + ', '.join(f'{v:#010x}' for v in R[i:i + 6]) + ',\n')
        f.write('};\nstatic const uint32_t r30_probes[R30_NPROBES][4] = {\n')
        for w0, w1, cls, what in P:
            w = [w0] + (w1 if isinstance(w1, list) else [w1]) + [0, 0, 0]
            f.write(f"    {{ {', '.join(f'{x:#010x}' for x in w[:4])} }},   // {cls}: {what}\n")
        f.write('};\n')


# ---- R34: one-instruction probes of the ops R30 did not reach, each against a nop control
# SDRAM buffers the Pi gives the DMA probes (the log prints their bus addresses): S holds
# 0x3C000000 | offset, A and B are zeroed before every run.  The model uses these bases.
EXT_BASE = {'S': 0x10000000, 'A': 0x20000000, 'B': 0x30000000}
EXT_BYTES = 0x800
KIND = {'': 0, 'S': 1, 'A': 2, 'B': 3}
DMEM34 = {0x600: 0x44332211, 0x604: 0x88776655, 0x084: 0xDDCCBBAA, 0x1084: 0x87654321,
          0x270: 0x0F0E0D0C, 0x1270: 0x1B1A1918}


def ext_init(addr):
    for k, base in EXT_BASE.items():
        if base <= addr < base + EXT_BYTES:
            return (0x3C000000 | (addr - base)) if k == 'S' else 0
    return None


class DmaModel:
    """40/44 latch the SDRAM address r[a]; 48/4c move r[a-1] bytes between data memory r[a] and
    that address, which then advances by the bytes moved (R34 round 1: each control that ran
    48/4c without its 40/44 used the previous probe's end address).  The latched addresses carry
    over from one program to the next."""
    def __init__(self):
        self.rd = self.wr = None
        self.busy = False

    def bind(self, dmem, ext):
        self.dmem, self.ext = dmem, ext

    def step(self, base, d, ra, ra1, mrd):
        # separate read (40) and write (44) addresses (R34 probe 170: after 44, 48 went on from the
        # last read address); the length is r[a - d] (d = 0, 1, 2 seen); a transfer whose length
        # the model doesn't cover leaves the address unknown
        if base == 0x40:
            self.rd = ra
        elif base == 0x44:
            self.wr = ra
        else:
            src = self.rd if base == 0x48 else self.wr
            if ra1 > 0x800 or ra1 & 3 or self.busy:
                if base == 0x48:
                    self.rd = None
                else:
                    self.wr = None
            # a second transfer before a signal #8 (R34 probe 149) ran on past its length and
            # stopped at the next signal #8 with reason 8: outside the model
                return False
            if src is None:
                return False
            self.busy = True
            for i in range(0, ra1, 4):
                if ext_init(src + i) is None:      # leaves our buffers: the address is now unknown
                    self.rd, self.wr = (None, self.wr) if base == 0x48 else (self.rd, None)
                    return False
                if base == 0x48:
                    self.dmem[(ra + i) & 0x1FFC] = self.ext.get(src + i, ext_init(src + i))
                else:
                    self.ext[src + i] = mrd((ra + i) & 0x1FFC)
            if base == 0x48:
                self.rd += ra1
            else:
                self.wr += ra1
        return True


def orr(r, imm):
    return W(0xe8, r, 63, imm)


def probe_list34():
    P = []

    def add(op, ws, subj, what, regs=None, dmem=None):
        P.append(dict(op=op, ws=ws, subj=subj, what=what, regs=regs or {}, dmem=dmem or {}))
    fF0 = W(0xf0, 2, 6, 0x100)      # cmp.ne r6, #0x100: flag clear
    fF1 = W(0xf0, 0, 6, 0x100)      # cmp.eq r6, #0x100: flag set
    orp = orr(9, 0x155)             # p = 0x155
    H4 = [orr(9, 0x11), orr(10, 0x22), orr(11, 0x33), orr(12, 0x44)]   # s0..s3 = 0x44 0x33 0x22 0x11
    r8 = lambda v: {8: ('', v)}
    D = DMEM34
    # ---- c0
    for a, b in ((2, 0), (2, 0x3C6), (6, 0x0FF), (6, 0x100), (63, 0), (2, 0x9C0)):
        add('c0', [W(0xc0, 1, a, b)], 0, f'op c0 r1 = f(r{a}, b {b:#x})')
    # ---- bc / be
    for a, b in ((2, 5), (63, 4), (6, 0x0FF), (6, 0x101), (5, 0x10), (3, 0x3C6), (2, 0x9C0)):
        add('bc', [W(0xbc, 1, a, b)], 0, f'op bc r1 = f(r{a}, b {b:#x})')
    add('be', [fF0, W(0xbe, 1, 6, 5)], 1, 'flag clear; op be r1 = f(r6, #5)')
    add('be', [fF1, W(0xbe, 1, 6, 5)], 1, 'flag set; op be r1 = f(r6, #5)')
    # ---- a8 / aa
    for a, b in ((3, 0x2C), (2, 5), (5, 3), (6, 0x7FF), (2, 0x3C6), (4, 0x9C0)):
        add('a8', [W(0xa8, 1, a, b)], 0, f'op a8 r1 = f(r{a}, b {b:#x})')
    add('a8', [W(0xa8, 1, 3, 0x2C), W(0xe8, 8, 1, 0)], 0, 'op a8 r1 = f(r3, #0x2c); or r8, r1 (next word)')
    add('aa', [fF0, W(0xaa, 1, 3, 0x2C)], 1, 'flag clear; op aa r1 = f(r3, #0x2c)')
    add('aa', [fF1, W(0xaa, 1, 3, 0x2C)], 1, 'flag set; op aa r1 = f(r3, #0x2c)')
    # ---- 8c
    for a, b, rg in ((3, 0x3C6, None), (4, 0x3C6, None), (2, 5, None), (8, 0x9C0, 4), (8, 0x875, 8),
                     (6, 0x00F, None), (8, 0x9C0, 0x24)):
        add('8c', [W(0x8c, 1, a, b)], 0, f'op 8c r1 = f(r{a}{"=%#x" % rg if rg is not None else ""}, b {b:#x})',
            regs=r8(rg) if rg is not None else None)
    # ---- 06 (= 04.f) and 04 sub 21 (b 0x540..)
    add('06', [fF0, orp, W(0x06, 1, 3, 0x540)], 2, 'flag clear; or r9 #0x155; op 06 r1, r3, b 0x540')
    add('06', [fF1, orp, W(0x06, 1, 3, 0x540)], 2, 'flag set; or r9 #0x155; op 06 r1, r3, b 0x540')
    add('06', [fF0, orp, W(0x06, 1, 2, 0x540)], 2, 'flag clear; or r9 #0x155; op 06 r1, r2, b 0x540')
    add('04.21', [orp, W(0x04, 1, 3, 0x540)], 1, 'or r9 #0x155; op 04 r1, r3, b 0x540')
    add('04.21', [orp, W(0x04, 1, 2, 0x540)], 1, 'or r9 #0x155; op 04 r1, r2, b 0x540')
    add('04.21', [orr(9, 0x7FF), W(0x04, 1, 5, 0x540)], 1, 'or r9 #0x7ff; op 04 r1, r5, b 0x540')
    for k in (1, 2, 3):
        add('04.21', H4 + [W(0x04, 1, 3, 0x540 | k)], 4, f'or r9..r12 #0x11..0x44; op 04 r1, r3, b {0x540 | k:#x}')
    add('04.21', [orp, W(0x04, 1, 3, 0x560)], 1, 'or r9 #0x155; op 04 r1, r3, b 0x560')
    add('04.21', [orp, W(0x04, 1, 3, 0x540), W(0xe8, 8, 1, 0)], 1, 'or r9 #0x155; op 04 r1, r3, b 0x540; or r8, r1')
    # ---- 04 sub 22 (b 0x580..)
    for b in (0x580, 0x5A0, 0x590, 0x588, 0x584):
        add('04.22', [orp, W(0x04, 1, 6, b)], 1, f'or r9 #0x155; op 04 r1, r6, b {b:#x}')
    for b in (0x581, 0x582, 0x583, 0x5A1):
        add('04.22', H4 + [W(0x04, 1, 6, b)], 4, f'or r9..r12 #0x11..0x44; op 04 r1, r6, b {b:#x}')
    add('04.22', [orp, W(0x04, 1, 3, 0x5A0)], 1, 'or r9 #0x155; op 04 r1, r3, b 0x5a0')
    # ---- 04 sub 23 (b 0x5c0..)
    for a, b in ((6, 0x5C0), (6, 0x5E0), (3, 0x5E0), (5, 0x5E0), (3, 0x5C0), (6, 0x5D0)):
        add('04.23', [orp, W(0x04, 1, a, b)], 1, f'or r9 #0x155; op 04 r1, r{a}, b {b:#x}')
    add('04.23', H4 + [W(0x04, 1, 6, 0x5E2)], 4, 'or r9..r12 #0x11..0x44; op 04 r1, r6, b 0x5e2')
    # ---- narrow loads 20/22/24/26 (data memory words set in DMEM34)
    for v in (0x600, 0x601, 0x602, 0x603, 0x607):
        add('20', [W(0x20, 1, 8, 0)], 0, f'op 20 r1, [r8={v:#x} + b 0]', regs=r8(v), dmem=D)
    for b in (0x084, 0x086, 0x085):
        add('20', [W(0x20, 1, 63, b)], 0, f'op 20 r1, [z + b {b:#x}]', dmem=D)
    add('20', [W(0x20, 1, 8, 4)], 0, 'op 20 r1, [r8=0x600 + b 4]', regs=r8(0x600), dmem=D)
    add('22', [fF0, W(0x22, 1, 8, 0)], 1, 'flag clear; op 22 r1, [r8=0x603]', regs=r8(0x603), dmem=D)
    add('22', [fF1, W(0x22, 1, 8, 0)], 1, 'flag set; op 22 r1, [r8=0x603]', regs=r8(0x603), dmem=D)
    for v in (0x600, 0x602, 0x606, 0x601, 0x603):
        add('24', [W(0x24, 1, 8, 0)], 0, f'op 24 r1, [r8={v:#x} + b 0]', regs=r8(v), dmem=D)
    for b in (0x084, 0x086, 0x272):
        add('24', [W(0x24, 1, 63, b)], 0, f'op 24 r1, [z + b {b:#x}]', dmem=D)
    add('26', [fF0, W(0x26, 1, 8, 0)], 1, 'flag clear; op 26 r1, [r8=0x602]', regs=r8(0x602), dmem=D)
    add('26', [fF1, W(0x26, 1, 8, 0)], 1, 'flag set; op 26 r1, [r8=0x602]', regs=r8(0x602), dmem=D)
    # ---- narrow stores 30/32/34
    for v in (0x601, 0x603):
        add('30', [orp, W(0x30, 0, 8, 0)], 1, f'or r9 #0x155; op 30 p, [r8={v:#x}]', regs=r8(v), dmem=D)
    for b in (0x084, 0x086, 0x085):
        add('30', [W(0x30, 23, 63, b)], 0, f'op 30 #7, [z + b {b:#x}]', dmem=D)
    add('30', [W(0x30, 16, 63, 0x084)], 0, 'op 30 #0, [z + b 0x84] (enc-a-prog +0x1ac form)', dmem=D)
    add('30', [orp, W(0x30, 0, 63, 0x280)], 1, 'or r9 #0x155; op 30 p, [z + b 0x280]', dmem=D)
    add('32', [fF0, orp, W(0x32, 0, 8, 0)], 2, 'flag clear; or r9 #0x155; op 32 p, [r8=0x602]', regs=r8(0x602), dmem=D)
    add('32', [fF1, orp, W(0x32, 0, 8, 0)], 2, 'flag set; or r9 #0x155; op 32 p, [r8=0x602]', regs=r8(0x602), dmem=D)
    add('32', [fF0, W(0x32, 17, 63, 0x284)], 1, 'flag clear; op 32 #1, [z + b 0x284] (+0x850 form)', dmem=D)
    for v in (0x600, 0x602, 0x601):
        add('34', [orp, W(0x34, 0, 8, 0)], 1, f'or r9 #0x155; op 34 p, [r8={v:#x}]', regs=r8(v), dmem=D)
    for b in (0x270, 0x272, 0x27E, 0x086):
        add('34', [W(0x34, 23, 63, b)], 0, f'op 34 #7, [z + b {b:#x}]', dmem=D)
    add('34', [W(0x34, 16, 63, 0x086)], 0, 'op 34 #0, [z + b 0x86] (enc-a-prog +0x108 form)', dmem=D)
    add('34', [orr(9, 0x155), orr(10, 0x2A4), W(0x34, 1, 8, 0)], 2, 'or r9 #0x155; or r10 #0x2a4; op 34 s1, [r8=0x606]',
        regs=r8(0x606), dmem=D)
    # ---- DMA 40/48 (SDRAM -> data memory) and 44/4c (data memory -> SDRAM); lengths always set
    rd = lambda d, a, n, dm: [W(0x40, d, a, 0), orr(a - 1, n), orr(a, dm), W(0x48, 1, a, 0), orr(a - 1, 8), W(0x08, 63, a - 1, 0)]
    wr = lambda d, a, n, dm: [W(0x44, d, a, 0), orr(a - 1, n), orr(a, dm), W(0x4c, 1, a, 0), orr(a - 1, 8), W(0x08, 63, a - 1, 0)]
    pr = lambda a, k, off, v=0: {a - 1: ('', v), a: (k, off)}
    add('40', rd(1, 53, 8, 0x600), 0, '40 #1, r53=S; r52 = 8; r53 = 0x600; 48 #1, r53; signal r52 (+0x17c form)',
        regs=pr(53, 'S', 0))
    add('48', rd(1, 53, 8, 0x600), 3, 'as above, S+0x20: the 48', regs=pr(53, 'S', 0x20))
    add('40', rd(2, 18, 4, 0x608), 0, '40 #2, r18=S+0x40; r17 = 4; r18 = 0x608; 48 #1 (dec-prog +0x9d0 form)',
        regs=pr(18, 'S', 0x40))
    add('40', rd(0, 53, 8, 0x610), 0, '40 #0, r53=S+0x60 (+0x544 form)', regs=pr(53, 'S', 0x60))
    add('48', rd(1, 53, 0x2C, 0x700), 3, '40 #1, r53=S+0x80; 48 len 0x2c to 0x700', regs=pr(53, 'S', 0x80))
    add('40', rd(1, 53, 8, 0x620), 0, '40 #1, r52=0x10, r53=S+0xc0', regs=pr(53, 'S', 0xC0, 0x10))
    add('4c', wr(0, 53, 8, 0x700), 3, '44 #0, r53=B; r52 = 8; r53 = 0x700; 4c #1; signal r52 (+0x15fc form)',
        regs=pr(53, 'B', 0))
    add('44', wr(0, 53, 8, 0x700), 0, 'as above, A+0x10: the 44 (control: 4c to the latched address)',
        regs=pr(53, 'A', 0x10))
    add('44', wr(2, 18, 4, 0x06C), 0, '44 #2, r18=A+0x40; r17 = 4; r18 = 0x6c; 4c #1 (dec-prog +0xb2c form)',
        regs=pr(18, 'A', 0x40))
    add('4c', wr(0, 53, 0x2C, 0x270), 3, '44 #0, r53=A+0x80; 4c len 0x2c from 0x270', regs=pr(53, 'A', 0x80),
        dmem=D)
    # ---- round 2 (after R34-20261124-114805): fresh inputs for the fitted model
    R2 = len(P)
    add('a8', [W(0xa8, 1, 8, 3)], 0, 'r2: op a8 r1 = f(r8=0x12345, #3) (a bits 31:16?)', regs=r8(0x12345))
    add('a8', [W(0xa8, 1, 8, 0x7FF)], 0, 'r2: op a8 r1 = f(r8=0x8000, #0x7ff)', regs=r8(0x8000))
    add('a8', [W(0xa8, 1, 3, 0x2C), W(0x38, 0, 63, 0x400)], 0, 'r2: op a8 r1 = f(r3, #0x2c); st p (p = product?)')
    add('a8', [W(0xa8, 1, 3, 0x2C), NOP, W(0xe8, 8, 1, 0)], 0, 'r2: op a8 r1, r3, #0x2c; nop; or r8, r1')
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 3, 0x540)], 1, 'r2: or r9, r8=0xfff0; op 04 r1, r3, b 0x540 (p bit 15)',
        regs=r8(0xFFF0))
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 8, 0x540)], 1, 'r2: or r9, r8=0x7fff; op 04 r1, r8, b 0x540',
        regs=r8(0x7FFF))
    for v in (0x7FFF, 0x12345, 0xFFFF8000):
        add('04.21', [orp, W(0x04, 1, 8, 0x560)], 1, f'r2: or r9 #0x155; op 04 r1, r8={v:#x}, b 0x560', regs=r8(v))
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 8, 0x560)], 1, 'r2: or r9, r8=0x7fff; op 04 r1, r8, b 0x560',
        regs=r8(0x7FFF))
    H6 = [orr(9, 0x11), orr(10, 0x22), orr(11, 0x33), orr(12, 0x44), orr(13, 0x55), orr(14, 0x66)]
    for b in (0x584, 0x585, 0x587, 0x58C):
        add('04.22', H6 + [W(0x04, 1, 6, b)], 6, f'r2: or r9..r14 #0x11..0x66; op 04 r1, r6, b {b:#x}')
    add('04.22', [orr(9, 0x7FF), W(0x04, 1, 5, 0x5A0)], 1, 'r2: or r9 #0x7ff; op 04 r1, r5, b 0x5a0')
    add('04.23', [fF1, orp, W(0x04, 1, 6, 0x5C0)], 2, 'r2: flag set; or r9 #0x155; op 04 r1, r6, b 0x5c0')
    add('04.23', [fF0, orp, W(0x04, 1, 6, 0x5C0)], 2, 'r2: flag clear; or r9 #0x155; op 04 r1, r6, b 0x5c0')
    add('04.23', [W(0xf0, 7, 3, 0x10), orp, W(0x04, 1, 6, 0x5C0)], 2, 'r2: cmp.lo r3, #0x10; or r9 #0x155; op 04 b 0x5c0')
    add('04.23', H4 + [W(0x04, 1, 3, 0x5E3)], 4, 'r2: or r9..r12 #0x11..0x44; op 04 r1, r3, b 0x5e3')
    add('memop', [W(0xe8, 1, 63, 0x9C1)], 0, 'r2: or r1, z, b 0x9c1 (memory operand, b bits 1:0 = 1)')
    add('memop', [W(0xe8, 1, 63, 0x9C2)], 0, 'r2: or r1, z, b 0x9c2')
    add('memop', [W(0xe8, 1, 63, 0x9C3)], 0, 'r2: or r1, z, b 0x9c3')
    add('8c', [W(0x8c, 1, 8, 0x9C0)], 0, 'r2: op 8c r1 = f(r8=31, [0x1c0])', regs=r8(31))
    add('8c', [W(0x8c, 1, 3, 0x7FF)], 0, 'r2: op 8c r1 = f(r3, #0x7ff)')
    add('8c', [W(0x8c, 1, 8, 0x87A)], 0, 'r2: op 8c r1 = f(r8=0x21, b 0x87a)', regs=r8(0x21))
    add('bc', [W(0xbc, 1, 5, 0x7FF)], 0, 'r2: op bc r1 = f(r5, #0x7ff)')
    add('bc', [W(0xbc, 1, 8, 0x9C1)], 0, 'r2: op bc r1 = f(r8=0x7fffffff, b 0x9c1)', regs=r8(0x7FFFFFFF))
    add('c0', [W(0xc0, 1, 5, 0x00F)], 0, 'r2: op c0 r1 = f(r5, #0xf)')
    add('c0', [W(0xc0, 1, 8, 0x5A5)], 0, 'r2: op c0 r1 = f(r8=0x0f0f0000, #0x5a5)', regs=r8(0x0F0F0000))
    add('20', [W(0x20, 1, 63, 0x885)], 0, 'r2: op 20 r1, [z + b 0x885] (b bit 11)', dmem=D)
    add('20', [W(0x20, 1, 8, 0x86)], 0, 'r2: op 20 r1, [r8=0x1000 + b 0x86]', regs=r8(0x1000), dmem=D)
    add('20', [W(0x20, 1, 8, 0)], 0, 'r2: op 20 r1, [r8=0x1fff]', regs=r8(0x1FFF))
    add('24', [W(0x24, 1, 8, 0x2)], 0, 'r2: op 24 r1, [r8=0x1082 + b 2]', regs=r8(0x1082), dmem=D)
    add('24', [W(0x24, 1, 8, 0)], 0, 'r2: op 24 r1, [r8=0x2000] (wraps?)', regs=r8(0x2000))
    add('30', [orp, W(0x30, 0, 8, 0)], 1, 'r2: or r9 #0x155; op 30 p, [r8=0x1003]', regs=r8(0x1003))
    add('30', [W(0x30, 31, 63, 0x887)], 0, 'r2: op 30 #15, [z + b 0x887]')
    add('34', H4 + [W(0x34, 2, 8, 0)], 4, 'r2: or r9..r12; op 34 s2, [r8=0x60a]', regs=r8(0x60A), dmem=D)
    add('34', [W(0x34, 20, 8, 0x10)], 0, 'r2: op 34 #4, [r8=0x1272 + b 0x10]', regs=r8(0x1272), dmem=D)
    add('48', rd(1, 53, 4, 0x1000), 3, 'r2: 40 #1, r53=S+0x100; 48 len 4 to 0x1000', regs=pr(53, 'S', 0x100))
    add('48', rd(1, 53, 0x10, 0x1010)[:4], 3, 'r2: 40 #1, r53=S+0x140; 48 len 0x10 to 0x1010; no signal after',
        regs=pr(53, 'S', 0x140))
    add('48', [W(0x40, 1, 53, 0), orr(52, 8), orr(53, 0x640), W(0x48, 1, 53, 0), orr(53, 0x648), W(0x48, 1, 53, 0),
               orr(52, 8), W(0x08, 63, 52, 0)], 5,
        'r2: 40 r53=S+0x180; 48 8 to 0x640; 48 8 to 0x648 (the second: address advanced?)', regs=pr(53, 'S', 0x180))
    add('48', [W(0x40, 1, 53, 0), orr(52, 8), orr(53, 0x650), W(0x48, 0, 53, 0), orr(52, 8), W(0x08, 63, 52, 0)], 3,
        'r2: 40 r53=S+0x1c0; 48 #0 (d = 0) 8 to 0x650', regs=pr(53, 'S', 0x1C0))
    add('48', [W(0x44, 1, 53, 0), orr(52, 8), orr(53, 0x660), W(0x48, 1, 53, 0), orr(52, 8), W(0x08, 63, 52, 0)], 3,
        'r2: 44 r53=A+0x200 (write address); 48 8 to 0x660 (separate latches?)', regs=pr(53, 'A', 0x200))
    add('4c', wr(1, 53, 0x20, 0x600), 3, 'r2: 44 #1, r53=A+0x100; 4c len 0x20 from 0x600', regs=pr(53, 'A', 0x100),
        dmem=D)
    add('4c', [W(0x44, 1, 53, 0), orr(52, 8), orr(53, 0x608), W(0x4c, 2, 53, 0), orr(52, 8), W(0x08, 63, 52, 0)], 3,
        'r2: 44 r53=B+0x300; 4c #2 (d = 2) 8 from 0x608', regs=pr(53, 'B', 0x300), dmem=D)
    add('44', wr(0, 53, 4, 0x604), 0, 'r2: 44 #0, r53=B+0x400; 4c 4 from 0x604 (control: the latched address)',
        regs=pr(53, 'B', 0x400), dmem=D)
    for pr_ in P[R2:]:
        pr_['round'] = 2
    # ---- round 3 (after R34-20261124-115227): the round-2 fits, predicted before this run
    R3 = len(P)
    for b in (0x586, 0x5A4, 0x5A7):
        add('04.22', H4 + [W(0x04, 1, 6, b)], 4, f'r3: or r9..r12 #0x11..0x44; op 04 r1, r6, b {b:#x}')
    add('04.21', [orp, W(0x04, 1, 3, 0x544), NOP], 1, 'r3: or r9 #0x155; op 04 r1, r3, b 0x544 (constant 0)')
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 8, 0x560)], 1, 'r3: or r9, r8=0x1234; op 04 r1, r8, b 0x560',
        regs=r8(0x1234))
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 2, 0x560)], 1, 'r3: or r9, r8=0x4000; op 04 r1, r2, b 0x560',
        regs=r8(0x4000))
    add('a8', [orp, W(0xa8, 1, 3, 0x2C), NOP, W(0x38, 1, 63, 0x400)], 1,
        'r3: or r9 #0x155; op a8 r1, r3, #0x2c; nop; st s1 (p after the a8)')
    add('a8', [W(0xa8, 1, 8, 0x9C1)], 0, 'r3: op a8 r1 = f(r8=0xfffe, b 0x9c1)', regs=r8(0xFFFE))
    add('20', [W(0x20, 1, 8, 0x884)], 0, 'r3: op 20 r1, [r8=0x1001 | b 0x884]', regs=r8(0x1001))
    add('24', [W(0x24, 1, 8, 0x002)], 0, 'r3: op 24 r1, [r8=0x604 | b 2]', regs=r8(0x604), dmem=D)
    add('34', [orp, W(0x34, 0, 8, 0x886)], 1, 'r3: or r9 #0x155; op 34 p, [r8=0x2 | b 0x886]', regs=r8(2))
    add('30', [W(0x30, 18, 8, 0x003)], 0, 'r3: op 30 #2, [r8=0x700 | b 3]', regs=r8(0x700))
    add('48', [W(0x40, 1, 53, 0), orr(53, 0x20), W(0x48, 0, 53, 0), orr(52, 8), W(0x08, 63, 52, 0)], 2,
        'r3: 40 r53=S+0x300; r53 = 0x20; 48 #0 (length r53 = 0x20 to 0x20)', regs=pr(53, 'S', 0x300))
    add('48', [W(0x40, 1, 53, 0), orr(51, 8), orr(52, 0x10), orr(53, 0x6c0), W(0x48, 2, 53, 0), orr(52, 8),
               W(0x08, 63, 52, 0)], 4, 'r3: 40 r53=S+0x340; r51 = 8, r52 = 0x10; 48 #2 to 0x6c0', regs=pr(53, 'S', 0x340))
    add('4c', [W(0x44, 1, 53, 0), orr(51, 8), orr(52, 0x10), orr(53, 0x600), W(0x4c, 2, 53, 0), orr(52, 8),
               W(0x08, 63, 52, 0)], 4, 'r3: 44 r53=A+0x500; r51 = 8, r52 = 0x10; 4c #2 from 0x600', regs=pr(53, 'A', 0x500),
        dmem=D)
    add('40', [W(0x44, 1, 53, 0), orr(52, 8), orr(53, 0x6d0), W(0x48, 1, 53, 0), orr(52, 8), W(0x08, 63, 52, 0)], 0,
        'r3: 44 r53=S+0x380; 48 8 to 0x6d0 (44 sets the read address too)', regs=pr(53, 'S', 0x380))
    add('ld', [W(0x28, 1, 8, 0x004)], 0, 'r3: ld r1, [r8=0x604 + b 4] (add or or?)', regs=r8(0x604), dmem=D)
    for pr_ in P[R3:]:
        pr_['round'] = 3
    # ---- round 4 (after R34-20261124-115628): the round-3 fits, predicted before this run
    R4 = len(P)
    for f, b in ((fF1, 0x585), (fF0, 0x586), (fF1, 0x584), (fF1, 0x587), (fF0, 0x5A6)):
        add('04.22', [f] + H4 + [W(0x04, 1, 6, b)], 5,
            f'r4: flag {"set" if f == fF1 else "clear"}; or r9..r12; op 04 r1, r6, b {b:#x}')
    add('04.21', [fF0, orp, W(0x04, 1, 3, 0x544), NOP], 2, 'r4: flag clear; or r9 #0x155; op 04 r1, r3, b 0x544')
    add('04.23', [fF1, orp, W(0x04, 1, 6, 0x5E4)], 2, 'r4: flag set; or r9 #0x155; op 04 r1, r6, b 0x5e4')
    add('a8', [orp, W(0xa8, 1, 3, 0x2C), W(0x38, 0, 63, 0x400), W(0x38, 1, 63, 0x404)], 1,
        'r4: or r9 #0x155; op a8 r1, r3, #0x2c; st p [0x400]; st s1 [0x404]')
    add('04.21', [W(0xe8, 9, 8, 0), W(0x04, 1, 8, 0x560), NOP, W(0xe8, 10, 1, 0)], 1,
        'r4: or r9, r8=0x6000; op 04 r1, r8, b 0x560; nop; or r10, r1', regs=r8(0x6000))
    add('st', [orp, W(0x38, 0, 8, 0x004)], 1, 'r4: or r9 #0x155; st p, [r8=0x604 + b 4] (add or or?)', regs=r8(0x604),
        dmem=D)
    add('ld', [W(0x28, 1, 8, 0x008)], 0, 'r4: ld r1, [r8=0x604 + b 8]', regs=r8(0x604), dmem=D)
    add('48', [W(0x40, 1, 53, 0), W(0x44, 1, 52, 0), orr(53, 0x6e0), W(0x48, 2, 53, 0), W(0x08, 63, 63, 8),
               orr(51, 0x10), W(0x4c, 2, 53, 0), W(0x08, 63, 63, 8)], 3,
        'r4: 40 r53=S+0x400; 44 r52=B+0x40; 48 #2 (r51 = 8) to 0x6e0; signal #8; 4c #2 (r51 = 0x10) from 0x6e0; '
        'signal #8', regs={51: ('', 8), 52: ('B', 0x40), 53: ('S', 0x400)})
    for pr_ in P[R4:]:
        pr_['round'] = 4
    return P


def predict34(pr, regs, dmodel, flag0=False, ctl=False, endk=0x80):
    ws = list(pr['ws'])
    if ctl:
        ws[pr['subj']] = NOP
    prog = {PROBE_PC + 4 * k: ws[k] for k in range(len(ws))}
    for k in range(len(ws), len(ws) + 2):
        prog[PROBE_PC + 4 * k] = NOP
    R = list(regs) + [0]
    for n, (k, v) in pr['regs'].items():
        R[n] = (EXT_BASE[k] + v) if k else v
    R0 = list(R)
    dm0 = {o: v for o, v in pr['dmem'].items()}
    dmem, ext = dict(dm0), {}
    mrd = lambda o: dmem.get(o, dmem_word(o))
    dmodel.bind(dmem, ext)
    p, flag, hist, late = 0, flag0, [0] * 8, []
    pc, pend = PROBE_PC, None
    for _ in range(48):
        w = prog.get(pc, HALT)
        late0, late = late, []
        p_in = p
        o = exec1(w, pc, R, flag, p, mrd, endk, hist=hist, dma=dmodel, late=late)
        if o is None:
            return None
        for n, v in late0:
            # a multiply's result lands after the next word: its register, and its own slot in
            # the result history (R34 probes 111, 161); p too if the next word made no result
            R[n] = v
            hist[0] = v
            if o['p'] == p_in and o['res'] is None:
                o['p'] = v
        flag, p = o['flag'], o['p']
        hist = [p] + hist[:7]
        if o['stop'] is not None:
            end = pc if (w >> 24) & 0xFC == 0 else pc + 4
            chg = {n: R[n] for n in range(63) if R[n] != R0[n]}
            dch = {k: v for k, v in dmem.items() if v != dm0.get(k, dmem_word(k))}
            ech = {}
            for addr, v in ext.items():
                if v != ext_init(addr):
                    kk = [k for k, b in EXT_BASE.items() if b <= addr < b + EXT_BYTES][0]
                    ech[(kk, addr - EXT_BASE[kk])] = v
            return chg, dch, ech, end, o['stop']
        if o['store']:
            sp, addr, v = o['store']
            if sp == 'dmem':
                dmem[addr] = v
            elif sp.startswith('dmem'):
                nb = int(sp[4:]) // 8
                sh = 8 * (addr & 3 & ~(nb - 1))
                msk = ((1 << (8 * nb)) - 1) << sh
                o_ = addr & 0x1FFC
                dmem[o_] = (mrd(o_) & ~msk & M32) | ((v << sh) & msk)
            else:
                return None
        nxt = pc + 4
        if pend is not None:
            nxt, pend = pend, None
        if o['jump'] is not None:
            pend = o['jump']
        pc = nxt
    return None


def emit_probes34(out):
    P = probe_list34()
    R = probe_regs()
    with open(out, 'w') as f:
        f.write('// generated by tools/vce-dis.py --emit-probes34: the R34 probe table\n')
        f.write('// (our own VCE words; nothing taken from start.elf)\n')
        f.write(f'#define R34_NPROBES {len(P)}u\n#define R34_PROBE_PC {PROBE_PC:#x}u\n')
        f.write(f'#define R34_NOP {NOP:#x}u\n#define R34_HALT {HALT:#x}u\n#define R34_EXT_BYTES {EXT_BYTES:#x}u\n')
        f.write('typedef struct { uint8_t reg, kind; uint32_t val; } r34_reg_t;\n')
        f.write('typedef struct { uint32_t off, val; } r34_dm_t;\n')
        f.write('typedef struct { uint32_t w[8]; uint8_t nw, subj, nreg, ndm; r34_reg_t reg[4]; r34_dm_t dm[6]; '
                'const char *op; } r34_probe_t;\n')
        f.write('static const uint32_t r34_probe_regs[63] = {\n')
        for i in range(0, 63, 6):
            f.write('    ' + ', '.join(f'{v:#010x}' for v in R[i:i + 6]) + ',\n')
        f.write('};\nstatic const r34_probe_t r34_probes[R34_NPROBES] = {\n')
        for i, pr in enumerate(P):
            ws = pr['ws'] + [0] * (8 - len(pr['ws']))
            rg = ', '.join(f'{{ {n}, {KIND[k]}, {v:#x} }}' for n, (k, v) in pr['regs'].items()) or '{ 0, 0, 0 }'
            dm = ', '.join(f'{{ {o:#x}, {v:#x} }}' for o, v in pr['dmem'].items()) or '{ 0, 0 }'
            f.write(f"    {{ {{ {', '.join(f'{x:#010x}' for x in ws)} }}, {len(pr['ws'])}, {pr['subj']}, "
                    f"{len(pr['regs'])}, {len(pr['dmem'])}, {{ {rg} }}, {{ {dm} }}, \"{pr['op']}\" }},"
                    f"   // {i}: {pr['what']}\n")
        f.write('};\n')


def parse_probe_lines34(log):
    got = {}
    for l in open(log, errors='replace'):
        m = re.match(r'NOTE (PROBE|PCTL) (\d+) (\w+):? (.*)', l)
        if not m:
            continue
        side, n, kind, rest = m.group(1), int(m.group(2)), m.group(3), m.group(4)
        g = got.setdefault((n, side), dict(regs={}, mem={}, ext={}, vce={}, order=len(got)))
        if kind == 'run':
            for k, v in re.findall(r'(\w+)=(0x[0-9a-f]+|\d+)\b', rest):
                if k != 'op':
                    g[k] = int(v, 0)
        elif kind == 'regs':
            for k, v in re.findall(r'r(\d+)=(0x[0-9a-f]+)', rest):
                g['regs'][int(k)] = int(v, 16)
        elif kind == 'dmem':
            for k, v in re.findall(r'\+(0x[0-9a-f]+)=(0x[0-9a-f]+)', rest):
                g['mem'][int(k, 16)] = int(v, 16)
        elif kind == 'ext':
            for k, o, v in re.findall(r'([SAB])\+(0x[0-9a-f]+)=(0x[0-9a-f]+)', rest):
                g['ext'][(k, int(o, 16))] = int(v, 16)
        elif kind == 'vce':
            for k, v in re.findall(r'\+(0x[0-9a-f]+)=(0x[0-9a-f]+)', rest):
                g['vce'][int(k, 16)] = int(v, 16)
    return got


def _res34(g):
    regs = {k: v for k, v in g['regs'].items() if k != 63}
    s = (f"regs {' '.join(f'r{k}={v:#x}' for k, v in sorted(regs.items())) or '-'}; "
         f"dmem {' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(g['mem'].items())) or '-'}; "
         f"ext {' '.join(f'{k}+{o:#x}={v:#x}' for (k, o), v in sorted(g['ext'].items())) or '-'}; "
         f"EX0 {g.get('ex', 0):#x} reason {g.get('reason', 0)} stopped {g.get('stopped', 0)}"
         f"{' HANG' if g.get('hang') else ''}")
    return regs, s


def probes34_report(a):
    P = probe_list34()
    R = probe_regs()
    got = parse_probe_lines34(a.probes)
    dmodel = DmaModel()
    npred = nmatch = 0
    per_op = {}
    rnd = {1: [0, 0], 2: [0, 0], 3: [0, 0], 4: [0, 0]}
    cpred = [0, 0]
    # the runs in the order the Pi made them (each probe: the control first, then the probe), so
    # the DMA model's latched addresses carry over as on the hardware
    for i, pr in enumerate(P):
        gc, gp = got.get((i, 'PCTL')), got.get((i, 'PROBE'))
        txt = ' ; '.join(dis(x)[0] for x in pr['ws'])
        print(f"probe {i:3d} op {pr['op']:5s} subject word {pr['subj']} {pr['ws'][pr['subj']]:08x}: {pr['what']}\n"
              f"       words: {txt}")
        e = per_op.setdefault(pr['op'], dict(n=0, differ=0, pred=0, match=0))
        if gc is None or gp is None:
            print('       no result in the log')
            continue
        e['n'] += 1
        rc, sc = _res34(gc)
        rp, sp = _res34(gp)
        same = (rc, gc['mem'], gc['ext'], gc.get('ex'), gc.get('reason'), gc.get('st', 0) >> 25 & 1) == \
               (rp, gp['mem'], gp['ext'], gp.get('ex'), gp.get('reason'), gp.get('st', 0) >> 25 & 1)
        e['differ'] += not same
        for side, g, ctl, s, regs in (('control', gc, True, sc, rc), ('probe', gp, False, sp, rp)):
            q = predict34(pr, R, dmodel, flag0=bool((g.get('st0', 0) >> 25) & 1), ctl=ctl)
            if q is None:
                print(f"       {side:7s} predicted: none\n                hardware:  {s}")
                continue
            chg, mem, ext, end, reason = q
            ok = (regs == chg and g['mem'] == mem and g['ext'] == ext and g.get('ex', -1) == end and
                  g.get('reason', -1) == reason and g.get('stopped', 0) == 1)
            if not ctl:
                npred += 1
                nmatch += ok
                e['pred'] += 1
                e['match'] += ok
                rnd[pr.get('round', 1)][0] += 1
                rnd[pr.get('round', 1)][1] += ok
            else:
                cpred[0] += 1
                cpred[1] += ok
            ptxt = (f"regs {' '.join(f'r{k}={v:#x}' for k, v in sorted(chg.items())) or '-'}; dmem "
                    f"{' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(mem.items())) or '-'}; ext "
                    f"{' '.join(f'{k}+{o:#x}={v:#x}' for (k, o), v in sorted(ext.items())) or '-'}; "
                    f"EX0 {end:#x} reason {reason}")
            print(f"       {side:7s} {'MATCH' if ok else 'DIFFERS'}  predicted: {ptxt}\n                hardware:  {s}")
        print(f"       probe vs control: {'same' if same else 'DIFFERENT'}")
    print(f"probes: {len(P)} in the table, {sum(e['n'] for e in per_op.values())} with both runs in the log, "
          f"{npred} with a prediction for the probe run, {nmatch} matched")
    print(f"   round 1 (the inputs the model was fitted to): {rnd[1][0]} predicted, {rnd[1][1]} matched; "
          f"round 2 (fresh inputs): {rnd[2][0]} predicted, {rnd[2][1]} matched; round 3 (fresh inputs, "
          f"predicted with the model fitted to rounds 1-2): {rnd[3][0]} predicted, {rnd[3][1]} matched; round 4 "
          f"(fresh inputs, predicted with the model fitted to rounds 1-3): {rnd[4][0]} predicted, {rnd[4][1]} matched")
    print(f"   control runs: {cpred[0]} with a prediction, {cpred[1]} matched")
    print('per opcode (probes with both runs / differing from their control / predicted / matched):')
    for op, e in per_op.items():
        print(f"   op {op:5s}: {e['n']:2d} probes, {e['differ']:2d} differ from the control, "
              f"{e['pred']:2d} predicted, {e['match']:2d} matched -> "
              f"{'an effect seen' if e['differ'] else 'NO effect seen against the control'}")
    return 0


# ---- logs
def bulk_from_log(log, name):
    data, bad, total, n = bytearray(), 0, None, None
    inside = False
    for l in open(log, errors='replace'):
        f = l.split()
        if l.startswith('BULK BEGIN ') and f'name={name} ' in l + ' ':
            inside, n = True, int(l.split('bytes=')[1].split()[0])
        elif inside and l.startswith('BULK ROW '):
            b = bytes.fromhex(f[3])
            bad += zlib.crc32(b) != int(f[4], 16)
            data += b
        elif inside and l.startswith('BULK END '):
            total = int(l.split('crc=')[1].split()[0], 16)
            break
    ok = total is not None and bad == 0 and len(data) == n and zlib.crc32(bytes(data)) == total
    print(f"log BULK {name}: {len(data)} of {n} bytes, {bad} bad row CRCs, total crc32 "
          f"{zlib.crc32(bytes(data)):08x} (END {'none' if total is None else f'{total:08x}'}): "
          f"{'ok' if ok else 'BAD'}")
    return bytes(data) if ok else None


def parse_traces(b):
    w = struct.unpack('<%dI' % (len(b) // 4), b)
    i, out = 0, []
    while i < len(w):
        if w[i] != 0x31525456:
            raise ValueError(f'no trace header at word {i}')
        f, j, ncw = w[i + 1], w[i + 2], w[i + 3]
        cw = list(w[i + 4:i + 4 + ncw])
        i += 4 + ncw
        steps = []
        regs, cws = [None] * 64, [None] * ncw
        while i < len(w) and w[i] != 0x31525456:
            step, st, pf0, ex0, mlo, mhi, mc = w[i:i + 7]
            i += 7
            chg_r, chg_c = {}, {}
            for n in range(64):
                if ((mlo >> n) if n < 32 else (mhi >> (n - 32))) & 1:
                    chg_r[n] = (regs[n], w[i])
                    regs[n] = w[i]
                    i += 1
            for n in range(ncw):
                if (mc >> n) & 1:
                    chg_c[cw[n]] = (cws[n], w[i])
                    cws[n] = w[i]
                    i += 1
            steps.append(dict(step=step, st=st, pf0=pf0, ex0=ex0, r=chg_r, c=chg_c, regs=list(regs)))
        out.append(dict(frame=f, slice=j, cw=cw, steps=steps))
    return out


def trace_report(a, pw, plen):
    b = bulk_from_log(a.trace, a.bulk)
    if b is None:
        return 1
    allpcs = set()
    traces = parse_traces(b)
    for t in traces:
        S = t['steps']
        print(f"== trace frame {t['frame']} slice {t['slice']}: {len(S) - 1} steps "
              f"(record 0 = the state before the first step)")
        last = S[-1]
        print(f"   last step: STATUS {last['st']:08x} (reason {(last['st'] >> 16) & 0x1F}), PF0 {last['pf0']:#x} "
              f"EX0 {last['ex0']:#x}")
        # an instruction is the word in EX0 at record k; it executes in step k+1 (its writes show in
        # record k+1, R30 docs/vce-isa.md); a record whose EX0 equals the next one's is a stall
        per = {}
        execd = []
        for k in range(len(S) - 1):
            pc = S[k]['ex0']
            # records 0..2 hold stale EX0s while the pipeline fills: the entry word is in EX0 at
            # record 3 (R29; R30 counted record 2's stale word, R33 found it is the word before the entry)
            if k < 3 or pc >= plen:
                continue
            if S[k + 1]['ex0'] == pc and k + 1 < len(S) - 1:
                stall = True
            else:
                stall = False
            e = per.setdefault(pc, dict(n=0, stalls=0, regs=set(), cw=set()))
            if stall:
                e['stalls'] += 1
            else:
                e['n'] += 1
                execd.append(pc)
            e['regs'] |= set(S[k + 1]['r'].keys())
            e['cw'] |= set(S[k + 1]['c'].keys())
        pcs = sorted(per)
        t['xpcs'] = set(e for e in pcs if per[e]['n'])
        allpcs |= set(pcs)
        print(f"   distinct PCs executed: {len(pcs)} of {plen // 4} words of {a.prog_name} (length {plen:#x}); "
              f"instructions executed {len(execd)}, stall steps {sum(e['stalls'] for e in per.values())}")
        for pc in pcs:
            e = per[pc]
            txt, ok = dis(pw[pc // 4], pc)
            rr = ' '.join(f'r{n}' for n in sorted(e['regs']))
            cc = ' '.join(f'+{o:#x}' for o in sorted(e['cw']))
            print(f"   {pc:04x}: {pw[pc // 4]:08x}  {txt:36s} x{e['n']}{' stall %d' % e['stalls'] if e['stalls'] else ''}"
                  f"  regs: {rr or '-'}  codec: {cc or '-'}")
        if a.dump:
            for s in S:
                ex = s['ex0']
                word = pw[ex // 4] if ex < plen else 0
                rr = ' '.join(f"r{n}={v[1]:x}" for n, v in s['r'].items()) if s['step'] else ''
                cc = ' '.join(f"+{o:x}={v[1]:x}" for o, v in s['c'].items()) if s['step'] else ''
                print(f"  {s['step']:5d} st={s['st']:08x} pf={s['pf0']:04x} ex={ex:04x} {word:08x}  {rr} {cc}")
    model_check(traces, pw, plen)
    unnamed = [pc for pc in sorted(allpcs) if not dis(pw[pc // 4])[1]]
    if a.coverage:
        # every word of the program the disassembler cannot name, and in which traces it executed
        labels = dict(kv.split('=') for kv in a.coverage.split(','))
        ex = [(labels.get(str(t['frame']), f"f{t['frame']}"), t['xpcs']) for t in traces]
        allun = [4 * i for i in range(plen // 4) if not dis(pw[i], 4 * i)[1]]
        print(f"coverage of the {len(allun)} words of {a.prog_name} the disassembler cannot name:")
        for lab, xp in ex:
            print(f"   {lab}: {len(xp)} distinct words executed; of the unnamed: {sum(pc in xp for pc in allun)}")
        for pc in allun:
            w = [lab for lab, xp in ex if pc in xp]
            print(f"   {pc:04x}: {pw[pc // 4]:08x}  op {pw[pc // 4] >> 24:02x}  executed in: {' '.join(w) if w else 'none'}")
    ops = sorted(set(pw[pc // 4] >> 24 for pc in allpcs))
    print(f"executed words over both traces: {len(allpcs)} distinct; opcodes {' '.join('%02x' % o for o in ops)}")
    print(f"words the disassembler cannot name: {len(unnamed)}" +
          (': ' + ' '.join(f'{pc:04x}={pw[pc // 4]:08x}' for pc in unnamed) if unnamed else ''))
    return 0


def parse_vtr2(b):
    """R36: per-slice EX0-only traces ('VTR2': frame, slice, records, last STATUS, PF0, EX0,
    then the EX0 of records 0..n-1 as halfwords)."""
    w = struct.unpack('<%dI' % (len(b) // 4), b)
    i, out = 0, []
    while i < len(w):
        if w[i] != 0x32525456:
            raise ValueError(f'no VTR2 header at word {i}')
        f, j, n, st, pf0, ex0 = w[i + 1:i + 7]
        i += 7
        hw = []
        for k in range((n + 1) // 2):
            hw += [w[i + k] & 0xFFFF, w[i + k] >> 16]
        i += (n + 1) // 2
        out.append(dict(frame=f, slice=j, ex=hw[:n], st=st, pf0=pf0, ex0=ex0))
    return out


def executed(exs, plen):
    """the executed-word sequence of a stepped slice from its per-record EX0s: the word in EX0
    at record k executes in step k+1; records 0..2 hold stale EX0s (R29/R33); a record whose
    EX0 equals the next one's (not the last) is a stall"""
    out = []
    for k in range(len(exs) - 1):
        pc = exs[k]
        if k < 3 or pc >= plen:
            continue
        if exs[k + 1] == pc and k + 1 < len(exs) - 1:
            continue
        out.append(pc)
    return out


R36_TAIL = [0x1580, 0x1584, 0x1588]   # R36: event, r17 = 7, signal r17: run free from 0x1580


def r36_report(a, pw, plen):
    """R36: dec-prog single-stepped inside the firmware's own decode of the R26 stream.
    Every slice: r36_light (EX0 per step); slice 0 of frames 0 and 1 also r36_trace (R30's
    full record).  Stepping ends on our halt over the event word at 0x1580 and the last three
    words run free, so each stepped sequence is completed with R36_TAIL."""
    lb = bulk_from_log(a.r36, 'r36_light')
    fb = bulk_from_log(a.r36, 'r36_trace')
    if lb is None or fb is None:
        return 1
    light = parse_vtr2(lb)
    full = parse_traces(fb)
    print(f"{len(light)} slices in r36_light, {len(full)} in r36_trace")
    seqs = {}
    bad = 0
    for t in light:
        st, ex0 = t['st'], t['ex0']
        seq = executed(t['ex'], plen)
        # the halt over the event word stops the VCE as soon as it reaches EX0 (R36-20261124-130238: the
        # last record shows EX0 0x1580 with reason 0, the one before the delay-slot word 0x1564), so the
        # stepped words end before 0x1580 and the three tail words run free
        ok = (st >> 16) & 0x1F == 0 and ex0 == R36_TAIL[0] and t['ex'][-1] == R36_TAIL[0]
        bad += not ok
        seq = seq + R36_TAIL if ok else seq
        seqs[(t['frame'], t['slice'])] = seq
        print(f"frame {t['frame']} slice {t['slice']}: {len(t['ex']) - 1} steps, last STATUS {st:08x} (reason "
              f"{(st >> 16) & 0x1F}) EX0 {ex0:#x} {'= the halt over the event word' if ok else 'NOT at the event word'}; "
              f"{len(seq)} words executed ({len(seq) - 3 if ok else len(seq)} stepped + 3 run free), "
              f"{len(set(seq))} distinct")
    # the full records carry the same EX0 sequence
    for t in full:
        exs = [s['ex0'] for s in t['steps']]
        k = (t['frame'], t['slice'])
        lseq = seqs.get(k)
        fseq = executed(exs, plen)
        fseq = fseq + R36_TAIL if exs[-1] == R36_TAIL[0] else fseq
        print(f"r36_trace frame {t['frame']} slice {t['slice']}: {len(t['steps']) - 1} steps; its executed sequence "
              f"{'EQUALS' if lseq == fseq else 'DIFFERS from'} r36_light's")
    # distinct words per slice type
    I = set().union(*[set(v) for (f, j), v in seqs.items() if f == 0])
    P = set().union(*[set(v) for (f, j), v in seqs.items() if f > 0])
    for nm, X in (('I (frame 0, 4 slices)', I), ('P (frames 1..5, 20 slices)', P)):
        un = sorted(pc for pc in X if not dis(pw[pc // 4], pc)[1])
        print(f"distinct dec-prog words executed in {nm}: {len(X)}; unnamed among them: {len(un)}" +
              (': ' + ' '.join(f'{pc:04x}' for pc in un) if un else ''))
    allun = [4 * i for i in range(plen // 4) if not dis(pw[i], 4 * i)[1]]
    print(f"dec-prog words the disassembler cannot name: {len(allun)}; executed in I: "
          f"{sum(pc in I for pc in allun)}, in P: {sum(pc in P for pc in allun)}")
    print(f"words executed in I or P: {len(I | P)}; in P only: {len(P - I)}; in I only: {len(I - P)}")
    # the 29 words the R33-era disassembler could not name (named since by R34's ops; the words
    # the dec-word-features goal follows)
    r34 = [4 * i for i in range(plen // 4) if r34_new(pw[i])]
    print(f"dec-prog words unnamed before R34 (named by R34's ops): {len(r34)}; executed in I: "
          f"{sum(pc in I for pc in r34)}, in P: {sum(pc in P for pc in r34)}")
    for pc in r34:
        lab = [nm for nm, X in (('I', I), ('P', P)) if pc in X]
        print(f"   {pc:04x}: {pw[pc // 4]:08x}  {dis(pw[pc // 4], pc)[0]:32s} executed in: {' '.join(lab) or 'none'}")
    # against R30's trace of the same slices in our own decode
    rb = bulk_from_log(a.ref, 'r30_trace')
    if rb is not None:
        for t in parse_traces(rb):
            k = (t['frame'], t['slice'])
            rseq = executed([s['ex0'] for s in t['steps']], plen)
            fseq = seqs.get(k)
            if fseq is None:
                print(f"frame {k[0]} slice {k[1]}: no R36 trace")
                continue
            n = min(len(rseq), len(fseq))
            d = next((i for i in range(n) if rseq[i] != fseq[i]), None)
            if d is None and len(rseq) == len(fseq):
                print(f"frame {k[0]} slice {k[1]} vs R30 (our decode, {os.path.basename(a.ref)}): the executed PC "
                      f"sequences are EQUAL ({len(fseq)} words)")
            else:
                d = n if d is None else d
                print(f"frame {k[0]} slice {k[1]} vs R30 (our decode): first difference at executed word {d} of "
                      f"{len(fseq)} (R30 {len(rseq)}): firmware {fseq[d] if d < len(fseq) else 0:#06x} R30 "
                      f"{rseq[d] if d < len(rseq) else 0:#06x}; the 6 words before: "
                      f"{' '.join(f'{x:04x}' for x in fseq[max(0, d - 6):d])}")
    print(f"CHECK R36.trace laptop {'PASS' if not bad and len(light) == 24 else 'FAIL'}: {len(light)} slices, "
          f"{bad} not ending at the event word")
    return 0


def parse_vtr3(b):
    """R37: R36's VTR2 with the stream and the slice type ('VTR3': stream, frame, launch,
    slice_type (0 P, 1 B, 2 I), records, last STATUS, PF0, EX0, then EX0s as halfwords)."""
    w = struct.unpack('<%dI' % (len(b) // 4), b)
    i, out = 0, []
    while i < len(w):
        if w[i] != 0x33525456:
            raise ValueError(f'no VTR3 header at word {i}')
        sid, f, j, ty, n, st, pf0, ex0 = w[i + 1:i + 9]
        i += 9
        hw = []
        for k in range((n + 1) // 2):
            hw += [w[i + k] & 0xFFFF, w[i + k] >> 16]
        i += (n + 1) // 2
        out.append(dict(stream=sid, frame=f, slice=j, type='PBI'[ty] if ty < 3 else '?', ex=hw[:n], st=st,
                        pf0=pf0, ex0=ex0))
    return out


R37_FEATURES = [('r26', 'baseline (R26 stream, control)'), ('cabac', 'CABAC'), ('t8x8', '8x8 transform'),
                ('bframe', 'B frames'), ('wpred', 'weighted P'), ('ref3', '3 reference frames'), ('mbaff', 'MBAFF')]


def r37_report(a, pw, plen):
    """R37: per feature stream, dec-prog's executed words (R36's sequence rule), the distinct words
    per slice type, and for each of the 29 words named by R34's ops the step count per stream."""
    from collections import Counter
    r34 = [4 * i for i in range(plen // 4) if r34_new(pw[i])]
    dm = {}
    for l in open(a.r37, errors='replace'):
        m = re.match(r'NOTE SUMMARY S(\d+) (\w+): .*identical to ffmpeg.s: decode 1 (\d+)/(\d+), decode 2 (\d+)/(\d+)', l)
        if m:
            dm[m.group(2)] = (int(m.group(3)), int(m.group(5)), int(m.group(4)))
    cov, bad_all = {}, 0
    for tag, feat in R37_FEATURES:
        print(f"==== {tag}: {feat}")
        b = bulk_from_log(a.r37, f'r37_{tag}_light')
        if b is None:
            print(f"{tag}: no trace")
            continue
        tr = parse_vtr3(b)
        cnt, by_type, bad, per_slice = Counter(), {}, 0, []
        for t in tr:
            seq = executed(t['ex'], plen)
            ok = (t['st'] >> 16) & 0x1F == 0 and t['ex0'] == R36_TAIL[0] and t['ex'][-1] == R36_TAIL[0]
            bad += not ok
            seq = seq + R36_TAIL if ok else seq
            cnt.update(seq)
            by_type.setdefault(t['type'], set()).update(seq)
            sc = Counter(pc for pc in seq if pc in r34)
            if sc:
                per_slice.append((t, sc))
        allw = set(cnt)
        ntype = Counter(t['type'] for t in tr)
        print(f"{tag}: {len(tr)} slices ({' '.join(f'{k} {ntype[k]}' for k in sorted(ntype))}), "
              f"{bad} not ending at the event word; distinct dec-prog words executed: {len(allw)}; " +
              ', '.join(f"in {k} slices {len(v)}" for k, v in sorted(by_type.items())))
        hit = {pc: cnt[pc] for pc in r34 if cnt[pc]}
        print(f"{tag}: of the {len(r34)} words named by R34's ops (unnamed before R34), executed: {len(hit)}" +
              (': ' + ' '.join(f'{pc:04x}x{n}' for pc, n in sorted(hit.items())) if hit else ''))
        # per slice, so ratios between the words can be checked slice by slice, not only in the totals
        for t, sc in per_slice:
            print(f"{tag}:   frame {t['frame']} launch {t['slice']} ({t['type']}): " +
                  ' '.join(f'{pc:04x}x{n}' for pc, n in sorted(sc.items())))
        d = dm.get(tag)
        print(f"{tag}: firmware decode vs ffmpeg (Pi frame CRC-32s): " +
              (f"decode 1 {d[0]}/{d[2]}, decode 2 {d[1]}/{d[2]} byte-identical" if d else 'no SUMMARY line'))
        cov[tag] = (hit, by_type, d, allw)
        if tag != 'r26' and 'r26' in cov:
            extra = sorted(allw - cov['r26'][3])
            print(f"{tag}: words executed that the control (r26) did not execute: {len(extra)}" +
                  (f" ({sum(not dis(pw[pc // 4], pc)[1] for pc in extra)} still unnamed)" if extra else ''))
        bad_all += bad
    print("==== the 29 words named by R34's ops: step counts per stream (0 = not executed)")
    print("word  value     disassembly                      " + ' '.join(f'{t:>6s}' for t, _ in R37_FEATURES))
    for pc in r34:
        row = ' '.join(f"{cov[t][0].get(pc, 0) if t in cov else '-':>6}" for t, _ in R37_FEATURES)
        print(f"{pc:04x}  {pw[pc // 4]:08x}  {dis(pw[pc // 4], pc)[0]:32s} {row}")
    reached = [pc for pc in r34 if any(pc in cov[t][0] for t in cov)]
    print(f"words of the 29 executed by any stream: {len(reached)}; unreached: {len(r34) - len(reached)}")
    if 'r26' in cov:
        bt = cov['r26'][1]
        print(f"control r26: distinct words in I {len(bt.get('I', ()))}, in P {len(bt.get('P', ()))} "
              f"(R36: 485 in I, 624 in P): {'EQUAL' if (len(bt.get('I', ())), len(bt.get('P', ()))) == (485, 624) else 'DIFFERENT'}")
    print(f"CHECK R37.coverage laptop {'PASS' if len(cov) == len(R37_FEATURES) and not bad_all else 'FAIL'}: "
          f"{len(cov)} of {len(R37_FEATURES)} streams' traces read, {bad_all} slices not ending at the event word")
    return 0


LOAD_REC = 1      # the trace record (k + LOAD_REC) whose register file shows a load's value


def memform(w):
    """a word with a data-memory, SDRAM or codec operand (its result can't be checked from a
    trace that records registers only)"""
    op, d, a, b = fields(w)
    base = op & 0xFC
    if base in (0x20, 0x24, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x4c):
        return True
    return bool(b & 0x800) and base in ALU or (base in CMPS and bool(b & 0x800))


def model_check(traces, pw, plen):
    """run every executed program word of the traces through exec1 with the traced registers
    and flag, and compare what it can predict: register results, the flag after a compare, the
    branch decision (and target), and that a skipped word changed nothing.  R34: the result
    history s1..s3 is tracked as well, and the words R34 newly names (r34_new) that have no
    memory or codec operand get their own tally."""
    from collections import Counter
    agree, differ, notes = Counter(), Counter(), []
    n_agree, n_differ, n_pc, n_unchk = Counter(), Counter(), {}, Counter()
    for t in traces:
        S = t['steps']
        p = None
        hist = [None] * 8
        for k in range(3, len(S) - 2):
            pc = S[k]['ex0']
            if pc >= plen or S[k + 1]['ex0'] == pc:
                continue
            w = pw[pc // 4]
            op, d, a, b = fields(w)
            base = op & 0xFC
            new = r34_new(w) and not memform(w)
            R = [0 if v is None else v for v in S[k]['regs'][:63]] + [0]
            known = all(S[k]['regs'][n] is not None for n in (a, d) if n < 63)
            flag = bool((S[k]['st'] >> 25) & 1)
            mem_b = bool(b & 0x800) and base not in (0x28, 0x2c, 0x38, 0x3c, 0x70, 0x04, 0x20, 0x24, 0x30, 0x34,
                                                     0x40, 0x44, 0x48, 0x4c)
            h = [p] + hist[1:]
            o = exec1(w, pc, list(R), flag, 0 if p is None else p, lambda o: 0, hist=h)  # memory operands: not checked
            if o is not None and base == 0x04 and (b & 0xFE0) in OP04H and (b & 7) < 4 and h[b & 7] is None:
                o = None                          # its second operand (p or s<k>) is not known here
            kind = dis(w)[0].split()[0].split('.')[0]
            res_p = None
            tally = None
            if o is None or not known:
                agree['not checkable'] += 1
                if new:
                    n_unchk['unknown input' if o is not None or r34_new(w) else 'outside the model'] += 1
                # a codec read (ldio) passes its value on as p: take it from the trace record
                # k + LOAD_REC (R34: 1 and 2 give the same 526 agree, 0 differ on R33's trace)
                p = None
                if base == 0x2c and d != 63 and (op & 3 == 0 or (op & 3 == 2) != flag):
                    p = S[k + LOAD_REC]['regs'][d]
            else:
                nxt = S[k + 1]
                if not o['run']:
                    ok = d == 63 or d not in nxt['r'] or base in (0x38, 0x3c, 0x70, 0xf0, 0xf4, 0x08, 0x00, 0x30, 0x34,
                                                                  0x40, 0x44, 0x48, 0x4c)
                    tally = 'skipped (predicate)'
                elif base == 0x70 or (base == 0x04 and b >> 6 == 0x0f):
                    taken_to = S[k + 2]['ex0']
                    exp = o['jump'] if o['jump'] is not None else pc + 8
                    ok = taken_to == exp
                    tally = 'branch'
                    if not ok:
                        notes.append(f'{pc:04x} {dis(w)[0]}: next {taken_to:#x}, model {exp:#x}')
                elif base in CMPS:
                    if mem_b:
                        agree['not checkable'] += 1
                    else:
                        ok = bool((nxt['st'] >> 25) & 1) == o['flag']
                        tally = 'compare flag'
                        if not ok:
                            notes.append(f'{pc:04x} {dis(w)[0]}: flag {(nxt["st"] >> 25) & 1}, model {int(o["flag"])}')
                elif base == 0x04 and b >> 6 == 0x1e:
                    agree['fl (unit condition) flag -> %d' % ((nxt['st'] >> 25) & 1)] += 1
                elif o['res'] is not None and d != 63 and not mem_b and base not in (0x28, 0x2c, 0x20, 0x24):
                    # a multiply's register write lands one word late (R34): compare one record on
                    got = (S[k + 2] if MUL_OPS(base, b) else nxt)['regs'][d]
                    ok = got == o['res']
                    tally = 'register result'
                    if not ok:
                        notes.append(f'{pc:04x} {dis(w)[0]}: r{d} = {got:#x}, model {o["res"]:#x}')
                else:
                    agree['not checkable'] += 1
                    if new:
                        n_unchk['no register result (d = z)'] += 1
                if tally:
                    (agree if ok else differ)[tally] += 1
                    if new:
                        (n_agree if ok else n_differ)[f'{kind} {tally}'] += 1
                        e = n_pc.setdefault(pc, [0, 0])
                        e[0 if ok else 1] += 1
                # p: the value the instruction produced, from the trace when it wrote a register
                if not o['run']:
                    pass
                elif base in (0x28, 0x2c, 0x20, 0x24) and d != 63:
                    p = nxt['regs'][d]
                elif base in CMPS:
                    p = None if mem_b else o['p']
                elif base in (0x70, 0x38, 0x3c, 0x30, 0x34, 0x40, 0x44, 0x48, 0x4c, 0x08, 0x0c):
                    pass
                elif MUL_OPS(base, b):
                    p = None                       # late; not followed here
                elif o['res'] is not None and not mem_b:
                    p = o['res'] if d == 63 else nxt['regs'][d]
                else:
                    p = None
            hist = [p] + hist[:7]
    n_ok = sum(v for k, v in agree.items() if k != 'not checkable' and not k.startswith('fl'))
    print(f"model check over the traces (tools/vce-dis.py exec1 on the traced registers and flag): "
          f"{n_ok} agree, {sum(differ.values())} differ, {agree['not checkable']} not checkable "
          f"(data-memory or codec operand, or an unknown input)")
    for k in sorted(set(agree) | set(differ)):
        if k != 'not checkable' and (agree[k] or differ[k]):
            print(f"   {k}: {agree[k]} agree, {differ[k]} differ")
    for n in notes[:20]:
        print('   differs: ' + n)
    print(f"R34 model check of the executed words R34 newly names (r34_new) with no memory or codec operand: "
          f"{sum(n_agree.values())} agree, {sum(n_differ.values())} differ, {sum(n_unchk.values())} not checkable "
          f"({', '.join(f'{k}: {v}' for k, v in sorted(n_unchk.items())) or '-'})")
    for k in sorted(set(n_agree) | set(n_differ)):
        print(f"   {k}: {n_agree[k]} agree, {n_differ[k]} differ")
    print(f"   per word ({len(n_pc)} distinct words checked):")
    for pc in sorted(n_pc):
        print(f"   {pc:04x}: {pw[pc // 4]:08x}  {dis(pw[pc // 4])[0]:36s} {n_pc[pc][0]} agree, {n_pc[pc][1]} differ")
    return sum(n_differ.values())


def probes_report(a):
    P = probe_list()
    R = probe_regs()
    got = {}
    for l in open(a.probes, errors='replace'):
        m = re.match(r'NOTE PROBE (\d+) (\w+):? (.*)', l)
        if not m:
            continue
        n, kind, rest = int(m.group(1)), m.group(2), m.group(3)
        g = got.setdefault(n, dict(regs={}, mem={}, io={}))
        if kind == 'run':
            for k, v in re.findall(r'(\w+)=(0x[0-9a-f]+|\d+)', rest):
                g[k] = int(v, 0)
        elif kind == 'regs':
            for k, v in re.findall(r'r(\d+)=(0x[0-9a-f]+)', rest):
                g['regs'][int(k)] = int(v, 16)
        elif kind == 'dmem':
            for k, v in re.findall(r'\+(0x[0-9a-f]+)=(0x[0-9a-f]+)', rest):
                g['mem'][int(k, 16)] = int(v, 16)
        elif kind == 'io':
            for k, v in re.findall(r'\+(0x[0-9a-f]+)=(0x[0-9a-f]+)', rest):
                g['io'][int(k, 16)] = int(v, 16)
    npred = nmatch = 0
    for i, (w0, w1, cls, what) in enumerate(P):
        g = got.get(i)
        if g is None:
            print(f"probe {i:3d} {w0:08x} {cls}: no result in the log")
            continue
        regs = {k: v for k, v in g['regs'].items() if k != 63}
        res = (f"regs {' '.join(f'r{k}={v:#x}' for k, v in sorted(regs.items())) or '-'}; "
               f"dmem {' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(g['mem'].items())) or '-'}; "
               f"EX0 {g.get('ex', 0):#x} reason {g.get('reason', 0)} stopped {g.get('stopped', 0)}")
        if g['io']:
            res += '; io ' + ' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(g['io'].items()))
        ws = [w0] + (w1 if isinstance(w1, list) else [w1])
        p = predict(ws, R, flag0=bool((g.get('st0', 0) >> 25) & 1))
        txt = ' ; '.join(dis(x)[0] for x in ws if x)
        if p is None:
            print(f"probe {i:3d} {w0:08x} {cls:7s} {txt:44s} predicted: none ({what})\n       hardware:  {res}")
            continue
        chg, mem, io, end, reason = p
        io_ok = all(g['io'].get(k) == v for k, v in io.items())
        ok = (regs == chg and g['mem'] == mem and io_ok and g.get('ex', -1) == end and
              g.get('reason', -1) == reason and g.get('stopped', 0) == 1)
        npred += 1
        nmatch += ok
        ptxt = (f"regs {' '.join(f'r{k}={v:#x}' for k, v in sorted(chg.items())) or '-'}; dmem "
                f"{' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(mem.items())) or '-'}; EX0 {end:#x} reason {reason}")
        if io:
            ptxt += '; io ' + ' '.join(f'+{k:#x}={v:#x}' for k, v in sorted(io.items()))
        print(f"probe {i:3d} {w0:08x} {cls:7s} {txt:44s} {'MATCH' if ok else 'DIFFERS'} ({what})\n"
              f"       predicted: {ptxt}\n       hardware:  {res}")
    print(f"probes: {len(P)} in the table, {len(got)} with results, {npred} with a prediction, "
          f"{nmatch} matched")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trace')
    ap.add_argument('--dump', action='store_true')
    ap.add_argument('--probes')
    ap.add_argument('--dis')
    ap.add_argument('--from', dest='frm', type=lambda x: int(x, 0), default=0)
    ap.add_argument('--to', type=lambda x: int(x, 0), default=None)
    ap.add_argument('--emit-probes')
    ap.add_argument('--emit-probes34', help='R34: the probe table of r34-vce-opcodes.c')
    ap.add_argument('--prog', default=DEC_PROG)
    ap.add_argument('--coverage', help='R33: list every unnamed word with the traces that executed it; '
                    'labels per frame, e.g. 0=I,1=P')
    ap.add_argument('--bulk', default='r30_trace', help='BULK record holding the traces (R33: r33_trace)')
    ap.add_argument('--r36', help='R36: the stepped firmware decode (BULK r36_light, r36_trace) of LOG')
    ap.add_argument('--r37', help='R37: the stepped firmware decodes of each feature stream (BULK r37_<tag>_light)')
    ap.add_argument('--ref', default='../ladder/results/R30-20261123-203059.log',
                    help='R36: the R30 log whose r30_trace holds our own decode of frames 0 and 1 slice 0')
    a = ap.parse_args()
    a.prog_name = os.path.basename(a.prog).rsplit('.', 1)[0]
    if a.emit_probes:
        emit_probes(a.emit_probes)
        return 0
    if a.emit_probes34:
        emit_probes34(a.emit_probes34)
        return 0
    if a.probes:
        if any(l.startswith('NOTE R34 probes') for l in open(a.probes, errors='replace')):
            return probes34_report(a)
        return probes_report(a)
    prog = open(a.dis or a.prog, 'rb').read()
    pw = struct.unpack('<%dI' % (len(prog) // 4), prog)
    if a.dis:
        rng = range(a.frm // 4, (a.to or len(prog)) // 4)
        for i in rng:
            print(f"{4 * i:04x}: {pw[i]:08x}  {dis(pw[i], 4 * i)[0]}")
        un = [i for i in rng if not dis(pw[i], 4 * i)[1]]
        n34 = sum(r34_new(pw[i]) for i in rng)
        print(f"words: {len(rng)}; words the disassembler cannot name: {len(un)}; words named by R34's ops: {n34}")
        return 0
    if a.trace:
        return trace_report(a, pw, len(prog))
    if a.r36:
        return r36_report(a, pw, len(prog))
    if a.r37:
        return r37_report(a, pw, len(prog))
    return 0


if __name__ == '__main__':
    sys.exit(main())
