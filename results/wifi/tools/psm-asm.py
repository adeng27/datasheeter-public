#!/usr/bin/env python3
# Our own assembler for the D11 PSM (the 802.11 MAC core's microcode engine), D11 rev 39 ("arch 15").
# Written from the facts, not from the b43/nexmon assembler (downloaded tools are never run here):
#
#   wd11.psm.insn_format     51-bit instruction: opcode bits 50:39, operand A 38:26, B 25:13, C 12:0
#   wd11.psm.operand_classes 13-bit operands: 0x0000-0x0FFF SHM word [addr]; 0x1800|imm11 sign-extended
#                            immediate; 0x1780|n GPR rn; 0x1000|n SPR sprN (n < 0x400)
#   wd11.psm.opcodes         ALU 0x1C0 add (+2 sets carry, +1 uses carry), 0x1D0 sub, 0x160 or, 0x140 and,
#                            0x170 xor, 0x150 nand, 0x110 sl, 0x120 sr; 0x3MS orx, 0x4MS jzx, 0x5MS jnzx,
#                            0x6CC jnext, 0x7CC jext, 0x0D0 je (0x0D1 jne); operand order A, B, dest/target C
#   wd11.psm.cond_*          external condition codes (DF_WD11_PSM_COND_* from include/gen/device-facts.h)
#   wd11.psm.ucm_write       ucode memory takes each instruction as two 32-bit words, low 32 bits first
#
# Source syntax (one statement per line, ';' or '//' starts a comment):
#   .equ NAME value          a constant; every .equ is also exported to the header as PSM_<PROG>_<NAME>
#   .include "file"          .equ lines from another file (relative to this one; .equ only, not nested)
#   label:
#   mov   A, D               D = A           (A immediate up to 16 bits, or a register / SHM operand)
#   add/add./addc/addc./sub/sub./subc/subc./or/and/xor/nand/sl/sr  A, B, D
#   orx   M, S, A, B, D      D = ((A << S) & mask) | (B & ~mask), mask = ((2 << M) - 1) << S
#   jzx/jnzx M, S, A, B, L   jump if ((A >> S) & ((2 << M) - 1)) is zero / non-zero   (B = 0 here)
#   jext/jnext COND, L       jump if the external condition is true / false
#   je/jne A, B, L           jump if A == B / A != B
#   operands: [0x20] (SHM 16-bit word address), r0-r63, spr000-spr3FF, numbers, .equ names, DF_* names
#
# No-transmit fence (R12 build check): an SPR may be a destination only if it is on ALLOWED_DST below
# (receive engine block, MAC_IRQ, Ext-IHR, PHY header, PSM offset/scratch registers).  Any other SPR as a
# destination (TXE, templates, IFS backoff, BRC, TSF, MAC_CMD, ...) is an assembly error.  SHM words and GPRs
# are always allowed.
#
# usage: psm-asm.py <src.psm> <device-facts.h> <out.h> <listing.lst>
import re, sys

src, facts_h, out_h, out_lst = sys.argv[1:5]
prog = re.sub(r'[^A-Za-z0-9]', '_', src.rsplit('/', 1)[-1].rsplit('.', 1)[0]).upper()

# SPR numbers (wd11.psm.spr_core_offset: sprN is core offset 0x400 + 2N); names from b43-spr-inc-nexmon.
ALLOWED_DST = {}
for n in range(0x000, 0x040):
    ALLOWED_DST[n] = 'receive engine / receive match block (SPR_RXE_*, SPR_RCM_*, Ext-IHR 0x18/0x19)'
ALLOWED_DST[0x042] = 'SPR_MAC_IRQLO'
ALLOWED_DST[0x043] = 'SPR_MAC_IRQHI'
ALLOWED_DST[0x046] = 'SPR_PSM_0x0c'
ALLOWED_DST[0x049] = 'SPR_PHY_HDR_Parameter'
for n in range(0x060, 0x066):
    ALLOWED_DST[n] = 'SPR_BASE0-5 (PSM offset registers)'
ALLOWED_DST[0x067] = 'SPR_PSM_0x4e'
for n in range(0x06D, 0x080):
    ALLOWED_DST[n] = 'SPR_PSM_0x5a-0x7e (PSM scratch)'

ALU = {'add': 0x1C0, 'add.': 0x1C2, 'addc': 0x1C1, 'addc.': 0x1C3, 'sub': 0x1D0, 'sub.': 0x1D2,
       'subc': 0x1D1, 'subc.': 0x1D3, 'or': 0x160, 'and': 0x140, 'xor': 0x170, 'nand': 0x150,
       'sl': 0x110, 'sr': 0x120}
CJMP = {'je': 0x0D0, 'jne': 0x0D1}

def die(ln, msg):
    sys.stderr.write('%s:%d: error: %s\n' % (src, ln, msg))
    sys.exit(1)

# DF_* constants from the generated fact header
facts = {}
for line in open(facts_h):
    m = re.match(r'#define\s+(DF_\w+)\s+(0x[0-9A-Fa-f]+|\d+)\s*$', line)
    if m:
        facts[m.group(1)] = int(m.group(2), 0)

equ = {}
def num(tok, ln):
    tok = tok.strip()
    if tok in equ: return equ[tok]
    if tok in facts: return facts[tok]
    try: return int(tok, 0)
    except ValueError: die(ln, 'not a number or known name: %r' % tok)

def imm11(v, ln):
    if v & 0xFFFF != v and not (-1024 <= v < 0): die(ln, 'immediate %r out of range' % v)
    if v >= 0x10000 - 1024: v -= 0x10000            # 0xFC00-0xFFFF are sign-extended small negatives
    if not -1024 <= v <= 1023: return None
    return 0x1800 | (v & 0x7FF)

def operand(tok, ln, dest=False):
    t = tok.strip()
    m = re.fullmatch(r'\[(.+)\]', t)
    if m:
        a = num(m.group(1), ln)
        if not 0 <= a <= 0xFFF: die(ln, 'SHM word address %#x outside 0x000-0xFFF' % a)
        return a
    m = re.fullmatch(r'r(\d+)', t)
    if m:
        n = int(m.group(1))
        if n > 63: die(ln, 'GPR r%d > r63' % n)
        return 0x1780 | n
    m = re.fullmatch(r'spr([0-9A-Fa-f]{3})', t)
    if m:
        n = int(m.group(1), 16)
        if n >= 0x400: die(ln, 'SPR number %#x >= 0x400' % n)
        if dest and n not in ALLOWED_DST:
            die(ln, 'spr%03X is not on the destination allow-list (no-transmit fence)' % n)
        return 0x1000 | n
    if dest: die(ln, 'destination must be [shm], rN or sprNNN, not %r' % t)
    o = imm11(num(t, ln), ln)
    if o is None: die(ln, 'immediate %r does not fit 11 bits signed (use mov for 16-bit values)' % t)
    return o

def enc(op, a, b, c):
    assert 0 <= op < 0x1000 and 0 <= a < 0x2000 and 0 <= b < 0x2000 and 0 <= c < 0x2000
    return (op << 39) | (a << 26) | (b << 13) | c

# pass 1: labels and .equ (.include "file" pulls in .equ lines only, path relative to the source's directory: R15 keeps
# the vendor-ucode receive-engine values in code/vendor-data/ this way)
import os
def source_lines(path, depth=0):
    for ln, raw in enumerate(open(path), 1):
        s = re.split(r';|//', raw, maxsplit=1)[0].strip()
        m = re.match(r'\.include\s+"([^"]+)"$', s)
        if m:
            inc = os.path.join(os.path.dirname(path), m.group(1))
            if depth: die(ln, 'nested .include')
            for iln, iraw in source_lines(inc, depth + 1):
                t = re.split(r';|//', iraw, maxsplit=1)[0].strip()
                if t and not t.startswith('.equ'):
                    sys.stderr.write('%s:%d: error: an included file may hold only .equ lines\n' % (inc, iln))
                    sys.exit(1)
                yield iln, iraw
            continue
        yield ln, raw
lines = []
for ln, raw in source_lines(src):
    s = re.split(r';|//', raw, maxsplit=1)[0].strip()
    if not s: continue
    while True:
        m = re.match(r'([A-Za-z_]\w*):\s*(.*)$', s)
        if not m: break
        lines.append((ln, 'label', m.group(1)))
        s = m.group(2).strip()
    if not s: continue
    if s.startswith('.equ'):
        p = s.split(None, 2)
        if len(p) != 3: die(ln, '.equ NAME value')
        equ[p[1]] = num(p[2], ln)
        continue
    lines.append((ln, 'insn', s))

labels, pc = {}, 0
for ln, kind, s in lines:
    if kind == 'label':
        if s in labels: die(ln, 'label %s defined twice' % s)
        labels[s] = pc
    else:
        pc += 1

def target(tok, ln):
    t = tok.strip()
    if t in labels: return labels[t]
    v = num(t, ln)
    if not 0 <= v < 0x2000: die(ln, 'jump target %#x out of range' % v)
    return v

# pass 2: encode
code, lst = [], []
for ln, kind, s in lines:
    if kind == 'label':
        lst.append('            %s:' % s)
        continue
    p = s.split(None, 1)
    mn = p[0].lower()
    ops = [x.strip() for x in p[1].split(',')] if len(p) > 1 else []
    def need(n):
        if len(ops) != n: die(ln, '%s takes %d operands' % (mn, n))
    if mn == 'mov':
        need(2)
        d = operand(ops[1], ln, dest=True)
        t = ops[0]
        if re.fullmatch(r'\[.+\]|r\d+|spr[0-9A-Fa-f]{3}', t):
            w = enc(ALU['or'], operand(t, ln), 0x1800, d)            # D = A | 0
        else:
            v = num(t, ln) & 0xFFFF
            # every immediate mov as orx 7,8: (hi << 8) | lo, the form the rev-39 vendor ucode uses throughout
            # (psm-vendor-ucode-notes listing), so the encoding is one this core is known to execute
            w = enc(0x300 | (7 << 4) | 8, 0x1800 | (v >> 8), 0x1800 | (v & 0xFF), d)
    elif mn in ALU:
        need(3)
        w = enc(ALU[mn], operand(ops[0], ln), operand(ops[1], ln), operand(ops[2], ln, dest=True))
    elif mn == 'orx':
        need(5)
        M, S = num(ops[0], ln), num(ops[1], ln)
        if not (0 <= M <= 15 and 0 <= S <= 15): die(ln, 'orx mask/shift 0-15')
        w = enc(0x300 | (M << 4) | S, operand(ops[2], ln), operand(ops[3], ln), operand(ops[4], ln, dest=True))
    elif mn in ('jzx', 'jnzx'):
        need(5)
        M, S = num(ops[0], ln), num(ops[1], ln)
        if not (0 <= M <= 15 and 0 <= S <= 15): die(ln, '%s mask/shift 0-15' % mn)
        base = 0x400 if mn == 'jzx' else 0x500
        w = enc(base | (M << 4) | S, operand(ops[2], ln), operand(ops[3], ln), target(ops[4], ln))
    elif mn in ('jext', 'jnext'):
        need(2)
        cnd = num(ops[0], ln)
        if not 0 <= cnd <= 0xFF: die(ln, 'condition code %#x > 0xFF' % cnd)
        base = 0x700 if mn == 'jext' else 0x600
        w = enc(base | cnd, 0x1780, 0x1780, target(ops[1], ln))      # A, B unused: r0
    elif mn in CJMP:
        need(3)
        w = enc(CJMP[mn], operand(ops[0], ln), operand(ops[1], ln), target(ops[2], ln))
    else:
        die(ln, 'unknown mnemonic %r' % mn)
    assert w >> 51 == 0
    lst.append('%04X  %013X  %s' % (len(code), w, s))
    code.append(w)

if not code: die(0, 'empty program')

# independent decode of what we emitted (field split per wd11.psm.insn_format), for the listing
def dec_opd(o):
    if not o & 0x1000: return '[0x%X]' % o
    if o & 0x1800 == 0x1800:
        v = o & 0x7FF
        return '0x%X' % (v | 0xF800 if v & 0x400 else v)
    if o & 0x1F80 == 0x1780: return 'r%d' % (o & 0x7F)
    if o & 0x1C00 == 0x1000: return 'spr%03X' % (o & 0x3FF)
    return 'ind(0x%X)' % o
dec = []
for i, w in enumerate(code):
    op, a, b, c = (w >> 39) & 0xFFF, (w >> 26) & 0x1FFF, (w >> 13) & 0x1FFF, w & 0x1FFF
    dec.append('%04X  op %03X  A %-8s B %-8s C %s' % (i, op, dec_opd(a), dec_opd(b),
               ('L%04X' % c) if op & 0xF00 in (0x400, 0x500, 0x600, 0x700) or op in CJMP.values() else dec_opd(c)))

words = []
for w in code:
    words += [w & 0xFFFFFFFF, w >> 32]

h = []
h.append('// generated by device/code/psm-asm.py from %s: our own D11 PSM program. Do not edit.' % src)
h.append('#ifndef __PSM_%s_H__' % prog)
h.append('#define __PSM_%s_H__' % prog)
h.append('#define PSM_%s_NINSN %d' % (prog, len(code)))
h.append('#define PSM_%s_NWORDS %d' % (prog, len(words)))
for k, v in equ.items():
    h.append('#define PSM_%s_%s 0x%X' % (prog, k.upper(), v))
for k, v in labels.items():
    h.append('#define PSM_%s_PC_%s 0x%X' % (prog, k.upper(), v))
h.append('// ucode memory words in load order (wd11.psm.ucm_write): low 32 bits of each instruction, then high bits')
h.append('static const unsigned psm_%s_words[%d] = {' % (prog.lower(), len(words)))
for i in range(0, len(words), 6):
    h.append('    ' + ', '.join('0x%08X' % x for x in words[i:i + 6]) + ',')
h.append('};')
h.append('#endif')
open(out_h, 'w').write('\n'.join(h) + '\n')
open(out_lst, 'w').write('\n'.join(lst) + '\n\n; decode check\n' + '\n'.join(dec) + '\n')
spr_dst = sorted({(w & 0x1FFF) & 0x3FF for w in code if (w & 0x1C00) == 0x1000 and (w >> 39) & 0xF00 not in (0x400, 0x500, 0x600, 0x700)
                  and (w >> 39) & 0xFFF not in CJMP.values()})
print('psm-asm: %s: %d instructions, %d ucode words; SPR destinations %s (all on the allow-list)'
      % (src, len(code), len(words), ' '.join('spr%03X' % n for n in spr_dst) or 'none'))
