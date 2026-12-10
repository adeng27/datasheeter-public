#!/usr/bin/env python3
"""VCE assembler (R31): our own VCE programs from code/vce/src/*.vasm.

usage: vce-as.py SRC.vasm OUT.bin OUT-data.bin OUT.h [--list OUT.lst] [--no-pad] [--pad-io N] [--name NAME]

--pad-io N  (experiments) N nops after every stio, to space the codec writes out
--name NAME the name the header's symbols are made from (default: the source file's)
-D NAME     (experiments) define NAME for '.if NAME' / '.ifn NAME' ... '.endif' blocks

The instruction encoding is the one docs/vce-isa.md records (R29/R30 probes and the
dec-prog trace model check; X-R31TRACE for the store sources):
    31:24 op (bits 1:0 = predicate)   23:18 d   17:12 a   11:0 b
Prints the program's and the data image's size and CRC-32 (zlib).

Source syntax (one instruction per line, ';' comments):
    .equ NAME value            a constant for #NAME / [NAME] / addresses
    .const NAME value          a data word in our data image (pool from .pool), used as [NAME]
    .pool ADDR                 where the data image's words start (ALU memory operands reach
                               every word below 0x2000, R34)
    label:
    op[.t|.f] operands         .t runs only with the flag set, .f only with it clear
Operands: rN (r0..r62), z (r63, reads 0), #imm (0..0x7FF), [addr] (ALU / compare: the data word
at addr, bit 11 form, any word below 0x2000), [ra + addr] / [addr] (ld, st, ldio, stio: address form).
Instructions:
    nop; halt; signal #k; event #k
    pad N                             at least N words of delay (nops, or a loop on r37); p changes
    mov rd, ra | #imm | [m]           (op e8: d = a | b)
    shl asr shr add sub and or xor rd, ra, #imm | [m]   (80 88 90 b0 b4 c4 d0 d4)
    setp ra                           p = ra (or z, ra, #0)
    andp rd, ra / orp rd, ra          d = a & p / a | p (op 04, b = 0x620 / 0x680)
    addp rd, ra / subp rd, ra         d = a + p / a - p (op 04, b = 0x580 / 0x5A0; R34)
    dmarda ra; dmard ra               SDRAM read address = r[a]; copy r[a-1] bytes to data r[a] (40 / 48, d = 1)
    fl #k, rd, ra                     flag from a unit condition (op 04 sub 0x1e)
    ld rd, [..]; ldio rd, [..]        (28, 2c) the loaded register is not ready for the next word;
                                      refused (R39 hardware): p, or (after ld) a memory operand, in
                                      the next word, an ldio or (R40) stio right after an st, and
                                      (R40, precaution) a memory operand right after an st.  ldio/stio
                                      codec addresses take the firmware's b forms (see addr())
    st p|#k, [..]; stio p|#k, [..]    (38, 3c) p = the previous result, #k = 0..15
    cmp.C ra, #imm|[m]; tst.C ra, #imm|[m]   C = eq ne gt hi lt lo ge hs le ls (f0, f4)
    b label; bl label, rL; br ra      (70) one delay slot; bl writes PC + 8 to rL
"""
import re
import sys
import zlib

OPS_ALU = {'shl': 0x80, 'asr': 0x88, 'shr': 0x90, 'add': 0xb0, 'sub': 0xb4, 'and': 0xc4, 'or': 0xd0,
           'xor': 0xd4}
COND = {'eq': 0, 'ne': 2, 'gt': 4, 'hi': 5, 'lt': 6, 'lo': 7, 'ge': 8, 'hs': 9, 'le': 10, 'ls': 11}
Z = 63


def unrot(addr):
    if addr & 3 or not 0 <= addr < 0x2000:
        raise ValueError(f'address {addr:#x} not a word address below 0x2000')
    return (addr & 0x7FC) | ((addr >> 11) & 3)


class Asm:
    def __init__(self):
        self.equ, self.labels, self.consts = {}, {}, {}
        self.pool = None
        self.nopad = False
        self.padio = 0
        self.defs = set()
        self.lines = []            # (lineno, pc, mnemonic, pred, args, text)
        self.errors = []

    def val(self, s, ln):
        s = s.strip()
        if s in self.equ:
            return self.equ[s]
        if s in self.labels:
            return self.labels[s]
        try:
            return int(s, 0)
        except ValueError:
            self.errors.append(f'line {ln}: unknown value {s!r}')
            return 0

    def reg(self, s, ln):
        s = s.strip()
        if s == 'z':
            return Z
        m = re.fullmatch(r'r(\d+)', s)
        if not m or int(m.group(1)) > 62:
            self.errors.append(f'line {ln}: bad register {s!r}')
            return Z
        return int(m.group(1))

    def bop(self, s, ln):
        """the b field of an ALU / compare operand"""
        s = s.strip()
        if s.startswith('#'):
            v = self.val(s[1:], ln)
            if not 0 <= v <= 0x7FF:
                self.errors.append(f'line {ln}: immediate {v:#x} out of 0..0x7ff')
            return v & 0x7FF
        if s.startswith('['):
            name = s[1:-1].strip()
            a = self.consts[name][0] if name in self.consts else self.val(name, ln)
            # R34: b bits 1:0 are address bits 12:11 (memop(b) = (b & 0x7FC) | (b & 3) << 11),
            # so an ALU / compare operand reaches every data word (R34 probes 28, 128-130)
            if a & 3 or not 0 <= a < 0x2000:
                self.errors.append(f'line {ln}: memory operand {a:#x} not a word below 0x2000')
            return 0x800 | (a & 0x7FC) | ((a >> 11) & 3)
        self.errors.append(f'line {ln}: bad operand {s!r}')
        return 0

    def addr(self, s, ln, io=False):
        """[ra + addr] or [addr] -> (a, b)"""
        s = s.strip()
        if not (s.startswith('[') and s.endswith(']')):
            self.errors.append(f'line {ln}: bad address {s!r}')
            return Z, 0
        inner = s[1:-1]
        if '+' in inner:
            r, o = inner.split('+', 1)
            return self.reg(r, ln), unrot(self.val(o, ln))
        v = self.val(inner, ln)
        if io and 0x800 <= v < 0x1800 and not v & 3:
            # codec registers are named as vce-dis.py names them ((b & 0xFFC) + (b & 3) << 11),
            # but the hardware tells apart b values with the same such sum, so each range is
            # encoded exactly as the firmware's programs encode it (R39):
            #   +0x1000..+0x17FC  b = addr - 0x800 | 1 (enc-a-prog: ldio [0x100C] = b 0x80D at +0x6E4;
            #                     b 0x00E never got +0x100C bit 8, R39-20261124-141837/-155527)
            #   +0xC00..+0xCFC    b = addr & 0x7FC | 1 (dec-prog: [0xC10] = b 0x411; enc-a-prog 0xC80 = 0x481)
            #   +0xF00..+0xFFC    b = addr (enc-a-prog: ldio [0xF5C] = b 0xF5C at +0x220; b 0x75D read
            #                     0x68323634 instead, X-R39STEP-20261124-160758)
            if v >= 0x1000:
                return Z, (v - 0x800) | 1
            if 0xC00 <= v < 0xD00:
                return Z, (v & 0x7FC) | 1
            if v >= 0xF00:
                return Z, v
            self.errors.append(f'line {ln}: no firmware example of how codec address {v:#x} is encoded')
            return Z, 0
        return Z, unrot(v)

    def parse(self, text):
        pc = 0
        cond = []                  # .if / .ifn / .endif: True = lines kept
        for ln, raw in enumerate(text.splitlines(), 1):
            line = raw.split(';', 1)[0].strip()
            if not line:
                continue
            f0 = line.split()
            if f0[0] in ('.if', '.ifn'):
                cond.append((f0[1] in self.defs) == (f0[0] == '.if'))
                continue
            if f0[0] == '.endif':
                cond.pop()
                continue
            if not all(cond):
                continue
            m = re.match(r'([A-Za-z_]\w*):\s*(.*)', line)
            if m:
                if m.group(1) in self.labels:
                    self.errors.append(f'line {ln}: label {m.group(1)} twice')
                self.labels[m.group(1)] = pc
                line = m.group(2).strip()
                if not line:
                    continue
            f = line.split(None, 1)
            mn, args = f[0], (f[1] if len(f) > 1 else '')
            if mn == '.equ':
                n, v = args.split(None, 1)
                self.equ[n] = self.val(v, ln)
                continue
            if mn == '.pool':
                self.pool = self.val(args, ln)
                continue
            if mn == '.const':
                n, v = args.split(None, 1)
                if self.pool is None:
                    self.errors.append(f'line {ln}: .const before .pool')
                    continue
                self.consts[n] = (self.pool + 4 * len(self.consts), self.val(v, ln) & 0xFFFFFFFF)
                continue
            if mn == 'pad':
                # pad N: at least N words of delay; p and r37 are overwritten (nops, or a loop)
                n = 0 if self.nopad else self.val(args, ln)
                if n <= 6:
                    for _ in range(n):
                        self.lines.append((ln, pc, 'nop', [], raw.strip()))
                        pc += 4
                else:
                    k = (n - 1 + 3) // 4
                    lab = f'_pad{ln}'
                    self.lines.append((ln, pc, 'mov', ['r37', f'#{k}'], raw.strip()))
                    self.labels[lab] = pc + 4
                    for mn2, ar2 in (('sub', ['r37', 'r37', '#1']), ('cmp.ne', ['r37', '#0']),
                                     ('b.t', [lab]), ('nop', [])):
                        pc += 4
                        self.lines.append((ln, pc, mn2, ar2, raw.strip()))
                    pc += 4
                continue
            parts = [a.strip() for a in re.split(r',(?![^\[]*\])', args)] if args else []
            self.lines.append((ln, pc, mn, parts, raw.strip()))
            pc += 4
            if self.padio and mn.split('.')[0] == 'stio':
                for _ in range(self.padio):
                    self.lines.append((ln, pc, 'nop', [], '(pad-io)'))
                    pc += 4

    def enc(self, ln, pc, mn, ar):
        base, *sfx = mn.split('.')
        pred = 0
        cond = None
        for s in sfx:
            if s == 't':
                pred = 3
            elif s == 'f':
                pred = 2
            elif s in COND:
                cond = COND[s]
            else:
                self.errors.append(f'line {ln}: bad suffix .{s}')
        W = lambda op, d, a, b: ((op | pred) << 24) | (d << 18) | (a << 12) | b
        if base == 'nop':
            return 0xE8FFF000
        if base == 'halt':
            return W(0x00, Z, Z, 0)
        if base in ('signal', 'event'):
            return W(0x08 if base == 'signal' else 0x0c, Z, Z, self.val(ar[0].lstrip('#'), ln))
        if base == 'mov':
            d = self.reg(ar[0], ln)
            if ar[1].startswith(('#', '[')):
                return W(0xe8, d, Z, self.bop(ar[1], ln))
            return W(0xe8, d, self.reg(ar[1], ln), 0)
        if base == 'setp':
            return W(0xe8, Z, self.reg(ar[0], ln), 0)
        if base in OPS_ALU:
            return W(OPS_ALU[base], self.reg(ar[0], ln), self.reg(ar[1], ln), self.bop(ar[2], ln))
        if base in ('addp', 'subp'):
            # op 04 sub 22: d = a + p / a - p (b = 0x580 / 0x5A0, b & 7 = 0: q = p; R34 probes 42-51)
            return W(0x04, self.reg(ar[0], ln), self.reg(ar[1], ln), 0x580 if base == 'addp' else 0x5A0)
        if base in ('dmarda', 'dmard'):
            # R34: 40 latches r[a] as the SDRAM read address; 48 (d = 1) copies r[a - 1] bytes from
            # it to data memory r[a] (the programs' idiom, enc-a-prog +0x17C / +0x188)
            return W(0x40 if base == 'dmarda' else 0x48, 1, self.reg(ar[0], ln), 0)
        if base in ('andp', 'orp'):
            # the whole b field names the operation: and.p is b = 0x620 (dec-prog +0x1158), or.p
            # b = 0x680 (+0x12F0); b = 0x600 is something else (X-R31OWNTRACE: r13 = ~p)
            return W(0x04, self.reg(ar[0], ln), self.reg(ar[1], ln), 0x620 if base == 'andp' else 0x680)
        if base == 'fl':
            return W(0x04, self.reg(ar[1], ln), self.reg(ar[2], ln), (0x1e << 6) | self.val(ar[0].lstrip('#'), ln))
        if base in ('ld', 'ldio'):
            a, b = self.addr(ar[1], ln, io=base == 'ldio')
            return W(0x28 if base == 'ld' else 0x2c, self.reg(ar[0], ln), a, b)
        if base in ('st', 'stio'):
            src = ar[0]
            d = 0 if src == 'p' else 16 + self.val(src.lstrip('#'), ln)
            if not (src == 'p' or (src.startswith('#') and 16 <= d <= 31)):
                self.errors.append(f'line {ln}: store source must be p or #0..#15')
            a, b = self.addr(ar[1], ln, io=base == 'stio')
            return W(0x38 if base == 'st' else 0x3c, d, a, b)
        if base in ('cmp', 'tst'):
            if cond is None:
                self.errors.append(f'line {ln}: compare without a condition')
                cond = 0
            return W(0xf0 if base == 'cmp' else 0xf4, cond, self.reg(ar[0], ln), self.bop(ar[1], ln))
        if base == 'b':
            return W(0x70, Z, Z, unrot(self.val(ar[0], ln)))
        if base == 'bl':
            return W(0x70, self.reg(ar[1], ln), Z, unrot(self.val(ar[0], ln)))
        if base == 'br':
            return W(0x70, Z, self.reg(ar[0], ln), 0)
        self.errors.append(f'line {ln}: unknown instruction {mn!r}')
        return 0

    def assemble(self):
        words = []
        for ln, pc, mn, ar, raw in self.lines:
            words.append(self.enc(ln, pc, mn, ar))
        # checks: a branch in a delay slot; a loaded register read by the next word
        for i, (ln, pc, mn, ar, raw) in enumerate(self.lines[:-1]):
            nmn, nar = self.lines[i + 1][2], self.lines[i + 1][3]
            if mn.split('.')[0] in ('b', 'bl', 'br') and nmn.split('.')[0] in ('b', 'bl', 'br'):
                self.errors.append(f'line {ln}: branch in the delay slot of a branch')
            if mn.split('.')[0] in ('ld', 'ldio') and ar[0] != 'z':
                r = ar[0]
                srcs = []
                nb = nmn.split('.')[0]
                if nb in OPS_ALU or nb in ('andp', 'orp', 'addp', 'subp', 'cmp', 'tst', 'setp'):
                    srcs = nar[1:2] if nb not in ('cmp', 'tst', 'setp') else nar[0:1]
                elif nb == 'mov' and not nar[1].startswith(('#', '[')):
                    srcs = nar[1:2]
                elif nb in ('ld', 'ldio', 'st', 'stio'):
                    srcs = re.findall(r'r\d+', nar[1])
                elif nb == 'fl':
                    srcs = nar[1:3]
                elif nb == 'br':
                    srcs = nar[0:1]
                if r in srcs:
                    self.errors.append(f'line {self.lines[i + 1][0]}: {r} read in the word after its load')
            if mn.split('.')[0] == 'ld' and nmn.split('.')[0] in tuple(OPS_ALU) + ('mov', 'cmp', 'tst') and \
                    nar and nar[-1].startswith('['):
                # a memory operand in the word after a data-memory load reads the load's word
                # instead (X-R39STEP-20261124-160509: 'ld r34, [r39 + A_TYPE]; and r16, r16,
                # [C_NM43]' ANDed r16 with the type word); enc-a-prog and dec-prog never do it
                self.errors.append(f'line {self.lines[i + 1][0]}: memory operand in the word after a load')
            if mn.split('.')[0] in ('ld', 'ldio') and (nmn.split('.')[0] in ('andp', 'orp', 'addp', 'subp') or
                                                       (nar and nar[0] == 'p')):
                # p in the word after a load: our R39 program's 'ldio r55, [0xF5C]; stio p, [0x104]'
                # and 'ld r55, [r43 + A_13FC]; stio p, [0x734]' wrote other values on hardware
                # (the streams only matched enc-a-prog's with 'nop; setp r55' between, R39-20261124-162213);
                # enc-a-prog always puts a word between and stores s1
                self.errors.append(f'line {self.lines[i + 1][0]}: p used in the word after a load')
            if mn.split('.')[0] == 'st' and nmn.split('.')[0] in ('ldio', 'stio'):
                # an ldio right after a data-memory store never wrote its register
                # (X-R39STEP-20261124-161126: 'st p, [r43 + A_1110]; ldio r55, [0x1114]' left r55
                # alone); a stio right after one: our R40 program's 'st p, [S_SKIP]; stio #1,
                # [0x12A0]' (the skip) hung the codec at the 5th skipped MB although every codec
                # write agreed with the model (R40-20261124-171732), and with the branch word
                # between them the six frames are bit-identical to enc-a-prog's
                # (R40-20261124-173038); enc-a-prog never does either
                self.errors.append(f'line {self.lines[i + 1][0]}: {nmn.split(".")[0]} in the word after a store')
            if mn.split('.')[0] == 'st' and nmn.split('.')[0] in tuple(OPS_ALU) + ('mov', 'cmp', 'tst') and \
                    nar and nar[-1].startswith('['):
                # (R40) a memory operand in the word after a data-memory store: not seen to fail (a nop
                # added between 'st #0, [S_SKIP]; mov z, [C_80001]' changed nothing,
                # X-R40EA-20261124-164903), refused as a precaution because enc-a-prog always puts a
                # word between (+0x1028 'st #0, [0x128]; nop; or r48, z, [0xacc]')
                self.errors.append(f'line {self.lines[i + 1][0]}: memory operand in the word after a store')
        return words


def main():
    a = sys.argv[1:]
    lst = None
    nopad = '--no-pad' in a           # experiments: every 'pad' assembles to nothing
    if nopad:
        a.remove('--no-pad')
    padio, name, defs = 0, None, set()
    while '-D' in a:
        i = a.index('-D')
        defs.add(a[i + 1])
        del a[i:i + 2]
    if '--pad-io' in a:
        i = a.index('--pad-io')
        padio = int(a[i + 1], 0)
        del a[i:i + 2]
    if '--name' in a:
        i = a.index('--name')
        name = a[i + 1]
        del a[i:i + 2]
    if '--list' in a:
        i = a.index('--list')
        lst = a[i + 1]
        del a[i:i + 2]
    src, out_bin, out_data, out_h = a
    name = name or src.rsplit('/', 1)[-1].rsplit('.', 1)[0]
    A = Asm()
    A.nopad = nopad
    A.padio = padio
    A.defs = defs
    A.parse(open(src).read())
    words = A.assemble()
    if A.errors:
        for e in A.errors:
            print(f'{src}: {e}', file=sys.stderr)
        return 1
    prog = b''.join(w.to_bytes(4, 'little') for w in words)
    data = b''.join(v.to_bytes(4, 'little') for _, (o, v) in sorted(A.consts.items(), key=lambda x: x[1][0]))
    open(out_bin, 'wb').write(prog)
    open(out_data, 'wb').write(data)
    pc_crc, d_crc = zlib.crc32(prog), zlib.crc32(data)
    cname = name.replace('-', '_')
    with open(out_h, 'w') as f:
        f.write(f'// generated by tools/vce-as.py from vce/src/{name}.vasm: our own VCE program\n')
        f.write('// (assembled in the make; nothing taken from start.elf)\n#pragma once\n#include <stdint.h>\n')
        f.write(f'#define VCEOWN_{cname.upper()}_PROG_LEN {len(prog)}u\n')
        f.write(f'#define VCEOWN_{cname.upper()}_PROG_CRC32 0x{pc_crc:08X}u\n')
        f.write(f'#define VCEOWN_{cname.upper()}_DATA_OFF 0x{A.pool or 0:X}u\n')
        f.write(f'#define VCEOWN_{cname.upper()}_DATA_LEN {len(data)}u\n')
        f.write(f'#define VCEOWN_{cname.upper()}_DATA_CRC32 0x{d_crc:08X}u\n')
        for k, v in sorted(A.equ.items()):
            if k.startswith('P_') or k.startswith('S_') or k == 'ENTRY':
                f.write(f'#define VCEOWN_{cname.upper()}_{k} 0x{v:X}u\n')
        for k, v in sorted(A.labels.items()):
            if k.upper() == k:
                f.write(f'#define VCEOWN_{cname.upper()}_L_{k} 0x{v:X}u\n')
        f.write(f'static const uint32_t vceown_{cname}_prog[{len(words)}] __attribute__((aligned(32))) = {{\n')
        for i in range(0, len(words), 6):
            f.write('    ' + ', '.join(f'0x{w:08x}' for w in words[i:i + 6]) + ',\n')
        f.write('};\n')
        dw = [v for _, (o, v) in sorted(A.consts.items(), key=lambda x: x[1][0])]
        f.write(f'static const uint32_t vceown_{cname}_data[{max(1, len(dw))}] __attribute__((aligned(32))) = {{\n')
        for i in range(0, len(dw), 6):
            f.write('    ' + ', '.join(f'0x{w:08x}' for w in dw[i:i + 6]) + ',\n')
        f.write('};\n')
    if lst:
        with open(lst, 'w') as f:
            for (ln, pc, mn, ar, raw), w in zip(A.lines, words):
                f.write(f'{pc:04x}: {w:08x}  {raw}\n')
            for n, (o, v) in sorted(A.consts.items(), key=lambda x: x[1][0]):
                f.write(f'data +{o:04x}: {v:08x}  {n}\n')
    print(f'vce-as: {name}: program {len(prog)} bytes ({len(words)} words) crc32 {pc_crc:08x}; '
          f'data {len(data)} bytes at +{A.pool or 0:#x} crc32 {d_crc:08x}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
