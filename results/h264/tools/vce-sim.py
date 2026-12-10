#!/usr/bin/env python3
"""VCE simulator with codec-read replay (R31).

usage: vce-sim.py --ref LOG [--slices 0,1,2,3] [--ours BIN] [--show-io]

--ref LOG   an X-R31TRACE / R30 log with BULK r30_trace (every stepped slice).  For each
            stepped slice, dec-prog (vce/dec-prog.bin) is run in the model of tools/vce-dis.py
            (exec1) with the real data memory (vce/dec-data.bin plus the slice's in-patch
            blocks, computed as r27-dec-seq.h slice_patch() does from the log's parse lines),
            the launch registers of the trace's first record, and every codec read (ldio), unit
            condition (fl) and unknown data word taken from the trace.  Every step's registers
            and flag are compared with the next trace record.  Result: per slice the sequence of
            codec writes (stio address, value) dec-prog made.
--ours BIN  then runs BIN (our own VCE program, entry 0) per slice with the same data memory,
            the same launch registers, and the codec reads / unit conditions replayed in order
            per codec address from the reference run, and compares its codec-write sequence and
            its stop (signal 7) with dec-prog's.  Data words outside dec-data, the patches and
            what the program stored read as 0xBAD0BAD0 (so a use of them shows).
--enc LOG   (R38) an R38 log with BULK r38_trace (enc-a-prog single-stepped through every frame)
            and BULK r38_dmem (per frame the VCE data memory before the first step and after the
            stop, and our 8-word reg10 area, the SDRAM the program's dma.rd reads).  For each frame
            enc-a-prog (vce/enc-a-prog.bin) is run in exec1's model from the trace's state at the
            entry with the before-image as data memory; codec reads (ldio) and unit conditions (fl)
            are taken from the trace, everything else is computed.  Every step's registers, flag
            and next PC are compared with the trace; the data memory at the stop is compared with
            the after-image.  Prints per frame the steps replayed, the steps that differ, the codec
            writes (stio) and DMA operations, and whether the data memory equals the after-image.
--enc LOG --ours BIN [--ours-entry PC]
            (R39) frame 0 (the IDR frame) with BIN in place of enc-a-prog: BIN runs from PC (default
            0) with the before-image as data memory, the trace's entry registers and flag, the codec
            reads replayed in order per codec address and the fl results in order, all from
            enc-a-prog's replay.  Prints whether BIN's codec-write and DMA-operation sequence equals
            enc-a-prog's (or the first entry where they differ) and the replayed reads it left
            unconsumed.  With BIN = vce/enc-a-prog.bin and --ours-entry 0xc it is a self-test of the
            comparison (prints SELF-TEST, no CHECK/FACT lines).
"""
import argparse
import importlib.util
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('vcedis', os.path.join(HERE, 'vce-dis.py'))
V = importlib.util.module_from_spec(spec)
spec.loader.exec_module(V)

M32 = 0xFFFFFFFF
UNK = 0xBAD0BAD0
ENTRY_DEC = 0x9A4          # vcfw.dec.vce.descriptor entry PC (R30)
ENTRY_ENC = 0xC            # vcfw.enc.vce_a.entry_pc (R33: first executed EX0)


def parse_slices(log):
    """slice parameters from the parse lines (r27-dec-seq.h dec_prepare)"""
    import re
    sl, mbi, wmb, hmb = [], None, None, None
    for l in open(log, errors='replace'):
        m = re.search(r'SPS profile \d+, (\d+)x(\d+) MBs', l)
        if m:
            wmb, hmb = int(m.group(1)), int(m.group(2))
        m = re.search(r'parse: slice (\d+): frame (\d+), NAL type (\d+) at stream byte (\d+), (\d+) bytes, first_mb '
                      r'(\d+), slice_type (\d+), frame_num \d+, QP (\d+), disable_dbf \d+, slice data at NAL bit (\d+)', l)
        if m:
            g = [int(x) for x in m.groups()]
            sl.append(dict(k=g[0], frame=g[1], nal_len=g[4], first_mb=g[5], st=g[6], qp=g[7], hdr=g[8]))
        m = re.search(r'MB info bus (0x[0-9a-f]+).*', l)
        if m and mbi is None:
            mbi = int(m.group(1), 16)
            tc = int(re.search(r'top context bus (0x[0-9a-f]+)', l).group(1), 16)
    return sl, mbi, tc, wmb, hmb


def patch_words(sl, j, mbi, tc, wmb, hmb):
    """r27-dec-seq.h slice_patch() for slice j of its frame (I and P)"""
    x = sl[j]
    nmb = wmb * hmb
    same = [s for s in sl if s['frame'] == x['frame']]
    i = same.index(x)
    end = same[i + 1]['first_mb'] if i + 1 < len(same) else nmb
    n = end - x['first_mb']
    p = x['st'] % 5 == 0
    fm = x['first_mb']
    p120 = [8 if p else 5, fm % wmb, fm // wmb, 0, 2 | (4 if fm // wmb else 0) | (8 if fm % wmb else 0),
            0, M32, 0, 0, 0]
    MBI_OFF, MBI_GAP = 0x148, 0xC8
    p148 = [7, n, nmb, 5 if p else 0, 3 if p else 0, 0x1E if p else 0x19, 0x200, 0, M32, 0x2222, 0xE, 0xE,
            0x1000, 0x1000, 0x722, x['qp'], x['nal_len'] * 8 - x['hdr'],
            mbi + MBI_OFF + MBI_GAP + fm * 0xA0, mbi + MBI_OFF + fm * 0xA0, 0x50, 0, 0, 0, M32 if p else 0,
            0, 0, 0x16B18 if p else 0x2B14, n // wmb - 1, 0 if p else M32, 0, 0, nmb, tc, 1]
    w = {}
    for k, v in enumerate(p120):
        w[0x120 + 4 * k] = v & M32
    for k, v in enumerate(p148):
        w[0x148 + 4 * k] = v & M32
    for o in range(0x1D4, 0x1D4 + 0x84, 4):
        w[o] = 0
    for o in range(0x258, 0x258 + 0x18C, 4):
        w[o] = 0
    return w


def own_params(sl, j, mbi, tc, wmb, hmb):
    """the parameter block of our program (vce/src/r31-dec.vasm P_*), as the R31 ARM code
    writes it: the same values dec-prog's in-patch blocks carry, in our layout"""
    w = patch_words(sl, j, mbi, tc, wmb, hmb)
    x = sl[j]
    fm = x['first_mb']
    return {0x600: fm % wmb, 0x604: fm // wmb, 0x608: wmb - 1, 0x60C: w[0x14C], 0x610: w[0x188],
            0x614: w[0x18C], 0x618: w[0x190], 0x61C: w[0x130], 0x620: wmb * hmb, 0x624: w[0x120]}


def base_dmem(data_bin, patch):
    d = open(data_bin, 'rb').read()
    mem = {4 * i: v for i, v in enumerate(struct.unpack('<%dI' % (len(d) // 4), d))}
    mem.update(patch)
    return mem


class Run:
    """one program run in the model.  io(addr) -> value for ldio; fl() -> flag; unk(addr) -> value"""

    def __init__(self, prog, mem, regs, flag, io, fl, unk):
        self.pw, self.mem, self.R, self.flag = prog, dict(mem), list(regs[:63]) + [0], flag
        self.io, self.fl, self.unk = io, fl, unk
        self.p = 0
        self.writes = []          # (addr, value) codec writes
        self.stores = []
        self.stop = None
        self.n = 0
        self.sunk = set()
        self.hist = [0, 0, 0, 0]
        self.ev = []         # data words stored with an unknown source

    def mrd(self, a):
        a &= 0x1FFC
        if a in self.mem and a not in self.sunk:
            return self.mem[a]
        return self.unk(a)

    def step(self, pc):
        w = self.pw[pc // 4] if pc // 4 < len(self.pw) else V.HALT
        op, d, a, b = V.fields(w)
        base = op & 0xFC
        o = V.exec1(w, pc, self.R, self.flag, self.p, self.mrd)
        if o is None:
            # store sources 1..15: s<n> = p as it was after the word n+1 back in execution order
            # (X-R31TRACE: s1 after "or r12; b; st s1" is r12; s2 in "ld r19; ld r20; st p; st s2"
            # is r19, the swap of two data words; values checked by the later loads in the trace)
            if base in (0x38, 0x3c) and 0 < d < 16:
                run = (op & 3) < 2 or (self.flag if (op & 3) == 3 else not self.flag)
                if run:
                    addr = ((self.R[a] if a != 63 else 0) + V.rot(b)) & 0x1FFC
                    v = self.hist[-(d + 1)] if len(self.hist) > d else 0
                    if base == 0x38:
                        self.mem[addr] = v
                        self.sunk.discard(addr)
                        self.stores.append((pc, addr, 's%d' % d))
                    else:
                        self.writes.append((addr, v))
                self.hist.append(self.p)
                return dict(jump=None, stop=None)
            if base == 0x2c:
                run = (op & 3) < 2 or (self.flag if (op & 3) == 3 else not self.flag)
                if run:
                    addr = ((self.R[a] if a != 63 else 0) + V.rot(b)) & 0x1FFC
                    v = self.io(addr)
                    self.ev.append((pc, 'R', addr, v))
                    if d != 63:
                        self.R[d] = v
                    self.p = v
                self.hist.append(self.p)
                return dict(jump=None, stop=None)
            raise RuntimeError(f'{pc:#x}: {w:08x} outside the model')
        if base == 0x04 and b >> 6 == 0x1E and o['run']:
            # fl ANDs the unit condition into the flag (X-R31OWNTRACE: our program's fl #2 with the
            # flag clear before it left it clear; dec-prog sets the flag with a compare first, and
            # the R30 probes saw fl clear a set flag with the unit idle)
            o['flag'] = self.flag and self.fl()
        if base == 0x28 and o['run'] and d != 63:
            pass
        self.flag, self.p = o['flag'], o['p']
        self.hist.append(self.p)
        if o['store']:
            sp, addr, v = o['store']
            if sp == 'dmem':
                self.mem[addr] = v
                self.sunk.discard(addr)
                self.stores.append((pc, addr, v))
            else:
                self.writes.append((addr, v))
                self.ev.append((pc, 'W', addr, v))
        if base == 0x04 and b >> 6 == 0x1E and o['run']:
            self.ev.append((pc, 'F', 0, int(o['flag'])))
        return o


def run_ref(trace, prog, mem):
    """dec-prog against one stepped trace: returns (Run, mismatches, io log)"""
    S = trace['steps']
    k0 = next(k for k, s in enumerate(S) if s['ex0'] == ENTRY_DEC)
    regs = [0 if v is None else v for v in S[k0]['regs']]
    flag = bool((S[k0]['st'] >> 25) & 1)
    cur = {'k': k0}
    iolog = []
    fllog = []

    def nxt():
        return S[cur['k'] + 1]

    def io(addr):
        w = prog[S[cur['k']]['ex0'] // 4]
        d = (w >> 18) & 63
        v = nxt()['regs'][d] if d != 63 else 0
        iolog.append((addr, v))
        return v

    def fl():
        f = bool((nxt()['st'] >> 25) & 1)
        fllog.append(f)
        return f

    def unk(addr):
        w = prog[S[cur['k']]['ex0'] // 4]
        d = (w >> 18) & 63
        if (w >> 24) & 0xFC == 0x28 and d != 63:
            v = nxt()['regs'][d]
            unkseen.setdefault(addr, []).append(v)
            return v
        return UNK

    unkseen = {}
    r = Run(prog, mem, regs, flag, io, fl, unk)
    bad = []
    for k in range(k0, len(S) - 1):
        cur['k'] = k
        pc = S[k]['ex0']
        if S[k + 1]['ex0'] == pc and k + 1 < len(S) - 1:
            raise RuntimeError('stall')
        o = r.step(pc)
        r.n += 1
        if o.get('stop') is not None:
            r.stop = o['stop']
            break
        # compare all registers and the flag with the next record
        for n in range(63):
            t = S[k + 1]['regs'][n]
            if t is not None and t != r.R[n]:
                bad.append(f'step {k} pc {pc:#x}: r{n} model {r.R[n]:#x} trace {t:#x}')
                r.R[n] = t
        tf = bool((S[k + 1]['st'] >> 25) & 1)
        if tf != r.flag:
            bad.append(f'step {k} pc {pc:#x}: flag model {int(r.flag)} trace {int(tf)}')
            r.flag = tf
    return r, bad, iolog, fllog, unkseen, regs, flag


def run_ours(prog, mem, regs, flag, iolog, fllog, limit=200000):
    """our program from PC 0, the codec reads replayed per address in order"""
    q = {}
    for a, v in iolog:
        q.setdefault(a, []).append(v)
    pos = {a: 0 for a in q}
    flq = list(fllog)
    miss = []

    def io(addr):
        if addr not in q:
            miss.append(f'ldio {addr:#x}: dec-prog never read it')
            return 0
        i = pos[addr]
        if i >= len(q[addr]):
            miss.append(f'ldio {addr:#x}: read {i + 1} times, dec-prog {len(q[addr])}')
            return q[addr][-1]
        pos[addr] += 1
        return q[addr][i]

    def fl():
        if not flq:
            miss.append('fl: more than dec-prog')
            return True
        return flq.pop(0)

    r = Run(prog, mem, regs, flag, io, fl, lambda a: UNK)
    pc, pend = 0, None
    for _ in range(limit):
        o = r.step(pc)
        r.n += 1
        if o.get('stop') is not None:
            r.stop = o['stop']
            break
        npc = pc + 4
        if pend is not None:
            npc, pend = pend, None
        if o.get('jump') is not None:
            pend = o['jump']
        pc = npc
    r.pc = pc
    left = {a: len(q[a]) - pos[a] for a in q if len(q[a]) != pos[a]}
    return r, miss, left


# ---------------------------------------------------------------- R38: enc-a-prog replay
DIMG_MAGIC = 0x31494D44    # 'DMI1' (tests/r38-enc-vce-trace6.c)
R10_WORDS = 8


def parse_dimg(b):
    """BULK r38_dmem: per frame {magic, frame, reg10 bus, bytes, r10 before[8], r10 after[8],
    data memory before, data memory after}"""
    w = struct.unpack('<%dI' % (len(b) // 4), b)
    out, i = {}, 0
    while i < len(w):
        if w[i] != DIMG_MAGIC:
            raise ValueError(f'no image header at word {i}')
        f, r10bus, nb = w[i + 1], w[i + 2], w[i + 3]
        nw = nb // 4
        j = i + 4
        r0, r1 = list(w[j:j + R10_WORDS]), list(w[j + R10_WORDS:j + 2 * R10_WORDS])
        j += 2 * R10_WORDS
        out[f] = dict(r10bus=r10bus, r10_before=r0, r10_after=r1, before=list(w[j:j + nw]),
                      after=list(w[j + nw:j + 2 * nw]))
        i = j + 2 * nw
    return out


class EncDma:
    """R34's transfer model (vce-dis.py DmaModel) over our reg10 area: 40/44 latch the SDRAM
    address r[a]; 48/4c move r[a - d] bytes between data memory r[a] and that address, which then
    advances.  SDRAM outside the reg10 area is unknown (counted)."""
    def __init__(self, mem, ext):
        self.mem, self.ext = mem, ext
        self.rd = self.wr = None
        self.busy = False
        self.ops = 0
        self.unknown = 0
        self.log = []

    def step(self, base, d, ra, ra1, mrd):
        self.ops += 1
        if base == 0x40:
            self.rd = ra
        elif base == 0x44:
            self.wr = ra
        else:
            src = self.rd if base == 0x48 else self.wr
            if src is None or ra1 & 3 or ra1 > 0x800:
                return False
            for i in range(0, ra1, 4):
                if base == 0x48:
                    v = self.ext.get(src + i)
                    if v is None:
                        self.unknown += 1
                        v = UNK
                    self.mem[(ra + i) & 0x1FFC] = v
                else:
                    self.ext[src + i] = mrd((ra + i) & 0x1FFC)
            self.log.append(('rd' if base == 0x48 else 'wr', src, (ra & 0x1FFC), ra1))
            if base == 0x48:
                self.rd += ra1
            else:
                self.wr += ra1
            self.busy = True
        return True


def fl_model(d, av, b, p, hist, flag):
    """R39: enc-a-prog's 'fl' words (op 04 sub 0x1E) as a compare against the second operand q
    (b & 7 as for add.p: 0 = p, 1..3 = s1..s3, 4..7 from the flag): b bit 5 clear (b = 0x780) is
    cmp: flag = cond(d)(r[a], q); set (0x7A0) is tst: flag = cond(d)(r[a] & q, 0), with d as the
    compare condition (docs/vce-isa.md table).  Fitted on R38's frame 0 and checked on all its
    frames (run_enc counts agree/differ against the trace)."""
    k = b & 7
    q = V.OP04K[k](flag) if k >= 4 else (p if not k else hist[k])
    if b & 0x20:
        return V.cond_true(d & 15, av & q, 0)
    return V.cond_true(d & 15, av, q)


def run_enc(trace, prog, img):
    """enc-a-prog in the model against one stepped frame (see --enc)"""
    S = trace['steps']
    k0 = next(k for k, s in enumerate(S) if s['ex0'] == ENTRY_ENC)
    R = [0 if v is None else v for v in S[k0]['regs'][:63]] + [0]
    flag = bool((S[k0]['st'] >> 25) & 1)
    mem = {4 * i: v for i, v in enumerate(img['before'])}
    ext = {img['r10bus'] - 16 + 4 * i: v for i, v in enumerate(img['r10_before'])}
    dma = EncDma(mem, ext)
    mrd = lambda a: mem.get(a & 0x1FFC, UNK)
    p, hist, late = 0, [0] * 16, []
    res = dict(steps=0, stalls=0, bad_steps=0, notes=[], stio=0, ldio=0, fl=0, stop=None, pc_bad=0, unk_p=0,
               fl_model_ok=0, fl_model_bad=0)
    pend, expect = None, None
    ev, ndma = [], 0
    res['ev'] = ev
    for k in range(k0, len(S) - 1):
        pc, nx = S[k]['ex0'], S[k + 1]
        if nx['ex0'] == pc and all(nx['regs'][n] == S[k]['regs'][n] for n in range(63)) and \
                nx['st'] == S[k]['st'] and k + 1 < len(S) - 1:
            res['stalls'] += 1                # EX0 did not move: no word executed in this step
            continue
        if expect is not None and pc != expect:
            res['pc_bad'] += 1
            res['notes'].append(f'record {k}: EX0 {pc:#x}, model expected {expect:#x}')
        w = prog[pc // 4] if pc // 4 < len(prog) else V.HALT
        op, d, a, b = V.fields(w)
        base, pq = op & 0xFC, op & 3
        run = pq < 2 or (flag if pq == 3 else not flag)
        rv = lambda n: 0 if n == 63 else R[n]
        late0, late = late, []
        p_in = p
        o = None
        if base == 0x2c:                      # ldio: the codec's value, from the trace
            o = dict(run=run, res=None, flag=flag, p=p, store=None, jump=None, stop=None)
            if run:
                res['ldio'] += 1
                if d != 63:
                    R[d] = nx['regs'][d]
                    o['p'] = R[d]
                else:
                    o['p'] = UNK
                    res['unk_p'] += 1
                ev.append(('r', (rv(a) + V.rot(b)) & 0x3FFFC, R[d] if d != 63 else None))
        elif base in (0x38, 0x3c) and 0 < d < 16:   # st / stio of a result-history slot s<d>
            o = dict(run=run, res=None, flag=flag, p=p, store=None, jump=None, stop=None)
            if run:
                addr = ((rv(a) | V.rot(b)) if base == 0x38 else (rv(a) + V.rot(b))) & 0x1FFC
                o['store'] = ('dmem' if base == 0x38 else 'io', addr, hist[d])
        else:
            o = V.exec1(w, pc, R, flag, p, mrd, endk=0, hist=hist, dma=dma, late=late)
            if o is None:
                res['notes'].append(f'record {k}: {pc:#x} {w:08x} {V.dis(w)[0]} outside the model')
                res['bad_steps'] += 1
                break
            if base == 0x04 and b >> 6 == 0x1E and o['run']:   # fl: the unit condition, from the trace
                fm = fl_model(d, rv(a), b, p_in, hist, flag)
                o['flag'] = bool((nx['st'] >> 25) & 1)
                res['fl'] += 1
                res['fl_model_ok' if fm == o['flag'] else 'fl_model_bad'] += 1
                ev.append(('fl', o['flag']))
        for n, v in late0:                    # a multiply's write lands after the next word (R34)
            R[n] = v
            hist[0] = v
            if o['p'] == p_in and o['res'] is None:
                o['p'] = v
        flag, p = o['flag'], o['p']
        hist = [p] + hist[:15]
        if o['store']:
            sp, addr, v = o['store']
            if sp == 'dmem':
                mem[addr] = v
            elif sp.startswith('dmem'):
                nb = int(sp[4:]) // 8
                sh = 8 * (addr & 3 & ~(nb - 1))
                msk = ((1 << (8 * nb)) - 1) << sh
                aw = addr & 0x1FFC
                mem[aw] = (mem.get(aw, UNK) & ~msk & M32) | ((v << sh) & msk)
            else:
                res['stio'] += 1
                ev.append(('w', addr, v))
        if len(dma.log) != ndma:
            ev.append(('dma',) + tuple(dma.log[-1]))
            ndma = len(dma.log)
        res['steps'] += 1
        if o.get('stop') is not None:
            res['stop'] = (pc, o['stop'])
            break
        # next PC: one delay slot after a taken branch
        npc = pc + 4
        if pend is not None:
            npc, pend = pend, None
        if o.get('jump') is not None:
            pend = o['jump']
        expect = npc
        bad = []
        for n in range(63):
            t = nx['regs'][n]
            if t is not None and t != R[n]:
                bad.append(f'r{n} model {R[n]:#x} trace {t:#x}')
                R[n] = t
        tf = bool((nx['st'] >> 25) & 1)
        if tf != flag:
            bad.append(f'flag model {int(flag)} trace {int(tf)}')
            flag = tf
        if bad:
            res['bad_steps'] += 1
            if len(res['notes']) < 30:
                res['notes'].append(f'record {k} pc {pc:#x} {V.dis(w)[0]}: ' + '; '.join(bad[:4]))
    if res['stop'] is None and not res['bad_steps'] and expect == S[-1]['ex0'] and \
            (prog[expect // 4] >> 24) & 0xFC == 0x00:
        # the trace's last record has the halt word in EX0 (STATUS left the stepped reason there):
        # the model reached it on the PC the program computed
        res['stop'] = (expect, 0)
        res['steps'] += 1
    after = {4 * i: v for i, v in enumerate(img['after'])}
    dd = [(o, mem.get(o, UNK), v) for o, v in sorted(after.items()) if mem.get(o, UNK) != v]
    ed = [(ad, v, img['r10_after'][(ad - img['r10bus'] + 16) // 4]) for ad, v in sorted(ext.items())
          if 0 <= ad - img['r10bus'] + 16 < 4 * R10_WORDS and v != img['r10_after'][(ad - img['r10bus'] + 16) // 4]]
    res.update(dma_wr=sum(1 for x in dma.log if x[0] == 'wr'), dma_ops=dma.ops, dma_log=dma.log, dma_unknown=dma.unknown, dmem_diff=dd, ext_diff=ed,
               last_ex0=S[-1]['ex0'], ndmem=len(after),
               changed=sum(1 for o, v in after.items() if v != img['before'][o // 4]))
    return res


def run_enc_ours(prog, img, regs0, flag0, ref_ev, entry=0, limit=400000):
    """R39: our encoder program from PC `entry` in exec1's model, with the frame's before-image as
    data memory and its reg10 image as SDRAM; codec reads (ldio) replayed in order per codec
    address and unit conditions (fl) in order, both from enc-a-prog's replay (ref_ev)."""
    q, flq = {}, [e[1] for e in ref_ev if e[0] == 'fl']
    for e in ref_ev:
        if e[0] == 'r':
            q.setdefault(e[1], []).append(e[2])
    pos = {k: 0 for k in q}
    R = list(regs0[:63]) + [0]
    flag = flag0
    mem = {4 * i: v for i, v in enumerate(img['before'])}
    ext = {img['r10bus'] - 16 + 4 * i: v for i, v in enumerate(img['r10_before'])}
    dma = EncDma(mem, ext)
    mrd = lambda a: mem.get(a & 0x1FFC, UNK)
    p, hist, late = 0, [0] * 16, []
    ev, miss, ndma = [], [], 0
    pc, pend, stop, n = entry, None, None, 0
    pcs = []
    for n in range(1, limit + 1):
        pcs.append((pc, list(R), flag))
        w = prog[pc // 4] if pc // 4 < len(prog) else V.HALT
        op, d, a, b = V.fields(w)
        base, pq = op & 0xFC, op & 3
        run = pq < 2 or (flag if pq == 3 else not flag)
        rv = lambda k: 0 if k == 63 else R[k]
        late0, late = late, []
        p_in = p
        if base == 0x2c:
            o = dict(run=run, res=None, flag=flag, p=p, store=None, jump=None, stop=None)
            if run:
                addr = (rv(a) + V.rot(b)) & 0x1FFC
                if addr not in q:
                    miss.append(f'{pc:#x}: ldio {addr:#x}, which enc-a-prog never read')
                    v = 0
                elif pos[addr] >= len(q[addr]):
                    miss.append(f'{pc:#x}: ldio {addr:#x} read {pos[addr] + 1} times, enc-a-prog {len(q[addr])}')
                    v = q[addr][-1]
                else:
                    v = q[addr][pos[addr]]
                    pos[addr] += 1
                if d != 63:
                    R[d] = v
                o['p'] = v
                ev.append(('r', addr, v))
        elif base in (0x38, 0x3c) and 0 < d < 16:
            o = dict(run=run, res=None, flag=flag, p=p, store=None, jump=None, stop=None)
            if run:
                addr = ((rv(a) | V.rot(b)) if base == 0x38 else (rv(a) + V.rot(b))) & 0x1FFC
                o['store'] = ('dmem' if base == 0x38 else 'io', addr, hist[d])
        else:
            o = V.exec1(w, pc, R, flag, p, mrd, endk=0, hist=hist, dma=dma, late=late)
            if o is None:
                miss.append(f'{pc:#x}: {w:08x} {V.dis(w)[0]} outside the model')
                break
            if base == 0x04 and b >> 6 == 0x1E and o['run']:
                c = fl_model(d, rv(a), b, p_in, hist, flag)   # computed (R39), not replayed
                o['flag'] = c
                ev.append(('fl', c))
        for k, v in late0:
            R[k] = v
            hist[0] = v
            if o['p'] == p_in and o['res'] is None:
                o['p'] = v
        flag, p = o['flag'], o['p']
        hist = [p] + hist[:15]
        if o['store']:
            sp, addr, v = o['store']
            if sp == 'dmem':
                mem[addr] = v
            elif sp.startswith('dmem'):
                nb = int(sp[4:]) // 8
                sh = 8 * (addr & 3 & ~(nb - 1))
                msk = ((1 << (8 * nb)) - 1) << sh
                aw = addr & 0x1FFC
                mem[aw] = (mem.get(aw, UNK) & ~msk & M32) | ((v << sh) & msk)
            else:
                ev.append(('w', addr, v))
        if len(dma.log) != ndma:
            ev.append(('dma',) + tuple(dma.log[-1]))
            ndma = len(dma.log)
        if o.get('stop') is not None:
            stop = (pc, o['stop'])
            break
        npc = pc + 4
        if pend is not None:
            npc, pend = pend, None
        if o.get('jump') is not None:
            pend = o['jump']
        pc = npc
    left = {k: len(q[k]) - pos[k] for k in q if pos[k] != len(q[k])}
    return dict(ev=ev, miss=miss, left=left, fl_left=len(flq), stop=stop, steps=n, mem=mem, pcs=pcs)


def compare_ours(r, o):
    """codec writes and DMA operations in order: ours against enc-a-prog's"""
    ref = [e for e in r['ev'] if e[0] in ('w', 'dma')]
    our = [e for e in o['ev'] if e[0] in ('w', 'dma')]
    fmt = lambda e: e and ' '.join(hex(x) if isinstance(x, int) else str(x) for x in e)
    for i in range(max(len(ref), len(our))):
        x = ref[i] if i < len(ref) else None
        y = our[i] if i < len(our) else None
        if x != y:
            return len(ref), len(our), i, f'first differing entry #{i}: enc-a-prog {fmt(x)}, ours {fmt(y)}'
    return len(ref), len(our), None, 'equal'


def enc_ours_frame(a, t, img, pw, ow):
    """one stepped frame with our program in place of enc-a-prog; returns (ok, idx)"""
    r = run_enc(t, pw, img)
    S = t['steps']
    k0 = next(k for k, s in enumerate(S) if s['ex0'] == ENTRY_ENC)
    regs0 = [0 if v is None else v for v in S[k0]['regs'][:63]]
    flag0 = bool((S[k0]['st'] >> 25) & 1)
    oimg = img
    if a.ours_data:
        # our data image on top of the before-image (enc-a-data stays loaded underneath, as on the Pi)
        od = open(a.ours_data, 'rb').read()
        bw = list(img['before'])
        for i, v in enumerate(struct.unpack('<%dI' % (len(od) // 4), od)):
            bw[a.ours_pool // 4 + i] = v
        oimg = dict(img, before=bw)
    o = run_enc_ours(ow, oimg, regs0, flag0, r['ev'], entry=a.ours_entry)
    nr, no, idx, msg = compare_ours(r, o)
    nrd = sum(1 for e in r['ev'] if e[0] == 'r')
    ord_ = sum(1 for e in o['ev'] if e[0] == 'r')
    print(f"== frame {t['frame']} ({'I' if t['frame'] == 0 else 'P'}): enc-a-prog {nr} codec writes + DMA ops, {nrd} codec reads, stop {r['stop'] and hex(r['stop'][0])}; "
          f"ours {no} codec writes + DMA ops, {ord_} codec reads, {o['steps']} words, stop {o['stop'] and (hex(o['stop'][0]), o['stop'][1])}")
    print(f'   sequence: {msg}')
    print(f"   replayed codec reads not consumed: {sum(o['left'].values())} "
          f"({', '.join(f'{k:#x} x{v}' for k, v in sorted(o['left'].items())[:8])}); fl words run {sum(1 for e in o['ev'] if e[0] == 'fl')} "
          f"(computed by fl_model); problems {len(o['miss'])}")
    for x in o['miss'][:10]:
        print('   ' + x)
    if a.show_writes and idx is not None:
        ref = [e for e in r['ev'] if e[0] in ('w', 'dma')]
        our = [e for e in o['ev'] if e[0] in ('w', 'dma')]
        for i in range(max(0, idx - 4), min(idx + 6, max(len(ref), len(our)))):
            print(f'   #{i}: ref {ref[i] if i < len(ref) else None}  ours {our[i] if i < len(our) else None}')
    ok = idx is None and not o['left'] and not o['miss'] and o['stop'] is not None
    return ok, idx, not o['left'], o['stop'] is not None


def main_enc_ours(a, traces, imgs):
    """--enc LOG --ours BIN: frame 0 (the IDR frame), or the frames of --frames, with our program in
    place of enc-a-prog"""
    pb = open('vce/enc-a-prog.bin', 'rb').read()
    pw = struct.unpack('<%dI' % (len(pb) // 4), pb)
    ob = open(a.ours, 'rb').read()
    ow = struct.unpack('<%dI' % (len(ob) // 4), ob)
    print(f'ours: {a.ours} {len(ob)} bytes, crc32 {V.zlib.crc32(ob):08x}')
    if a.ours_data:
        od = open(a.ours_data, 'rb').read()
        print(f'ours data: {a.ours_data} {len(od)} bytes at +{a.ours_pool:#x}, crc32 {V.zlib.crc32(od):08x}')
    frames = [int(x) for x in a.frames.split(',')]
    res = {}
    for t in traces:
        if t['frame'] in frames:
            res[t['frame']] = enc_ours_frame(a, t, imgs[t['frame']], pw, ow)
    allok = len(res) == len(frames) and all(v[0] for v in res.values())
    if ob == pb:
        # enc-a-prog against itself: a check of the comparison, not of our program
        print(f"SELF-TEST (enc-a-prog as 'ours', entry {a.ours_entry:#x}, frames {a.frames}): {'equal' if allok else 'NOT equal'}")
        return 0 if allok else 1
    if frames != [0]:
        # (R40) several frames: a summary, no CHECK/FACT lines (the rung's checks are on hardware)
        print(f"SIM frames {a.frames}: codec-write and DMA sequences equal, every replayed read consumed and "
              f"stopped in {sum(1 for v in res.values() if v[0])} of {len(frames)}: {'ALL EQUAL' if allok else 'NOT ALL EQUAL'}")
        return 0 if allok else 1
    ok, idx, consumed, stopped = res[0]
    print(f"CHECK R39.sim_ours {'PASS' if ok else 'FAIL'}: frame 0 codec-write and DMA sequence "
          f"{'equal' if idx is None else 'differs'}, every replayed read consumed={consumed}, stop={stopped}")
    print(f"FACT h264.vce.data_mem.offset {'SUPPORTS' if ok else 'INCONCLUSIVE'} value=sim-ours-equal test=R39.sim_ours "
          f"pos={'ok' if ok else 'bad'} neg=na")
    return 0 if ok else 1


def main_enc(a):
    os.chdir(os.path.dirname(HERE))
    b = V.bulk_from_log(a.enc, 'r38_trace')
    bi = V.bulk_from_log(a.enc, 'r38_dmem')
    if b is None or bi is None:
        print('NOT OK')
        return 1
    traces = V.parse_traces(b)
    imgs = parse_dimg(bi)
    if a.perturb:
        # a control of the replay itself: one input changed, the report must show it
        for f in imgs:
            imgs[f]['r10_before'] = [0] * R10_WORDS
        print('PERTURBED (control): the reg10 area the program dma.rd-reads is replaced by zeros')
    if a.ours:
        return main_enc_ours(a, traces, imgs)
    pb = open('vce/enc-a-prog.bin', 'rb').read()
    pw = struct.unpack('<%dI' % (len(pb) // 4), pb)
    print(f'enc-a-prog: vce/enc-a-prog.bin {len(pb)} bytes, crc32 {V.zlib.crc32(pb):08x}; {len(traces)} traces, '
          f'{len(imgs)} data-memory images')
    allok = len(traces) == len(imgs) and len(traces) > 0
    flok = True
    for t in traces:
        f = t['frame']
        r = run_enc(t, pw, imgs[f])
        same = not r['dmem_diff']
        print(f"== frame {f} ({'I' if f == 0 else 'P'}): {r['steps']} steps replayed ({len(t['steps']) - 1} trace "
              f"records, {r['stalls']} with no word executed), {r['bad_steps']} steps whose registers or flag differ "
              f"from the trace, {r['pc_bad']} next-PC mismatches; stop {r['stop'] and (hex(r['stop'][0]), r['stop'][1])} "
              f"(trace's last EX0 {r['last_ex0']:#x})")
        print(f"   codec writes (stio) {r['stio']}, codec reads (ldio, from the trace) {r['ldio']}, fl {r['fl']}, "
              f"ldio results to z {r['unk_p']}; DMA operations {r['dma_ops']} "
              f"(transfers {' '.join(f'{k} {s:#x}->+{d:#x} {n}B' if k == 'rd' else f'{k} +{d:#x}->{s:#x} {n}B' for k, s, d, n in r['dma_log'])}; "
              f"{r['dma_unknown']} words from unknown SDRAM)")
        print(f"   data memory at the stop: {r['ndmem'] - len(r['dmem_diff'])} of {r['ndmem']} words equal the image "
              f"read after the stop ({r['changed']} words changed by the run); equal: {'yes' if same else 'NO'}; "
              + (f"reg10 area after the model's dma.wr equals the after-read: {'yes' if not r['ext_diff'] else 'NO'}"
                 if r['dma_wr'] else 'no dma.wr ran'))
        for o, m, v in r['dmem_diff'][:12]:
            print(f'   data +{o:#05x}: model {m:#010x}, after-image {v:#010x}')
        if a.fl_model:
            print(f"   fl_model (fl = cmp/tst of r[a] against q, condition d): {r['fl_model_ok']} of {r['fl']} fl words "
                  f"give the trace's flag, {r['fl_model_bad']} differ")
            flok = flok and r['fl_model_bad'] == 0 and r['fl'] > 0
        for x in r['notes'][:12]:
            print('   ' + x)
        allok &= r['bad_steps'] == 0 and r['pc_bad'] == 0 and same and r['stop'] is not None
    print('ALL OK' if allok else 'NOT OK')
    if a.fl_model:
        print(f"fl_model over all frames: {'every fl word agrees with the trace' if flok else 'NOT all agree'}")
    if not a.perturb:
        # the replay's control: frame 0 again with the reg10 area its dma.rd reads replaced by zeros
        t = traces[0]
        im = dict(imgs[t['frame']], r10_before=[0] * R10_WORDS)
        rc = run_enc(t, pw, im)
        neg = rc['bad_steps'] > 0 and len(rc['dmem_diff']) > 0
        print(f"control: frame {t['frame']} with the reg10 image zeroed: {rc['bad_steps']} steps differ, "
              f"{len(rc['dmem_diff'])} data words differ from the after-image (replay detects it: {neg})")
        n = len(traces)
        print(f"CHECK R38.sim_replay {'PASS' if allok and neg else 'FAIL'}: {n} frames replayed, 0 differing steps "
              f"in all={allok}; control detected={neg}")
        for fid in ('h264.vce.prog_mem.offset', 'h264.vce.data_mem.offset', 'vcfw.enc.vce_a.entry_pc'):
            print(f"FACT {fid} {'SUPPORTS' if allok else 'REFUTES'} value={n}-frames-0-differ test=R38.sim_replay "
                  f"pos={'ok' if allok else 'bad'} neg={'ok' if neg else 'bad'}")
    return 0 if allok else 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ref')
    ap.add_argument('--enc', help='R38 log: replay enc-a-prog against every stepped frame')
    ap.add_argument('--perturb', action='store_true', help='--enc control: zero the reg10 image')
    ap.add_argument('--slices', default=None)
    ap.add_argument('--ours')
    ap.add_argument('--ours-data')
    ap.add_argument('--frames', default='0', help='--enc --ours: frames to run (R40: 0,1,2,3,4,5)')
    ap.add_argument('--fl-model', action='store_true', help='--enc: count fl words the compare model predicts')
    ap.add_argument('--ours-entry', type=lambda x: int(x, 0), default=0, help='--enc --ours: entry PC')
    ap.add_argument('--ours-pool', type=lambda x: int(x, 0), default=0x700)
    ap.add_argument('--show-io', action='store_true')
    ap.add_argument('--show-writes', action='store_true')
    a = ap.parse_args()
    if a.enc:
        return main_enc(a)
    if not a.ref:
        ap.error('--ref or --enc is required')
    os.chdir(os.path.dirname(HERE))
    b = V.bulk_from_log(a.ref, 'r30_trace')
    if b is None:
        return 1
    traces = V.parse_traces(b)
    dp = open('vce/dec-prog.bin', 'rb').read()
    dpw = struct.unpack('<%dI' % (len(dp) // 4), dp)
    sl, mbi, tc, wmb, hmb = parse_slices(a.ref)
    ours = None
    if a.ours:
        ob = open(a.ours, 'rb').read()
        ours = struct.unpack('<%dI' % (len(ob) // 4), ob)
    want = None if a.slices is None else [int(x) for x in a.slices.split(',')]
    allok = True
    for t in traces:
        f, j = t['frame'], t['slice']
        if want is not None and j not in want:
            continue
        idx = [i for i, s in enumerate(sl) if s['frame'] == f][j]
        mem = base_dmem('vce/dec-data.bin', patch_words(sl, idx, mbi, tc, wmb, hmb))
        r, bad, iolog, fllog, unkseen, regs, flag = run_ref(t, dpw, mem)
        print(f'== frame {f} slice {j}: dec-prog in the model: {r.n} words, stop {r.stop}, '
              f'{len(bad)} register/flag mismatches with the trace, {len(iolog)} codec reads, '
              f'{len(fllog)} fl, {len(r.writes)} codec writes')
        for x in bad[:10]:
            print('   mismatch: ' + x)
        if unkseen:
            print('   data words read that the model does not hold (value from the trace): ' +
                  ' '.join(f'+{k:#x}={sorted(set(v))}' for k, v in sorted(unkseen.items()))[:600])
        sst = [(pc, ad, v) for pc, ad, v in r.stores if isinstance(v, str)]
        if sst:
            print('   stores of unknown sources: ' + ' '.join(f'{pc:#x}:{v}->+{ad:#x}' for pc, ad, v in sst[:12]))
        if a.show_io:
            print('   codec reads: ' + ' '.join(f'+{ad:#x}={v:#x}' for ad, v in iolog))
        if a.show_writes:
            for pc, k, ad, v in r.ev:
                print(f'   {pc:04x} {k} +{ad:#x} = {v:#x}')
        allok &= not bad and r.stop == 7
        if ours:
            omem = dict(own_params(sl, idx, mbi, tc, wmb, hmb))
            if a.ours_data:
                od = open(a.ours_data, 'rb').read()
                for i, v in enumerate(struct.unpack('<%dI' % (len(od) // 4), od)):
                    omem[a.ours_pool + 4 * i] = v
            o, miss, left = run_ours(ours, omem, regs, flag, iolog, fllog)
            same = o.writes == r.writes
            print(f'   ours: {o.n} words, stop {o.stop} at {o.pc:#x}, {len(o.writes)} codec writes, '
                  f'equal to dec-prog\'s sequence: {same}; replay misses {len(miss)}, reads left {left}')
            for x in miss[:5]:
                print('   ours: ' + x)
            if not same:
                for i, (x, y) in enumerate(zip(o.writes + [None] * 999, r.writes + [None] * 999)):
                    if x != y:
                        print(f'   first differing write #{i}: ours {x and (hex(x[0]), hex(x[1]))} '
                              f'dec-prog {y and (hex(y[0]), hex(y[1]))}')
                        ctx = r.writes[max(0, i - 3):i + 3]
                        print('   dec-prog around it: ' + ' '.join(f'+{p:#x}={q:#x}' for p, q in ctx))
                        break
            print(f'   dec-prog data: MBs {r.mem.get(0x13C, UNK)} left {r.mem.get(0x14C, UNK)} column '
                  f'{r.mem.get(0x124, UNK)} row {r.mem.get(0x128, UNK)}; ours: MBs {o.mem.get(0x640, UNK)} left '
                  f'{o.mem.get(0x644, UNK)} column {o.mem.get(0x648, UNK)} row {o.mem.get(0x64C, UNK)} error '
                  f'{o.mem.get(0x650, UNK)} end {o.mem.get(0x654, UNK)}')
            allok &= same and o.stop == 7 and not miss and not left
    print('ALL OK' if allok else 'NOT OK')
    return 0 if allok else 1


if __name__ == '__main__':
    sys.exit(main())
