#!/usr/bin/env python3
"""R8.predict host side: score the frozen address-mapping model on held-out pairs.

    python3 -I code/tools/amap-predict.py ladder/results/R8-<stamp>.log
    python3 -I code/tools/amap-predict.py ladder/results/R9-<stamp>.log --tag R9 \
        --receipt ladder/results/R9-cold-receipt-<stamp>.log

Input is the hardware log of code/tests/r8-amap-predict.c (or R9's
r9-amap-cold.c, the same program with another seed): its "R8 gen:" ("R9 gen:")
NOTE (seed, pair count, line size, owned ARM and GPU ranges, ARM physical) and
its BULK blocks r8-index ({kind 6, A bus, B bus, A ^ B} x 32-bit) and r8-trials
(50 x 16-bit per record, 4 ns counts per 64 chained loads), r9-* for R9.  Row and block CRCs
are checked with code/tools/amap-fit.py's reader.

Steps:
  1. code/tools/amap-model.json is used unchanged: its sha256 is logged and must
     equal MODEL_SHA256, the file accepted with R7 (git 58bffc1).
  2. The pairs are regenerated from the logged seed and ranges with the
     generator documented in r8-amap-predict.c and must equal the shipped index.
  3. The R6/R7 fitting pairs (the model's "inputs" logs, read the same way
     amap-fit.py read them) are collected; no held-out pair may be one of them
     (unordered physical address pair).  Shared deltas are counted too.
  4. Prediction from the model only: no-conflict if any bank mask has odd
     parity over D = A ^ B (different bank), or D touches no row bit (same
     row); else conflict.  D must lie inside the model's swept bits.
  5. Each pair's measured median is classified with the model's stored
     boundary (conflict_at_or_above, 64-load totals).
  R9 only: the pairs must be fresh (none of R8's held-out pairs, regenerated
  from R8_LOG's generator line), and --receipt names code/tools/amap-cold.py's
  receipt, which must say VERDICT PASS and name this hardware log.
  6. Agreement >= 95 percent with >= 200 pairs and both predicted classes
     represented, both owned ranges represented -> CHECK R8.predict PASS.

Writes ladder/results/<tag>-amap-predict-<stamp>.log (per-pair table).  Exit 0
only on PASS.
"""
import hashlib
import importlib.util
import json
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEV = os.path.normpath(os.path.join(HERE, "..", ".."))
RESULTS = os.path.join(DEV, "ladder", "results")
MODEL = os.path.join(HERE, "amap-model.json")
MODEL_SHA256 = "fc0e41fa6c06814ceead544b14f7fc4fa8bc6ae276fd072e221fba224cb33ff0"   # R7-accepted
PHYS = 0x3FFFFFFF                     # mpath.alias.phys_mask
N_TRIALS = 50
MIN_PAIRS = 200                       # check
MIN_AGREE = 0.95                      # check
K_HELDOUT = 6
R8_LOG = "R8-20261203-184612.log"     # R8-accepted held-out run
GEN_RE = (r"NOTE (R\d+) gen: seed (0x[0-9a-f]+) pairs (\d+) line (\d+) arm (0x[0-9a-f]+)"
          r"\.\.(0x[0-9a-f]+) gpu (0x[0-9a-f]+)\.\.(0x[0-9a-f]+)")

spec = importlib.util.spec_from_file_location("amap_fit", os.path.join(HERE, "amap-fit.py"))
amap_fit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(amap_fit)


def regenerate(seed, n, line, alo, ahi, glo, ghi):
    """the generator of code/tests/r8-amap-predict.c, bit for bit"""
    st = [seed]

    def rnd():
        st[0] = (st[0] * 1664525 + 1013904223) & 0xFFFFFFFF
        return st[0] >> 8

    def u32():
        hi = rnd()
        return ((hi << 8) | (rnd() & 0xFF)) & 0xFFFFFFFF

    na, ng = (ahi - alo) // line, (ghi - glo) // line
    total = na + ng
    lim = (0xFFFFFFFF // total) * total

    def pick():
        while True:
            u = u32()
            if u < lim:
                break
        k = u % total
        return alo + k * line if k < na else glo + (k - na) * line

    out = []
    for _ in range(n):
        a = pick()
        b = pick()
        out.append((a, b))
    return out


def main(argv):
    args = [a for a in argv[1:] if not a.startswith("--")]
    tag, receipt = "R8", None
    if "--tag" in argv:
        tag = argv[argv.index("--tag") + 1]
        args = [a for a in args if a != tag]
    if "--receipt" in argv:
        receipt = argv[argv.index("--receipt") + 1]
        args = [a for a in args if a != receipt]
    if len(args) != 1:
        print(__doc__)
        return 2
    path = args[0]
    out = []
    say = out.append
    stamp = re.search(r"(\d{8}-\d{6})\.log$", path)
    stamp = stamp.group(1) if stamp else "unknown"
    raw = open(path, "rb").read()
    say(f"{tag} amap-predict host verdict log")
    say(f"input {os.path.basename(path)} sha256={hashlib.sha256(raw).hexdigest()}")

    # 1. frozen model
    mraw = open(MODEL, "rb").read()
    msha = hashlib.sha256(mraw).hexdigest()
    model_ok = msha == MODEL_SHA256
    model = json.loads(mraw)
    say(f"model code/tools/amap-model.json sha256={msha} (R7-accepted {MODEL_SHA256}): "
        f"{'unchanged' if model_ok else 'CHANGED'}")
    masks = [int(m, 16) for m in model["bank_masks"]]
    rowmask = sum(1 << b for b in model["row_bits"])
    swept = sum(1 << b for b in model["column_bits"] + model["row_bits"] + model["bank_inputs"])
    cut = model["classes_64load_totals"]["conflict_at_or_above"]
    say(f"model: bank masks {[hex(m) for m in masks]}, row bits {model['row_bits']}, column bits "
        f"{model['column_bits']}, unknown {model['unknown_bits']}; class boundary: conflict if "
        f"64-load median >= {cut}")

    # Pi log: generator line and BULK
    lines, blocks, bad = amap_fit.read_bulk(path)
    gen = None
    rung = "R8"
    for n, ln in enumerate(lines, 1):
        m = re.match(GEN_RE, ln)
        if m:
            rung = m.group(1)
            gen = [int(x, 0) for x in m.groups()[1:]]
            say(f"generator (L{n}, {rung}): seed {gen[0]:#x} pairs {gen[1]} line {gen[2]} ARM phys "
                f"{gen[3]:#x}..{gen[4]:#x} GPU phys {gen[5]:#x}..{gen[6]:#x}")
    bidx, btr = f"{rung.lower()}-index", f"{rung.lower()}-trials"
    crc_ok = not bad and all(blocks.get(b, {}).get("ok") for b in (bidx, btr))
    for b in (bidx, btr):
        blk = blocks.get(b)
        say(f"BULK {b}: " + (f"rows {blk['rows']} bytes {len(blk['data'])} crc {blk['crc']} "
                             f"{'OK' if blk['ok'] else 'MISMATCH'}" if blk else "missing"))
    for r in bad:
        say(f"bad row {r}")
    say(f"CHECK {tag}.heldout_measure host CRC: {'PASS' if crc_ok and gen else 'FAIL'}")
    if not (crc_ok and gen):
        return finish(out, tag, stamp, 1)
    seed, npairs, line, alo, ahi, glo, ghi = gen
    idx, tr = blocks[bidx]["data"], blocks[btr]["data"]
    nrec = len(idx) // 16
    recs = []
    for r in range(nrec):
        k, a, b, x = struct.unpack_from("<4I", idx, 16 * r)
        t = list(struct.unpack_from(f"<{N_TRIALS}H", tr, N_TRIALS * 2 * r))
        recs.append((k, a & PHYS, b & PHYS, x, t))
    size_ok = len(tr) == nrec * N_TRIALS * 2

    # 2. regenerate
    pairs = regenerate(seed, npairs, line, alo, ahi, glo, ghi)
    regen_ok = size_ok and nrec == npairs and all(
        r[0] == K_HELDOUT and (r[1], r[2]) == p and r[3] == r[1] ^ r[2] for r, p in zip(recs, pairs))
    say(f"regenerated {len(pairs)} pairs from the seed and ranges; equal to the shipped index "
        f"({nrec} records): {regen_ok}")
    in_arm = lambda p: alo <= p < ahi
    in_gpu = lambda p: glo <= p < ghi
    n_arm = sum(in_arm(a) + in_arm(b) for a, b in pairs)
    n_gpu = sum(in_gpu(a) + in_gpu(b) for a, b in pairs)
    kinds = {"ARM-ARM": 0, "ARM-GPU": 0, "GPU-GPU": 0}
    for a, b in pairs:
        g = in_gpu(a) + in_gpu(b)
        kinds[["ARM-ARM", "ARM-GPU", "GPU-GPU"][g]] += 1
    span = (min(min(p) for p in pairs), max(max(p) for p in pairs))
    say(f"addresses: {n_arm} in the ARM range, {n_gpu} in the GPU block; pairs {kinds}; "
        f"lowest {span[0]:#x}, highest {span[1]:#x}")
    ranges_ok = n_arm > 0 and n_gpu > 0

    # 3. disjoint from the fitting pairs
    fit_pairs, fit_d = set(), set()
    for name in model["inputs"]:
        _, ms, ok, _ = amap_fit.load(os.path.join(RESULTS, name), lambda s: None)
        for m in ms:
            fit_pairs.add(frozenset((m["a"], m["a"] ^ m["d"])))
            fit_d.add(m["d"])
        say(f"fitting log {name}: {len(ms)} measurements, CRC {'ok' if ok else 'BAD'}")
    shared = [p for p in pairs if frozenset(p) in fit_pairs]
    shared_d = sum(1 for a, b in pairs if (a ^ b) in fit_d)
    disjoint_ok = not shared and bool(fit_pairs)
    say(f"held-out pairs among the {len(fit_pairs)} R6/R7 fitting pairs: {len(shared)} "
        f"{[(hex(a), hex(b)) for a, b in shared]}; held-out deltas equal to a fitting delta: "
        f"{shared_d}")

    # R9: fresh pairs (not R8's) and the power-cycle receipt
    fresh_ok = receipt_ok = True
    if tag != "R8":
        r8gen = None
        for ln in open(os.path.join(RESULTS, R8_LOG), errors="replace"):
            m = re.match(GEN_RE, ln.strip())
            if m:
                r8gen = [int(x, 0) for x in m.groups()[1:]]
        r8pairs = {frozenset(p) for p in regenerate(*r8gen)} if r8gen else set()
        again = [p for p in pairs if frozenset(p) in r8pairs]
        fresh_ok = bool(r8pairs) and not again and seed != r8gen[0]
        say(f"R8 held-out pairs ({R8_LOG}, seed {r8gen[0] if r8gen else 0:#x}): {len(r8pairs)}; "
            f"this run's seed {seed:#x}; pairs shared with R8: {len(again)}; fresh: {fresh_ok}")
        receipt_ok = False
        if receipt and os.path.exists(receipt):
            rraw = open(receipt, "rb").read()
            rtxt = rraw.decode(errors="replace")
            names = os.path.basename(path) in rtxt
            passed = re.search(r"^VERDICT PASS\s*$", rtxt, re.M) is not None
            receipt_ok = names and passed
            say(f"receipt {os.path.basename(receipt)} sha256={hashlib.sha256(rraw).hexdigest()}: "
                f"names {os.path.basename(path)} {names}, VERDICT PASS {passed}")
        else:
            say(f"receipt: {receipt or 'not given (--receipt)'} missing")

    # 4./5. predict and classify
    def predict(d):
        if any(amap_fit.parity(d & m) for m in masks):
            return "no-conflict", "different bank"
        if d & rowmask:
            return "conflict", "same bank, different row"
        return "no-conflict", "same row"

    say("")
    say("per-pair table (ARM physical; D = A ^ B; bank = a14 a13 a12; median/min/max of 50 "
        "64-load totals):")
    say("  #    A           B           D           bankA bankB predicted   reason                    "
        "median  min   max  measured    agree")
    agree, outside, rows_ = 0, 0, []
    cnt = {}
    for i, (k, a, b, x, t) in enumerate(recs):
        d = a ^ b
        if d & ~swept:
            outside += 1
        pred, why = predict(d)
        med = amap_fit.median(t)
        meas = "conflict" if med >= cut else "no-conflict"
        ok = pred == meas
        agree += ok
        cnt[(pred, meas)] = cnt.get((pred, meas), 0) + 1
        rows_.append((pred, med))
        say(f"  {i:3d}  {a:#010x}  {b:#010x}  {d:#010x}  {a >> 12 & 7}     {b >> 12 & 7}     "
            f"{pred:11s} {why:25s} {med:5d} {min(t):5d} {max(t):5d}  {meas:11s} "
            f"{'yes' if ok else 'NO'}")
    say("")
    n = len(recs)
    frac = agree / n if n else 0
    say(f"confusion (predicted -> measured): " + ", ".join(f"{p}->{m}: {c}" for (p, m), c in sorted(cnt.items())))
    for p in ("conflict", "no-conflict"):
        v = sorted(m for q, m in rows_ if q == p)
        if v:
            say(f"  predicted {p}: {len(v)} pairs, measured medians {v[0]}..{v[-1]} (median "
                f"{v[len(v) // 2]})")
    n_conf = sum(1 for q, _ in rows_ if q == "conflict")
    n_noc = n - n_conf
    say(f"deltas outside the model's swept bits: {outside}")
    say(f"agreement: {agree}/{n} = {100 * frac:.2f} percent (need >= {100 * MIN_AGREE:.0f} with "
        f">= {MIN_PAIRS} pairs); predicted conflict {n_conf}, no-conflict {n_noc}")
    ok = (model_ok and regen_ok and ranges_ok and disjoint_ok and outside == 0 and n >= MIN_PAIRS
          and frac >= MIN_AGREE and n_conf > 0 and n_noc > 0 and fresh_ok and receipt_ok)
    say(f"CHECK {tag}.predict: {'PASS' if ok else 'FAIL'} (model unchanged {model_ok}, regenerated "
        f"{regen_ok}, ARM and GPU represented {ranges_ok}, disjoint from fitting pairs "
        f"{disjoint_ok}, {n} pairs, agreement {agree}/{n}, both predicted classes "
        f"{n_conf > 0 and n_noc > 0}" + (f", fresh {fresh_ok}, receipt {receipt_ok}" if tag != "R8" else "")
        + ")")
    say(f"VERDICT {'PASS' if ok else 'FAIL'}")
    return finish(out, tag, stamp, 0 if ok else 1)


def finish(out, tag, stamp, rc):
    dst = os.path.join(RESULTS, f"{tag}-amap-predict-{stamp}.log")
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(l for l in out if not l.startswith("  ") or "predicted" in l))
    print(f"wrote {dst}")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
