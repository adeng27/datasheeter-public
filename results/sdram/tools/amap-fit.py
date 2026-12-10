#!/usr/bin/env python3
"""R7.fit / R7.classes host side: fit the LPDDR2 address mapping to the R6 and R7 timings.

    python3 -I code/tools/amap-fit.py ladder/results/R6-<a>.log [R6-<b>.log ...] \
                                      ladder/results/R7-<c>.log [R7-<d>.log ...]

Inputs are the hardware logs' BULK blocks (each row CRC and block CRC checked,
zlib.crc32 as host-tx.c):
  R6 (code/tests/r6-dram-latency.c)  r6-index {kind, A bus, B bus, bit} x 32-bit,
       r6-trials 100 x 32-bit per record; kind 0 0x4 A,A; 1 0xC A,A; 2 0xC A,A+32;
       3 0xC A,A^2^bit
  R7 (code/tests/r7-amap-pairs.c)    r7-index {kind, A bus, B bus, mask} x 32-bit,
       r7-trials 50 x 16-bit per record; kind 1 0xC A,A; 4 pair; 5 triple
Times are counts of the 4 ns ARM-timer counter per 64 chained loads.

A "measurement" is one record (one base, one address delta D = A xor B over
physical bits 29:0); its value is the median of its trials.  Every 0xC record
is a DRAM measurement (the R6 dram_reach control shows 0xC loads miss the L2).

Observed classes.  The measurement medians are split at their largest gap
(conflict above it); the remaining ones are split again at their largest gap
(row hit below, different bank above).  No threshold is chosen by hand.

Fit (one model for all bases; the bank functions are XOR masks over GF(2)):
  single flip 2^i (R6): row hit -> column bit; different bank -> bank-function
       input; conflict -> row bit (a bit that fed any bank function would change
       the bank on its own and could not be a conflict).
  pairs (R7) decide each assignment:
       column c: (c, row) conflict, (c, bank) different bank, (c, column) hit;
       row r:    (r, bank) different bank (a bank input hides the row change,
                 a column bit would not), (r, column) conflict;
       bank b:   (b, row) different bank, unlike a column bit; two bank inputs
                 b, b' feed the same function exactly when (b, b') does not
                 change the bank: then (b, b') hit = an XOR pair of non-row bits,
                 (b, b') conflict = an XOR pair where one also carries a row bit
                 ("slow only jointly").
  The bank functions are one XOR mask per group of bank inputs that pair
  without a bank change; their rank is checked with the R7 triple record when
  there are three groups (three distinct non-zero columns are independent over
  GF(2) iff flipping all three still changes the bank).
  The model predicts, for a delta D: different bank if any mask has odd parity
  over D; else conflict if D touches a row bit; else row hit.  Every
  measurement is classified by the model and compared with its observed class;
  the disagreements are listed.

Writes code/tools/amap-model.json and ladder/results/R7-amap-fit-<R7 stamp>.log
(CHECK lines for R7.pair_sweep's host CRC, R7.fit and R7.classes, and FACT
lines for the R7.fit facts).  Exit status 0 only if every check passes.
"""
import hashlib
import json
import os
import re
import struct
import sys
import zlib

N_LOADS = 64
PHYS = 0x3FFFFFFF                     # mpath.alias.phys_mask: bus bits 31:30 are the alias
BIT_LO, BIT_HI = 5, 29                # R6/R7 swept bits
HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "amap-model.json")
HIT, BANK, CONF = "row-hit", "different-bank", "conflict"

# fact id -> (expected value from facts/addrmap.toml, how the model gives it)
FACTS = {
    "amap.bank.count_bits": "3",
    "amap.bank.lsb": "12",
    "amap.row.lsb": "15",
    "amap.row.same_bank_stride": "32768",
    "amap.col.msb": "11",
    "amap.page.bytes": "4096",
}


def read_bulk(path):
    with open(path, errors="replace") as f:
        lines = [l.rstrip("\r\n") for l in f]
    blocks, cur, bad = {}, None, []
    for n, ln in enumerate(lines, 1):
        m = re.match(r"BULK BEGIN name=(\S+) bytes=(\d+)", ln)
        if m:
            cur = {"name": m.group(1), "bytes": int(m.group(2)), "data": bytearray(), "rows": 0}
            continue
        if cur is None:
            continue
        m = re.match(r"BULK ROW (\d+) ([0-9a-f]+) ([0-9a-f]+)$", ln)
        if m:
            row = bytes.fromhex(m.group(2))
            if int(m.group(1)) != cur["rows"] or zlib.crc32(row) != int(m.group(3), 16):
                bad.append(f"{cur['name']} row {m.group(1)}")
            cur["data"] += row
            cur["rows"] += 1
            continue
        m = re.match(r"BULK END name=(\S+) rows=(\d+) bytes=(\d+) crc=([0-9a-f]+)", ln)
        if m:
            cur["ok"] = (m.group(1) == cur["name"] and int(m.group(2)) == cur["rows"]
                         and int(m.group(3)) == len(cur["data"]) == cur["bytes"]
                         and zlib.crc32(bytes(cur["data"])) == int(m.group(4), 16))
            cur["crc"] = m.group(4)
            blocks[cur["name"]] = cur
            cur = None
    return lines, blocks, bad


def median(v):
    s = sorted(v)
    return s[len(s) // 2]


def stats(v):
    s = sorted(v)
    n = len(s)
    return {"n": n, "min": s[0], "med": s[n // 2], "p90": s[(n * 9) // 10], "max": s[-1]}


def fmt_stats(d):
    pl = lambda t: f"{t / N_LOADS:.2f}"
    return (f"n={d['n']} per-load counts min={pl(d['min'])} median={pl(d['med'])} "
            f"p90={pl(d['p90'])} max={pl(d['max'])} (64-load totals "
            f"{d['min']}/{d['med']}/{d['p90']}/{d['max']})")


def hist(v, width=4):
    h = {}
    for t in v:
        h[t // width * width] = h.get(t // width * width, 0) + 1
    return " ".join(f"{k}:{h[k]}" for k in sorted(h))


def bits_of(m):
    return [i for i in range(30) if m >> i & 1]


def parity(x):
    return bin(x).count("1") & 1


def load(path, say):
    """-> (log kind 'R6'|'R7', list of measurement dicts, crc ok, reach dict)"""
    base = os.path.basename(path)
    lines, blocks, bad = read_bulk(path)
    if "r6-index" in blocks:
        kind, iname, tname, ntr, wfmt, wsz = "R6", "r6-index", "r6-trials", 100, "I", 4
    elif "r7-index" in blocks:
        kind, iname, tname, ntr, wfmt, wsz = "R7", "r7-index", "r7-trials", 50, "H", 2
    else:
        say(f"{base}: no r6/r7 BULK blocks")
        return None, [], False, {}
    ok = not bad
    for n in (iname, tname):
        b = blocks.get(n)
        if not b:
            say(f"{base}: BULK {n} missing")
            ok = False
            continue
        say(f"{base}: BULK {n} rows {b['rows']} bytes {len(b['data'])} crc {b['crc']} "
            f"{'OK' if b['ok'] else 'MISMATCH'}")
        ok &= b["ok"]
    for r in bad:
        say(f"{base}: bad row {r}")
    if not ok:
        return kind, [], False, {}
    idx, tr = blocks[iname]["data"], blocks[tname]["data"]
    nrec = len(idx) // 16
    if len(tr) != nrec * ntr * wsz:
        say(f"{base}: trial block {len(tr)} bytes, expected {nrec * ntr * wsz}")
        return kind, [], False, {}
    # Pi summary line numbers, for citations
    pair_line, bit_line = {}, {}
    for n, ln in enumerate(lines, 1):
        m = re.match(r"NOTE pair (\d+) (\d+): \d+ bases", ln)
        if m:
            pair_line[(int(m.group(1)), int(m.group(2)))] = n
        m = re.match(r"NOTE bit (\d+) \(", ln)
        if m:
            bit_line[int(m.group(1))] = n
    meas, reach = [], {"l2": [], "direct": [], "neigh": []}
    for r in range(nrec):
        k, a, b, x = struct.unpack_from("<4I", idx, 16 * r)
        t = list(struct.unpack_from(f"<{ntr}{wfmt}", tr, ntr * wsz * r))
        if kind == "R6":
            if k == 0:
                reach["l2"] += t
                continue
            if k == 1:
                reach["direct"] += t
            if k == 2:
                reach["neigh"] += t
            rk = {1: "A,A", 2: "A,A+32", 3: "single"}[k]
        else:
            rk = {1: "A,A", 4: "pair", 5: "triple"}[k]
        d = (a ^ b) & PHYS
        line = None
        if kind == "R6" and k == 3:
            line = bit_line.get(x)
        if kind == "R7" and k == 4:
            bb = bits_of(d)
            line = pair_line.get(tuple(bb)) if len(bb) == 2 else None
        meas.append({"log": base, "kind": rk, "a": a & PHYS, "d": d, "trials": t,
                     "med": median(t), "line": line})
    say(f"{base}: {kind}, {nrec} records, {len(meas)} DRAM (0xC) measurements")
    return kind, meas, True, reach


def split(vals):
    """cut at the largest gap between sorted distinct values -> (cut, gap)"""
    s = sorted(set(vals))
    best = (0, None)
    for i in range(1, len(s)):
        if s[i] - s[i - 1] > best[0]:
            best = (s[i] - s[i - 1], (s[i] + s[i - 1] + 1) // 2)
    return best[1], best[0]


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    out = []
    say = out.append
    logs = argv[1:]
    say("R7 amap-fit host verdict log")
    say("inputs: " + " ".join(f"{os.path.basename(p)} sha256={hashlib.sha256(open(p, 'rb').read()).hexdigest()[:16]}"
                              for p in logs))
    meas, kinds, crc_ok, reaches = [], {}, True, []
    for p in logs:
        k, m, ok, reach = load(p, say)
        kinds.setdefault(k, []).append(os.path.basename(p))
        crc_ok &= ok
        meas += m
        if k == "R6" and ok:
            reaches.append((os.path.basename(p), reach))
    r7_stamp = None
    for p in logs:
        mm = re.search(r"R7-(\d{8}-\d{6})\.log$", p)
        if mm:
            r7_stamp = mm.group(1)
    have = "R6" in kinds and "R7" in kinds
    say(f"CHECK R7.pair_sweep host CRC: {'PASS' if crc_ok and have else 'FAIL'} "
        f"(every BULK row and block CRC of {len(logs)} logs; R6 {kinds.get('R6')}, R7 {kinds.get('R7')})")
    if not (crc_ok and have):
        return finish(out, r7_stamp, 1)

    # ------------------------------------------------ R6 reach control (recomputed)
    reach_ok = True
    for name, r in reaches:
        l2, dc, nb = stats(r["l2"]), stats(r["direct"]), stats(r["neigh"])
        ok = l2["max"] < dc["min"] and nb["med"] + 1 >= dc["med"]
        reach_ok &= ok
        say(f"reach {name}: 0x4 max {l2['max']} < 0xC min {dc['min']}, 0xC A,A+32 median "
            f"{nb['med']} >= A,A median {dc['med']} (within 1 count): {'ok' if ok else 'FAIL'}")

    # ------------------------------------------------ observed classes
    meds = [m["med"] for m in meas]
    cut_conf, gap_conf = split(meds)
    fast = [v for v in meds if v < cut_conf]
    cut_bank, gap_bank = split(fast)
    say(f"observed classes from {len(meds)} measurement medians: conflict >= {cut_conf} "
        f"(largest gap {gap_conf}); different bank >= {cut_bank} (largest gap below, {gap_bank}); "
        f"row hit below (64-load totals)")

    def observed(v):
        return CONF if v >= cut_conf else BANK if v >= cut_bank else HIT

    for m in meas:
        m["obs"] = observed(m["med"])
    for c in (HIT, BANK, CONF):
        v = [m["med"] for m in meas if m["obs"] == c]
        say(f"  observed {c}: {len(v)} measurements, medians {min(v)}..{max(v)}" if v
            else f"  observed {c}: none")

    # per delta: list of measurements; the delta's class is the majority
    by_d = {}
    for m in meas:
        by_d.setdefault(m["d"], []).append(m)

    def dclass(d):
        ms = by_d.get(d, [])
        if not ms:
            return None, ms
        cnt = {}
        for m in ms:
            cnt[m["obs"]] = cnt.get(m["obs"], 0) + 1
        return max(cnt, key=cnt.get), ms

    def cite(d):
        c, ms = dclass(d)
        if c is None:
            return "no data"
        logs_ = sorted({m["log"] for m in ms})
        lines = sorted({f"{m['log']}:L{m['line']}" for m in ms if m["line"]})
        agree = sum(1 for m in ms if m["obs"] == c)
        return (f"{c} ({agree}/{len(ms)} bases, median {median([m['med'] for m in ms])}; "
                f"{', '.join(lines) if lines else ', '.join(logs_)})")

    # ------------------------------------------------ single-flip roles
    role, deciding = {}, {}
    for i in range(BIT_LO, BIT_HI + 1):
        c, ms = dclass(1 << i)
        if c is None:
            role[i] = "unknown"
            deciding[i] = ["no owned partner for any base in R6 (single flip not timed)"]
            continue
        role[i] = {HIT: "column", BANK: "bank", CONF: "row"}[c]
        deciding[i] = [f"single 2^{i}: {cite(1 << i)}"]
    cols = [i for i in role if role[i] == "column"]
    rows = [i for i in role if role[i] == "row"]
    banks = [i for i in role if role[i] == "bank"]

    def pair(i, j):
        return dclass((1 << i) | (1 << j))[0]

    # ------------------------------------------------ bank groups from bank x bank pairs
    groups = []
    also_row = set()
    for b in banks:
        for g in groups:
            c = pair(b, g[0])
            if c in (HIT, CONF):            # same function: the pair does not change the bank
                g.append(b)
                if c == CONF:
                    also_row.add((g[0], b))
                break
        else:
            groups.append([b])
    masks = [sum(1 << b for b in g) for g in groups]
    rank_note = ""
    rank = len(groups)
    if len(groups) == 3:
        t = 0
        for g in groups:
            t |= 1 << g[0]
        c, ms = dclass(t)
        if c is None:
            rank_note = f"triple {'^'.join(str(g[0]) for g in groups)} not timed: independence inferred"
        elif c == BANK:
            rank_note = f"triple {'^'.join(str(g[0]) for g in groups)}: {cite(t)}: independent, rank 3"
        else:
            rank = 2
            rank_note = f"triple {'^'.join(str(g[0]) for g in groups)}: {cite(t)}: dependent, rank 2"
    if also_row:
        # a bank input that is also a row bit is listed with the row bits
        for a, b in also_row:
            say(f"XOR pair {a}^{b}: same bank function and a row change jointly")
    rowmask = sum(1 << r for r in rows)

    def predict(d):
        if any(parity(d & m) for m in masks):
            return BANK
        if d & rowmask:
            return CONF
        return HIT

    # ------------------------------------------------ deciding pair measurements per bit
    consistent = True
    for i in sorted(role):
        if role[i] == "unknown":
            continue
        partners = {"column": cols, "row": rows, "bank": banks}
        for prole, plist in partners.items():
            ps = [j for j in plist if j != i]
            if not ps:
                continue
            ok_n, n, bad = 0, 0, []
            for j in ps:
                d = (1 << i) | (1 << j)
                c = dclass(d)[0]
                if c is None:
                    continue
                n += 1
                if c == predict(d):
                    ok_n += 1
                else:
                    bad.append(f"({min(i, j)},{max(i, j)}) {c}")
            if not n:
                continue
            want = predict((1 << i) | (1 << ps[0]))
            j0 = ps[0]
            deciding[i].append(f"pairs with {prole} bits ({n} timed): expect {want}, "
                               f"{ok_n}/{n} agree, e.g. ({min(i, j0)},{max(i, j0)}): "
                               f"{cite((1 << i) | (1 << j0))}" + (f"; DISAGREE {bad}" if bad else ""))
            consistent &= not bad
    unknown = [i for i in role if role[i] == "unknown"]

    say("")
    say("bit assignments (physical address bits; bus 0xC alias = 0xC0000000 | phys):")
    for i in sorted(role):
        say(f"  bit {i:2d}: {role[i]}")
        for d in deciding[i]:
            say(f"      {d}")
    say(f"  bits 0-4: not swept (inside one 32-byte line, one load)")
    say(f"column bits {cols}; row bits {rows}; bank inputs {banks}; unknown {unknown}")
    say(f"bank functions (XOR masks of physical address bits): "
        + ", ".join(f"BA{k} = " + " ^ ".join(f"a{b}" for b in bits_of(m)) + f" (mask {m:#x})"
                    for k, m in enumerate(masks)))
    say(f"bank function rank: {rank_note or 'not tested'}")

    # ------------------------------------------------ agreement over every fitting measurement
    agree, miss = 0, []
    for m in meas:
        m["model"] = predict(m["d"])
        if m["model"] == m["obs"]:
            agree += 1
        else:
            miss.append(m)
    say("")
    say(f"model agreement: {agree}/{len(meas)} fitting measurements classified as observed")
    for m in miss:
        say(f"  MISS {m['log']} {m['kind']} A {m['a']:#x} D {m['d']:#x} median {m['med']}: "
            f"observed {m['obs']}, model {m['model']}")

    # ------------------------------------------------ R7.classes
    say("")
    say("latency classes by the model over all R6/R7 DRAM measurements (every trial; "
        "per-load counts are 4 ns; histogram bins of 4 counts per 64-load total):")
    cls_ok = True
    for c in (HIT, BANK, CONF):
        ms = [m for m in meas if m["model"] == c]
        v = [t for m in ms for t in m["trials"]]
        if not v:
            say(f"  {c}: no measurements")
            cls_ok = False
            continue
        say(f"  {c}: {len(ms)} measurements, {fmt_stats(stats(v))}")
        say(f"  {c} hist (64-load total bin:trials) {hist(v)}")
        mm = stats([m["med"] for m in ms])
        say(f"  {c} per-measurement medians: min {mm['min']} median {mm['med']} max {mm['max']}")
    for name, r in reaches:
        for key, label in (("l2", "0x4 A repeated (L2 hit)"), ("direct", "0xC A repeated")):
            v = r[key]
            say(f"  R6 dram_reach {label} ({name}): {fmt_stats(stats(v))}")
            say(f"  R6 dram_reach {label} ({name}) hist {hist(v)}")
    ref_ok = all(m["obs"] == HIT for m in meas if m["kind"] == "A,A")
    say(f"control: every 0xC A,A record (same line, a row hit by construction) observed as "
        f"row hit: {ref_ok}")

    # ------------------------------------------------ model file
    stride = 1 << min(rows) if rows else None
    col_msb = max(cols) if cols else None
    contiguous = col_msb is not None and all(role.get(i) == "column" for i in range(BIT_LO, col_msb + 1))
    model = {
        "source": "code/tools/amap-fit.py",
        "inputs": [os.path.basename(p) for p in logs],
        "address": "ARM physical (bus address & 0x3FFFFFFF)",
        "classes_64load_totals": {"conflict_at_or_above": cut_conf, "different_bank_at_or_above": cut_bank},
        "column_bits": cols,
        "row_bits": rows,
        "bank_inputs": banks,
        "bank_masks": [hex(m) for m in masks],
        "bank_rank": rank,
        "unknown_bits": unknown,
        "unswept_bits": list(range(0, BIT_LO)),
        "predict": "different bank if any bank mask has odd parity over A^B; else conflict if A^B "
                   "has a row bit; else row hit. Conflict = same bank, different row.",
        "agreement": {"agree": agree, "total": len(meas)},
    }
    with open(MODEL, "w") as f:
        json.dump(model, f, indent=2)
        f.write("\n")
    say("")
    say(f"wrote {os.path.relpath(MODEL, os.path.join(HERE, '..', '..'))}")

    all_assigned = not [i for i in role if role[i] == "unknown" and by_d.get(1 << i)]
    fit_ok = reach_ok and ref_ok and consistent and all_assigned and bool(masks) and bool(rows)
    say(f"CHECK R7.fit: {'PASS' if fit_ok else 'FAIL'} (assignments decided by singles and pairs, "
        f"pair checks consistent {consistent}, reach control {reach_ok}, A,A control {ref_ok}; "
        f"agreement {agree}/{len(meas)})")
    say(f"CHECK R7.classes: {'PASS' if cls_ok else 'FAIL'} (three model classes with distributions, "
        f"R6 reach distributions)")

    # ------------------------------------------------ FACT lines
    meas_vals = {
        "amap.bank.count_bits": str(rank) if masks else None,
        "amap.bank.lsb": str(min(banks)) if banks else None,
        "amap.row.lsb": str(min(rows)) if rows else None,
        "amap.row.same_bank_stride": (str(stride) if stride and not any(parity(stride & m) for m in masks)
                                      else None),
        "amap.col.msb": str(col_msb) if contiguous and col_msb + 1 in banks + rows else None,
        "amap.page.bytes": str(1 << (col_msb + 1)) if contiguous and col_msb + 1 in banks + rows else None,
    }
    ctl = "ok" if (reach_ok and ref_ok) else "bad"
    for fid, want in FACTS.items():
        v = meas_vals[fid]
        if v is None:
            say(f"NOTE {fid}: not decided by the fit")
            continue
        pos = fit_ok and v == want
        verdict = "INCONCLUSIVE" if ctl != "ok" else ("SUPPORTS" if pos else "REFUTES")
        say(f"FACT {fid} {verdict} value={v} test=R7.fit pos={'ok' if pos else 'bad'} neg={ctl}")
    rc = 0 if (fit_ok and cls_ok) else 1
    say(f"VERDICT {'PASS' if rc == 0 else 'FAIL'}")
    return finish(out, r7_stamp, rc)


def finish(out, stamp, rc):
    dst = os.path.join(HERE, "..", "..", "ladder", "results", f"R7-amap-fit-{stamp or 'unknown'}.log")
    dst = os.path.normpath(dst)
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out))
    print(f"wrote {dst}")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
