#!/usr/bin/env python3
"""R6.raw_out host side: decode an R6 log's BULK blocks and summarise the sweep.

    python3 -I code/tools/amap-sweep.py ladder/results/R6-<stamp>.log

Reads the two BULK blocks the Pi sent (code/tests/r6-dram-latency.c):
  r6-index   records of 4 little-endian words {kind, A bus, B bus, bit}
             kind 0 = 0x4 A,A; 1 = 0xC A,A; 2 = 0xC A,A+32; 3 = 0xC A,A^2^bit
  r6-trials  100 words per record: counter counts (4 ns) per 64 loads
checks every row CRC and the block CRC (zlib.crc32, host-tx.c), then writes
ladder/results/R6-amap-sweep-<stamp>.log with the reach distributions, each
bit's pooled distribution, its class (bit medians split at their largest gap,
as the Pi program does) and the class separation over all trials and over
per-pair medians.  Exit status 0 only if the CRCs check and the summary's
verdicts hold.
"""
import os
import re
import statistics
import struct
import sys
import zlib

N_TRIALS = 100
N_LOADS = 64
KIND = {0: "0x4 A repeated", 1: "0xC A repeated", 2: "0xC A,A+32 alternating"}


def read_bulk(lines):
    blocks, cur, bad = {}, None, []
    for ln in lines:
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
            ok = (m.group(1) == cur["name"] and int(m.group(2)) == cur["rows"]
                  and int(m.group(3)) == len(cur["data"]) == cur["bytes"]
                  and zlib.crc32(bytes(cur["data"])) == int(m.group(4), 16))
            cur["crc"] = m.group(4)
            cur["ok"] = ok
            blocks[cur["name"]] = cur
            cur = None
    return blocks, bad


def pct(s, q):
    return s[min(len(s) - 1, (len(s) * q) // 100)]


def dist(v):
    s = sorted(v)
    n = len(s)
    return {"n": n, "min": s[0], "p10": s[n // 10], "med": s[n // 2],
            "p90": s[(n * 9) // 10], "max": s[-1]}


def fmt(d):
    pl = lambda t: f"{t / N_LOADS:.2f}"
    return (f"n={d['n']} per-load counts min={pl(d['min'])} p10={pl(d['p10'])} "
            f"median={pl(d['med'])} p90={pl(d['p90'])} max={pl(d['max'])} "
            f"(64-load totals {d['min']}/{d['p10']}/{d['med']}/{d['p90']}/{d['max']})")


def hist(v):
    h = {}
    for t in v:
        h[t // N_LOADS] = h.get(t // N_LOADS, 0) + 1
    return " ".join(f"{k}:{h[k]}" for k in sorted(h))


def main(argv):
    if len(argv) != 2:
        print(__doc__)
        return 2
    path = argv[1]
    with open(path, errors="replace") as f:
        lines = [l.rstrip("\r\n") for l in f]
    blocks, bad = read_bulk(lines)
    out = []
    say = out.append
    say(f"R6 amap-sweep host summary of {os.path.basename(path)}")
    crc_ok = not bad and all(blocks.get(n, {}).get("ok") for n in ("r6-index", "r6-trials"))
    for n in ("r6-index", "r6-trials"):
        b = blocks.get(n)
        if b:
            say(f"BULK {n}: rows {b['rows']} bytes {len(b['data'])} crc {b['crc']} "
                f"{'OK' if b['ok'] else 'MISMATCH'}")
        else:
            say(f"BULK {n}: missing")
    for r in bad:
        say(f"bad row: {r}")
    say(f"CHECK crc: {'PASS' if crc_ok else 'FAIL'}")
    if not crc_ok:
        write(path, out)
        return 1

    idx = blocks["r6-index"]["data"]
    tr = blocks["r6-trials"]["data"]
    nrec = len(idx) // 16
    recs = [struct.unpack_from("<4I", idx, 16 * i) for i in range(nrec)]
    trials = [list(struct.unpack_from(f"<{N_TRIALS}I", tr, 4 * N_TRIALS * i)) for i in range(nrec)]
    if len(tr) != 4 * N_TRIALS * nrec:
        say(f"trial block size {len(tr)} != {4 * N_TRIALS * nrec}")
        write(path, out)
        return 1
    say(f"records {nrec}")

    # reach
    pools = {k: [t for r, ts in zip(recs, trials) if r[0] == k for t in ts] for k in KIND}
    d = {k: dist(pools[k]) for k in KIND}
    for k in KIND:
        say(f"reach {KIND[k]}: {fmt(d[k])}")
        say(f"reach {KIND[k]} hist (per-load count:trials) {hist(pools[k])}")
    reach_pos = d[0]["max"] < d[1]["min"]
    reach_ctl = d[2]["med"] + 1 >= d[1]["med"]
    say(f"reach: 0x4 max {d[0]['max']} < 0xC min {d[1]['min']}: {int(reach_pos)}; "
        f"control A,A+32 median {d[2]['med']} >= A median {d[1]['med']} (-1 count): {int(reach_ctl)}")
    bases = sorted({r[1] & 0x3FFFFFFF for r in recs if r[0] == 1})
    say(f"bases {len(bases)} (ARM phys): " + " ".join(f"{b:#x}" for b in bases))

    # sweep
    bits = sorted({r[3] for r in recs if r[0] == 3})
    pooled, pairmed, bmed = {}, {}, {}
    for b in bits:
        rs = [i for i, r in enumerate(recs) if r[0] == 3 and r[3] == b]
        pooled[b] = [t for i in rs for t in trials[i]]
        pairmed[b] = [sorted(trials[i])[N_TRIALS // 2] for i in rs]
        bmed[b] = dist(pooled[b])["med"]
    s = sorted(bmed.values())
    gap, cut = 0, 0
    for a, c in zip(s, s[1:]):
        if c - a > gap:
            gap, cut = c - a, (a + c + 1) // 2
    cls = {b: ("slow" if bmed[b] >= cut else "fast") for b in bits}
    say(f"classes: cut {cut} (x64) = {cut / N_LOADS:.2f} per load, largest gap between bit "
        f"medians {gap} (x64)")
    for b in bits:
        say(f"bit {b:2d} {cls[b]:4s} pairs {len(pairmed[b]):2d} {fmt(dist(pooled[b]))}")
        say(f"bit {b:2d} hist (per-load count:trials) {hist(pooled[b])}; pair medians "
            f"{min(pairmed[b])}..{max(pairmed[b])}")
    for b in range(5, 30):
        if b not in bits:
            say(f"bit {b:2d} unknown: no owned partner for any base")
    res = {}
    for c in ("fast", "slow"):
        cb = [b for b in bits if cls[b] == c]
        allt = [t for b in cb for t in pooled[b]]
        pm = [m for b in cb for m in pairmed[b]]
        res[c] = (cb, dist(allt) if allt else None, pm)
        say(f"{c} class bits {' '.join(map(str, cb))}")
        if allt:
            say(f"{c} class all trials: {fmt(dist(allt))}")
            say(f"{c} class hist (per-load count:trials) {hist(allt)}")
            say(f"{c} class pair medians {min(pm)}..{max(pm)} (x64)")
    f, sl = res["fast"], res["slow"]
    two = bool(f[0]) and bool(sl[0])
    sep_pairs = two and max(f[2]) < min(sl[2])
    sep_all = two and f[1]["max"] < sl[1]["min"]
    say(f"separation: pair medians fast max {max(f[2]) if two else '-'} < slow min "
        f"{min(sl[2]) if two else '-'}: {int(sep_pairs)}; all trials fast max "
        f"{f[1]['max'] if two else '-'} < slow min {sl[1]['min'] if two else '-'}: {int(sep_all)}")
    ok = reach_pos and reach_ctl and sep_pairs
    say(f"CHECK reach: {'PASS' if reach_pos and reach_ctl else 'FAIL'}")
    say(f"CHECK sweep: {'PASS' if sep_pairs else 'FAIL'} (two classes, pair medians separate)")
    say(f"VERDICT {'PASS' if ok else 'FAIL'}")
    write(path, out)
    return 0 if ok else 1


def write(path, out):
    m = re.search(r"(\d{8}-\d{6})\.log$", path)
    stamp = m.group(1) if m else "unknown"
    dst = os.path.join(os.path.dirname(path), f"R6-amap-sweep-{stamp}.log")
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out))
    print(f"wrote {dst}")


if __name__ == "__main__":
    sys.exit(main(sys.argv))
