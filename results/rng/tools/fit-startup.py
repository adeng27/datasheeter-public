#!/usr/bin/env python3
"""Fit start-up latency against the written warm-up count (rung R11).

    python3 -I code/tools/fit-startup.py ladder/results/R11-<a>.log [R11-<b>.log ...] \
        [--cold ladder/results/R12-*.log ladder/results/R13-*.log ...]

Re-enable series: the 'LAT reenable warm=<w> us=<t> ...' lines of the R11 logs
(code/tests/r11-startup.c, timing mode startup).  Cold series: the 'LAT cold'
and 'LAT reenable-cold' lines of R12/R13 logs (code/tests/r12-cold-w00000.c /
r13-cold-w40000.c, timing mode startup-cold).  A cold log counts only when
  - ladder/results/<TAG>-cold-receipt-<same stamp>.log exists, names that log
    and ends in VERDICT PASS, and
  - the log passes its rung's per-log controls: a CLK line with nonzero ARM and
    CORE rates at start and end, START with RBGEN=0 and count=0, READBACK cold
    with the warm field equal to the wanted value, exactly one LAT cold line;
otherwise it is listed as excluded with the reason.

Latency is the 1 MHz system timer value (us=) throughout; the cycle-counter
value (cycles=, converted with that log's CLK mean ccnt_per_us) is compared
against it as a cross-check.  Fit: latency_us = a + b * (0x100000 - w), least
squares over every re-enable trial.  Prints a, b, 1/b (counts per second),
each trial's residual, per-value mean residual, max |residual| and rms, then
per warm value and series count/min/median/max, and each cold trial's
residual against the re-enable fit.  Exits 1 when 0x0 or 0x40000 has fewer
than 3 counted cold trials (each from a distinct log).  No hardware access.
"""
import math
import os
import re
import statistics
import sys

FULL = 0x100000
NEED_COLD = {0x0: 3, 0x40000: 3}

LAT = re.compile(r"^LAT (reenable|reenable-cold|cold) warm=(0x[0-9a-f]+) us=(\d+) cycles=(\d+)")
CLK = re.compile(r"^CLK arm_hz=(\d+) core_hz=(\d+) ccnt_per_us=([\d.]+)/([\d.]+)/([\d.]+)")
START = re.compile(r"^START CTRL=(0x[0-9a-f]+) STATUS=(0x[0-9a-f]+) RBGEN=(\d+) count=(\d+)")
RB = re.compile(r"^READBACK cold STATUS=(0x[0-9a-f]+) warm=(0x[0-9a-f]+) \(want (0x[0-9a-f]+)\)")
STAMP = re.compile(r"^(R\d+)-(\d{8}-\d{6}(?:-\d+)?)\.log$")


def read(path):
    return open(path, encoding="utf-8", errors="replace").read().splitlines()


def clocks(lines):
    return [CLK.match(l) for l in lines if CLK.match(l)]


def trials(path, lines):
    clk = clocks(lines)
    per_us = float(clk[0].group(4)) if clk else 0.0
    out = []
    for l in lines:
        m = LAT.match(l)
        if m:
            us, cyc = int(m.group(3)), int(m.group(4))
            out.append({"log": os.path.basename(path), "kind": m.group(1),
                        "warm": int(m.group(2), 16), "us": us,
                        "ccnt_us": cyc / per_us if per_us else None})
    return out


def cold_ok(path, lines):
    """(ok, reason) for one R12/R13 log."""
    name = os.path.basename(path)
    m = STAMP.match(name)
    if not m:
        return False, "name is not <TAG>-<stamp>.log"
    tag, stamp = m.groups()
    rc = os.path.join(os.path.dirname(path), f"{tag}-cold-receipt-{stamp}.log")
    if not os.path.exists(rc):
        return False, "no cold receipt " + os.path.basename(rc)
    rl = read(rc)
    if not rl or not rl[0].rstrip().endswith("for " + name):
        return False, os.path.basename(rc) + " does not name this log"
    if not any(l.strip() == "VERDICT PASS" for l in rl[-3:]):
        return False, os.path.basename(rc) + " does not read VERDICT PASS"
    clk = clocks(lines)
    if len(clk) < 2 or not all(int(c.group(1)) and int(c.group(2)) for c in clk):
        return False, "CLK line missing at start or end, or a zero rate"
    st = [START.match(l) for l in lines if START.match(l)]
    if len(st) != 1 or st[0].group(3) != "0" or st[0].group(4) != "0":
        return False, "start control failed (RBGEN set or count nonzero)"
    rb = [RB.match(l) for l in lines if RB.match(l)]
    if len(rb) != 1 or int(rb[0].group(2), 16) != int(rb[0].group(3), 16):
        return False, "warm read-back missing or wrong"
    if sum(1 for l in lines if l.startswith("LAT cold ")) != 1:
        return False, "not exactly one LAT cold line"
    return True, os.path.basename(rc) + " VERDICT PASS"


def median(v):
    return statistics.median(v) if v else float("nan")


def main(argv):
    if "--cold" in argv:
        i = argv.index("--cold")
        r11, cold = argv[1:i], argv[i + 1:]
    else:
        r11, cold = argv[1:], []
    if not r11:
        sys.exit(__doc__)

    print("# fit-startup.py: start-up latency vs written warm-up count")
    print("## inputs")
    ree = []
    for p in r11:
        lines = read(p)
        t = [x for x in trials(p, lines) if x["kind"] == "reenable"]
        clk = clocks(lines)
        print(f"R11 {os.path.basename(p)}: {len(t)} reenable trials; CLK lines {len(clk)}: "
              + "; ".join(f"arm {c.group(1)} core {c.group(2)} ccnt/us {c.group(4)}" for c in clk))
        ree += t
    cold_tr = []
    for p in cold:
        lines = read(p)
        ok, why = cold_ok(p, lines)
        print(f"{'COUNTED ' if ok else 'EXCLUDED'} {os.path.basename(p)}: {why}")
        if ok:
            cold_tr += trials(p, lines)
    if not ree:
        print("no re-enable trials")
        return 1

    xs = [FULL - t["warm"] for t in ree]
    ys = [t["us"] for t in ree]
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    a = my - b * mx

    def fit(w):
        return a + b * (FULL - w)

    print("\n## re-enable fit: latency_us = a + b * (0x100000 - warm)")
    print(f"n={n} a={a:.2f} us b={b:.6f} us/count 1/b={1e6 / b:.1f} counts/s")
    print("\n### per-trial residuals (us)")
    for t in ree:
        t["res"] = t["us"] - fit(t["warm"])
        print(f"{t['log']} warm=0x{t['warm']:x} us={t['us']} fit={fit(t['warm']):.1f} "
              f"res={t['res']:+.1f}")
    res = [t["res"] for t in ree]
    print("\n### per-value mean residual (us)")
    for w in sorted({t["warm"] for t in ree}):
        r = [t["res"] for t in ree if t["warm"] == w]
        print(f"warm=0x{w:x} n={len(r)} mean_res={sum(r) / len(r):+.1f} "
              f"min_res={min(r):+.1f} max_res={max(r):+.1f}")
    print(f"max|res|={max(abs(r) for r in res):.1f} us rms={math.sqrt(sum(r * r for r in res) / n):.1f} us")
    d = [abs(t["us"] - t["ccnt_us"]) for t in ree + cold_tr if t["ccnt_us"] is not None]
    if d:
        print(f"cross-check: max |system timer - cycle counter| = {max(d):.1f} us over {len(d)} trials")

    print("\n## latency per warm value and series (us): count min median max")
    print("| series | log | warm | count | min | median | max |")
    print("|---|---|---|---|---|---|---|")
    groups = {}
    for t in ree + cold_tr:
        groups.setdefault((t["kind"], t["log"], t["warm"]), []).append(t["us"])
    for (k, lg, w), v in sorted(groups.items(), key=lambda g: (g[0][0], g[0][2], g[0][1])):
        print(f"| {k} | {lg} | 0x{w:x} | {len(v)} | {min(v)} | {median(v):.0f} | {max(v)} |")
    for k in ("reenable", "cold", "reenable-cold"):
        for w in sorted({t["warm"] for t in ree + cold_tr if t["kind"] == k}):
            v = [t["us"] for t in ree + cold_tr if t["kind"] == k and t["warm"] == w]
            print(f"ALL {k} warm=0x{w:x} count={len(v)} min={min(v)} median={median(v):.0f} max={max(v)}")

    print("\n## cold trials against the re-enable fit")
    print("| log | warm | latency us | fit us | residual us |")
    print("|---|---|---|---|---|")
    ok = True
    for t in sorted(cold_tr, key=lambda t: (t["warm"], t["log"])):
        if t["kind"] == "cold":
            print(f"| {t['log']} | 0x{t['warm']:x} | {t['us']} | {fit(t['warm']):.1f} | "
                  f"{t['us'] - fit(t['warm']):+.1f} |")
    for k in ("cold", "reenable-cold"):
        for w in sorted({t["warm"] for t in cold_tr if t["kind"] == k}):
            r = [t["us"] - fit(w) for t in cold_tr if t["kind"] == k and t["warm"] == w]
            print(f"RES {k} warm=0x{w:x} n={len(r)} mean_res={sum(r) / len(r):+.1f} "
                  f"max|res|={max(abs(x) for x in r):.1f}")
    for w, need in NEED_COLD.items():
        logs = {t["log"] for t in cold_tr if t["kind"] == "cold" and t["warm"] == w}
        good = len(logs) >= need
        ok &= good
        print(f"COLD warm=0x{w:x}: {len(logs)} counted cold trials from distinct logs "
              f"(need {need}): {'ok' if good else 'TOO FEW'}")
    print("RESULT", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
