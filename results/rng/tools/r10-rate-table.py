#!/usr/bin/env python3
"""Make the datasheet's 'Output rate' table and histograms from an R10 log.

    python3 -I code/tools/r10-rate-table.py ladder/results/R10-<time>.log

Reads the RATE, IVL, HIST, CLK and NOSRC lines that code/tests/r10-rate.c
(timing mode rate) prints and writes Markdown to stdout: one table row per
setting and, per setting, the 64-bin histogram of resolved inter-word
intervals (bin lower edge in cycles and ns, count) with its overflow bin.
Checks that every setting's histogram sums to its resolved count.  No
hardware access.
"""
import os
import re
import sys


def ns(cyc, hz):
    return cyc * 1e9 / hz


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    log = os.path.splitext(os.path.basename(path))[0]
    lines = open(path, encoding="utf-8", errors="replace").read().splitlines()

    clk = [l for l in lines if l.startswith("CLK ")]
    if len(clk) < 2:
        sys.exit("need CLK lines at start and end")
    m = re.search(r"arm_hz=(\d+) core_hz=(\d+) ccnt_per_us=([\d.]+)/([\d.]+)/([\d.]+)", clk[0])
    arm, core = int(m.group(1)), int(m.group(2))
    hz = float(m.group(4)) * 1e6

    s = {}
    for l in lines:
        m = re.match(r"RATE s(\d) ctrl=(0x[0-9a-f]+) ctrl_rb=(0x[0-9a-f]+) words=(\d+) dur_us=(\d+) "
                     r"wps_all=(\d+)", l)
        if m:
            d = s.setdefault(int(m.group(1)), {"bins": {}})
            d.update(ctrl=m.group(2), rb=m.group(3), words=int(m.group(4)), dur=int(m.group(5)),
                     wps=int(m.group(6)))
        m = re.match(r"RATE s(\d) resolved=(\d+) backlog_events=(\d+) backlog_words=(\d+) "
                     r"unbracketed=(\d+)", l)
        if m:
            s[int(m.group(1))].update(res=int(m.group(2)), blev=int(m.group(3)),
                                      blw=int(m.group(4)), unbr=int(m.group(5)))
        m = re.match(r"RATE s(\d) wps_all=\d+ wps_resolved=(\d+) diff_ppm=(\d+)", l)
        if m:
            s[int(m.group(1))].update(wres=int(m.group(2)), ppm=int(m.group(3)))
        m = re.match(r"IVL s(\d) cycles min/median/max (\d+)/(\d+)/(\d+)", l)
        if m:
            s[int(m.group(1))].update(ivl=tuple(int(m.group(i)) for i in (2, 3, 4)))
        m = re.match(r"HIST s(\d) origin_cyc=(\d+) bin_width_cyc=(\d+)", l)
        if m:
            s[int(m.group(1))].update(origin=int(m.group(2)), width=int(m.group(3)))
        m = re.match(r"HIST s(\d) bin (\d+) lo_cyc \d+: ([\d ]+)$", l)
        if m:
            for k, c in enumerate(m.group(3).split()):
                s[int(m.group(1))]["bins"][int(m.group(2)) + k] = int(c)
        m = re.match(r"HIST s(\d) overflow (\d+)", l)
        if m:
            s[int(m.group(1))].update(over=int(m.group(2)))
    nosrc = [l for l in lines if l.startswith("NOSRC ")]

    out = []
    out.append(f"ARM {arm / 1e6:g} MHz, CORE {core / 1e6:g} MHz (GET_CLOCK_RATE, start and end); "
               f"cycle counter {hz / 1e6:.3f} counts/µs (mean of 10 × 100 ms windows against "
               f"the 1 MHz system timer). Log `{log}`.")
    out.append("")
    out.append("| CTRL | words/s (all words) | words/s (resolved only) | words read | resolved "
               "intervals | backlog events (words) | min / median / max interval | ARM / CORE | "
               "Evidence | Reproduce |")
    out.append("|---|---|---|---|---|---|---|---|---|---|")
    bad = 0
    for i in sorted(s):
        d = s[i]
        mn, med, mx = d["ivl"]
        hsum = sum(d["bins"].values()) + d["over"]
        if hsum != d["res"] or len(d["bins"]) != 64:
            bad += 1
        out.append(
            f"| {d['ctrl']} | {d['wps']} | {d['wres']} ({d['ppm']} ppm) | {d['words']} in "
            f"{d['dur'] / 1e6:.3f} s | {d['res']} | {d['blev']} ({d['blw']}) | "
            f"{ns(mn, hz) / 1e3:.3f} / {ns(med, hz) / 1e3:.3f} / {ns(mx, hz) / 1e3:.3f} µs "
            f"({mn} / {med} / {mx} cycles) | {arm // 1000000} / {core // 1000000} MHz | "
            f"`{log}` RATE/IVL/HIST s{i} | `code/tests/r10-rate.c` mode rate |")
    for l in nosrc:
        m = re.search(r"ctrl=(0x[0-9a-f]+) .*words_in_5s=(\d+)", l)
        out.append(f"| {m.group(1)} (SEL=1 SRC=0) | {m.group(2)} words in a 5 s window | — | — | — "
                   f"| — | — | {arm // 1000000} / {core // 1000000} MHz | `{log}` NOSRC | "
                   f"`code/tests/r10-rate.c` mode rate |")
    out.append("")
    out.append("Histograms of the resolved intervals (64 bins from the minimum, bin width chosen "
               "so the bins reach the 99.9th percentile, plus an overflow bin). Each line: bin "
               "lower edge in µs, then the 8 counts of that line's bins.")
    for i in sorted(s):
        d = s[i]
        w = d["width"]
        out.append("")
        out.append(f"CTRL {d['ctrl']}: origin {d['origin']} cycles, bin width {w} cycles "
                   f"({ns(w, hz):.1f} ns), overflow {d['over']}, sum "
                   f"{sum(d['bins'].values()) + d['over']}")
        out.append("")
        out.append("```")
        for b in range(0, 64, 8):
            lo = ns(d["origin"] + b * w, hz) / 1e3
            out.append(f"{lo:10.3f} µs  " + " ".join(f"{d['bins'][b + k]:6d}" for k in range(8)))
        out.append(f"  overflow  {d['over']:6d}")
        out.append("```")
    print("\n".join(out))
    if bad:
        sys.exit(f"{bad} setting(s): histogram sum != resolved count")


if __name__ == "__main__":
    main()
