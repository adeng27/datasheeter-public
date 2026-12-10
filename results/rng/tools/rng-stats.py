#!/usr/bin/env python3
"""Statistics of captured RNG output (R14.stats).

    python3 -I code/tools/rng-stats.py ladder/results/R14-capture/rng-cold.bin [INPUT ...]
    python3 -I code/tools/rng-stats.py --self-test

An INPUT is a file, or a directory whose r14-b*.bin blocks are concatenated
in name order (one capture's own bytes, as code/tools/rng-capture.py leaves
them in ladder/results/R14-capture/<log-stem>/).  Given rng-cold.bin alone,
the capture directories next to it (R14-*/) are added automatically.  Output
goes to stdout and to ladder/results/R14-stats-<stamp>.log.

Conventions: the file is the 32-bit words as read, little-endian, so byte k of
word i is file byte 4i+k and word bit j is bit j%8 of byte j//8.  The bit
stream (runs test, bit MCV, compression estimate) is the file's bytes in order,
most significant bit of each byte first.

Statistics (no pass/fail threshold is applied to RNG data; the numbers are
reported):
  - ones fraction of each of the 32 word bit positions, overall ones fraction,
    and their z-scores against 1/2;
  - byte-frequency chi-square (255 degrees of freedom) and its upper-tail
    p-value;
  - serial correlation coefficient of the bytes (ent's definition, cyclic),
    lag-1 correlation coefficient of the 32-bit words (cyclic);
  - NIST SP 800-22 section 2.3 runs test on the bit stream (V_obs, p-value);
  - NIST SP 800-90B section 6.3.1 most-common-value min-entropy estimate for
    bits (per bit) and for 8-bit symbols (per byte and per bit);
  - NIST SP 800-90B section 6.3.4 compression estimate on the bit stream
    (b = 6, d = 1000), per bit.  G(z) is summed exactly for u, t <= 4096 and
    over geometric chunks (ratio 1.0005, log2 and counts at the chunk middle)
    beyond: the tail terms carry (1 - z)^u, so this changes the estimate by far
    less than its last printed digit;
  - zlib (level 9) and lzma (preset 9) compressed sizes and ratios;
  - whether ent and dieharder are on PATH (they are only reported).

--self-test computes the same statistics on three generated 1 MiB inputs
(zero bytes; a repeating byte counter 0..255; seeded independent bits with
P(1) = 0.75, each bit the OR of two seeded fair bits) and fails unless the
zero input gives an MCV estimate of 0 bits per bit, the counter input gives
byte chi-square 0 and a byte serial correlation coefficient above 0.9, and
the P(1) = 0.75 input gives an overall ones fraction within 3 standard errors
of 0.75 and a bit MCV estimate below -log2(0.75).
Standard library only; no hardware access.
"""
import array
import collections
import datetime
import glob
import hashlib
import lzma
import math
import os
import random
import shutil
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
DEV = os.path.normpath(os.path.join(HERE, "..", ".."))
RESULTS = os.path.join(DEV, "ladder", "results")

POP = [bin(b).count("1") for b in range(256)]
TRANS = [bin((b ^ (b >> 1)) & 0x7F).count("1") for b in range(256)]  # transitions inside a byte


# ---------------------------------------------------------------- special functions
def gammq(a, x):
    """Regularized upper incomplete gamma Q(a, x) (Numerical Recipes 6.2)."""
    if x <= 0:
        return 1.0
    gln = math.lgamma(a)
    if x < a + 1:
        ap, s, d = a, 1.0 / a, 1.0 / a
        for _ in range(100000):
            ap += 1
            d *= x / ap
            s += d
            if abs(d) < abs(s) * 1e-15:
                break
        return max(0.0, 1.0 - s * math.exp(-x + a * math.log(x) - gln))
    b = x + 1 - a
    c, d = 1e300, 1 / b
    h = d
    for i in range(1, 100000):
        an = -i * (i - a)
        b += 2
        d = an * d + b
        d = 1e-300 if abs(d) < 1e-300 else d
        c = b + an / c
        c = 1e-300 if abs(c) < 1e-300 else c
        d = 1 / d
        de = d * c
        h *= de
        if abs(de - 1) < 1e-15:
            break
    return math.exp(-x + a * math.log(x) - gln) * h


# ---------------------------------------------------------------- SP 800-90B
def mcv(count_max, n):
    """SP 800-90B 6.3.1: (p_hat, p_u, min-entropy per symbol)."""
    p = count_max / n
    pu = min(1.0, p + 2.576 * math.sqrt(p * (1 - p) / (n - 1)))
    return p, pu, -math.log2(pu) + 0.0  # + 0.0: print 0, not -0


def blocks6(data):
    """The bit stream (MSB first) as 6-bit blocks: 3 bytes -> 4 blocks."""
    n = len(data) // 3 * 3
    out = array.array("B", bytes(4 * (n // 3)))
    j = 0
    for i in range(0, n, 3):
        v = (data[i] << 16) | (data[i + 1] << 8) | data[i + 2]
        out[j] = v >> 18
        out[j + 1] = (v >> 12) & 63
        out[j + 2] = (v >> 6) & 63
        out[j + 3] = v & 63
        j += 4
    return out


def _chunks(lo, hi):
    """Exact points lo..min(hi, 4096), then geometric chunks [a, b] up to hi."""
    u = lo
    while u <= hi and u <= 4096:
        yield u, u
        u += 1
    while u <= hi:
        b = min(hi, max(u, int(u * 1.0005)))
        yield u, b
        u = b + 1


def _geo(r, a, b):
    """sum_{u=a}^{b} r^(u-1)."""
    if r == 1.0:
        return float(b - a + 1)
    if r == 0.0:
        return 1.0 if a == 1 else 0.0
    return (r ** (a - 1) - r ** b) / (1 - r)


def compression_G(z, d, nu):
    """SP 800-90B 6.3.4 G(z) = 1/(nu-d) sum_{t=d+1}^{nu} sum_{u=1}^{t} log2(u) F(z,t,u)."""
    if z <= 0:
        return 0.0
    r = 1 - z
    tot = 0.0
    # u < t terms: log2(u) z^2 r^(u-1), counted for every t in (max(d, u), nu]
    for a, b in _chunks(1, nu - 1):
        m = (a + b) / 2
        cnt = nu - max(d, m)
        if cnt <= 0:
            break
        g = _geo(r, a, b)
        if g < 1e-300 and a > 4096:
            break
        tot += math.log2(m) * z * z * g * cnt
    # u = t terms: log2(t) z r^(t-1), t in d+1..nu
    for a, b in _chunks(d + 1, nu):
        g = _geo(r, a, b)
        if g < 1e-300 and a > 4096:
            break
        tot += math.log2((a + b) / 2) * z * g
    return tot / (nu - d)


def compression(data, b=6, d=1000):
    """SP 800-90B 6.3.4 on the bit stream: dict with X-bar, sigma, p, H per bit."""
    s = blocks6(data)
    nu = len(s)
    last = [0] * 64
    for i in range(d):
        last[s[i]] = i + 1
    log2 = math.log2
    sx = sxx = 0.0
    for i in range(d, nu):
        v = s[i]
        t = i + 1
        D = t - last[v] if last[v] else t
        last[v] = t
        l = log2(D)
        sx += l
        sxx += l * l
    n = nu - d
    xbar = sx / n
    var = max(0.0, sxx / (n - 1) - xbar * xbar)
    sigma = 0.5907 * math.sqrt(var)
    xlow = xbar - 2.576 * sigma / math.sqrt(n)
    k = (1 << b) - 1

    def E(p):
        return compression_G(p, d, nu) + k * compression_G((1 - p) / k, d, nu)

    lo, hi = 2.0 ** -b, 1.0
    if E(lo) < xlow:
        p, found = lo, False
    else:
        found = True
        for _ in range(50):
            mid = (lo + hi) / 2
            if E(mid) > xlow:
                lo = mid
            else:
                hi = mid
        p = (lo + hi) / 2
    return {"nu": nu, "xbar": xbar, "sigma": sigma, "xlow": xlow, "p": p, "found": found,
            "h_bit": -math.log2(p) / b + 0.0}


# ---------------------------------------------------------------- all statistics
def corr(xs, n, s1, s2):
    """Cyclic lag-1 correlation from sum x_i x_{i+1} = xs, sum x = s1, sum x^2 = s2."""
    den = n * s2 - s1 * s1
    return None if den == 0 else (n * xs - s1 * s1) / den


def stats(data, say):
    n = len(data)
    nbits = 8 * n
    say(f"  bytes {n} ({n // 4} words), sha256 {hashlib.sha256(data).hexdigest()}")
    if n < 8 or n % 4:
        say("  too short or not whole words")
        return {}
    res = {}
    cnt = collections.Counter(data)
    counts = [cnt.get(v, 0) for v in range(256)]

    # per-bit-position ones fraction of the 32-bit words (little-endian)
    nw = n // 4
    se_w = math.sqrt(0.25 / nw)
    say("  word bit position: ones fraction (z vs 1/2)")
    row = []
    for k in range(4):
        lane = collections.Counter(data[k::4])
        for j in range(8):
            ones = sum(c for v, c in lane.items() if v >> j & 1)
            f = ones / nw
            row.append(f"b{8 * k + j:02d} {f:.6f} ({(f - 0.5) / se_w:+.2f})")
    for i in range(0, 32, 4):
        say("    " + "  ".join(row[i:i + 4]))
    ones = sum(POP[v] * c for v, c in enumerate(counts))
    f1 = ones / nbits
    res["ones"] = f1
    res["ones_se"] = math.sqrt(0.25 / nbits)
    say(f"  overall ones fraction {f1:.7f} over {nbits} bits, z vs 1/2 {(f1 - 0.5) / res['ones_se']:+.3f}"
        f" (SE at 1/2 {res['ones_se']:.2e})")

    # byte chi-square
    e = n / 256
    chi = sum((c - e) ** 2 / e for c in counts)
    res["chi"] = chi
    say(f"  byte chi-square {chi:.3f} (255 dof), upper-tail p {gammq(127.5, chi / 2):.4f}; "
        f"byte counts min {min(counts)} max {max(counts)} expected {e:.1f}")
    mean = sum(v * c for v, c in enumerate(counts)) / n
    say(f"  byte arithmetic mean {mean:.5f} (127.5 for uniform bytes)")

    # serial correlation (ent: cyclic, x_n paired with x_1)
    s1 = sum(v * c for v, c in enumerate(counts))
    s2 = sum(v * v * c for v, c in enumerate(counts))
    xs = sum(map(int.__mul__, data[:-1], data[1:])) + data[-1] * data[0]
    sc = corr(xs, n, s1, s2)
    res["serial"] = sc
    say(f"  byte serial correlation coefficient (ent, cyclic) "
        + ("undefined (constant input)" if sc is None else f"{sc:+.6f}"))
    w = array.array("I")
    w.frombytes(data)
    if sys.byteorder != "little":
        w.byteswap()
    wl = w.tolist()
    ws1 = sum(wl)
    ws2 = sum(x * x for x in wl)
    wxs = sum(map(int.__mul__, wl[:-1], wl[1:])) + wl[-1] * wl[0]
    wc = corr(wxs, nw, ws1, ws2)
    say(f"  32-bit word lag-1 correlation coefficient (cyclic) "
        + ("undefined (constant input)" if wc is None else f"{wc:+.6f}"))

    # SP 800-22 runs test
    pi = f1
    if abs(pi - 0.5) >= 2 / math.sqrt(nbits):
        say(f"  SP 800-22 runs test: not applicable (prerequisite |pi - 1/2| < 2/sqrt(n) fails, pi {pi:.6f})")
        res["runs_p"] = None
    else:
        inner = sum(TRANS[v] * c for v, c in enumerate(counts))
        lsb = data[:-1].translate(bytes(b & 1 for b in range(256)))
        msb = data[1:].translate(bytes(b >> 7 for b in range(256)))
        between = (int.from_bytes(lsb, "big") ^ int.from_bytes(msb, "big")).bit_count()
        vobs = 1 + inner + between
        num = abs(vobs - 2 * nbits * pi * (1 - pi))
        p = math.erfc(num / (2 * math.sqrt(2 * nbits) * pi * (1 - pi)))
        res["runs_p"] = p
        say(f"  SP 800-22 runs test: V_obs {vobs} (expected {2 * nbits * pi * (1 - pi) + 0:.1f}), p {p:.4f}")

    # SP 800-90B MCV
    pb, pub, hb = mcv(max(ones, nbits - ones), nbits)
    res["mcv_bit"] = hb
    say(f"  SP 800-90B 6.3.1 MCV, bits: p_hat {pb:.7f} p_u {pub:.7f} -> {hb:.6f} bits per bit")
    pB, puB, hB = mcv(max(counts), n)
    say(f"  SP 800-90B 6.3.1 MCV, 8-bit symbols: p_hat {pB:.7f} p_u {puB:.7f} -> {hB:.4f} bits per byte"
        f" ({hB / 8:.6f} per bit)")

    # SP 800-90B compression estimate
    c = compression(data)
    res["comp_bit"] = c["h_bit"]
    say(f"  SP 800-90B 6.3.4 compression (b=6, d=1000), bits: {c['nu']} blocks, X-bar {c['xbar']:.5f}"
        f" sigma {c['sigma']:.5f} X-bar' {c['xlow']:.5f}, p {c['p']:.6f}"
        + ("" if c["found"] else " (no solution: p = 2^-6)")
        + f" -> {c['h_bit']:.6f} bits per bit")

    # general-purpose compressors
    zl = len(zlib.compress(data, 9))
    lz = len(lzma.compress(data, preset=9))
    say(f"  zlib -9 {zl} bytes (ratio {zl / n:.5f}), lzma -9 {lz} bytes (ratio {lz / n:.5f})")
    return res


def load(path):
    if os.path.isdir(path):
        parts = sorted(glob.glob(os.path.join(path, "r14-b*.bin")))
        parts = [p for p in parts if not p.endswith(".bad.bin")]
        return b"".join(open(p, "rb").read() for p in parts), f"{len(parts)} blocks"
    return open(path, "rb").read(), "file"


def selftest(say):
    rng = random.Random(75)
    N = 1 << 20
    a, b = rng.randbytes(N), rng.randbytes(N)
    p75 = (int.from_bytes(a, "big") | int.from_bytes(b, "big")).to_bytes(N, "big")
    inputs = [("zero bytes", bytes(N)), ("byte counter 0..255", bytes(range(256)) * (N // 256)),
              ("independent bits P(1)=0.75 (seed 75)", p75)]
    res = {}
    for name, d in inputs:
        say(f"input: {name}")
        res[name] = stats(d, say)
    z, c, q = (res[n] for n, _ in inputs)
    checks = [
        ("zero: MCV 0 bits per bit", z["mcv_bit"] == 0, f"{z['mcv_bit']}"),
        ("counter: byte chi-square 0", c["chi"] == 0, f"{c['chi']}"),
        ("counter: serial correlation > 0.9", c["serial"] is not None and c["serial"] > 0.9,
         f"{c['serial']}"),
        ("P(1)=0.75: ones within 3 SE of 0.75",
         abs(q["ones"] - 0.75) <= 3 * math.sqrt(0.75 * 0.25 / (8 * N)),
         f"{q['ones']:.6f} (SE {math.sqrt(0.75 * 0.25 / (8 * N)):.2e})"),
        ("P(1)=0.75: bit MCV < -log2(0.75)", q["mcv_bit"] < -math.log2(0.75),
         f"{q['mcv_bit']:.6f} < {-math.log2(0.75):.6f}"),
    ]
    ok = True
    for name, good, val in checks:
        say(f"SELFTEST {name}: {val}: {'ok' if good else 'BAD'}")
        ok &= good
    say(f"SELFTEST {'PASS' if ok else 'FAIL'}")
    return ok


def main(argv):
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    lines = []

    def say(s):
        print(s, flush=True)
        lines.append(s)

    if argv[1:] == ["--self-test"]:
        say(f"rng-stats.py self-test, {stamp}")
        ok = selftest(say)
        out = os.path.join(RESULTS, f"R14-stats-selftest-{stamp}.log")
        open(out, "w").write("\n".join(lines) + "\n")
        print(f"log: {os.path.relpath(out, DEV)}")
        return 0 if ok else 1
    ins = argv[1:]
    if not ins or any(a.startswith("-") for a in ins):
        print(__doc__)
        return 2
    if len(ins) == 1 and os.path.basename(ins[0]) == "rng-cold.bin":
        ins += sorted(p for p in glob.glob(os.path.join(os.path.dirname(ins[0]), "R14-*"))
                      if os.path.isdir(p))
    say(f"R14 statistics (rng-stats.py), {stamp}")
    say("byte order: 32-bit words as read, little-endian; bit stream MSB first per byte")
    say(f"ent on PATH: {shutil.which('ent') or 'no'}; dieharder on PATH: {shutil.which('dieharder') or 'no'}")
    for p in ins:
        data, kind = load(p)
        say(f"input: {os.path.relpath(os.path.abspath(p), DEV)} ({kind})")
        stats(data, say)
    out = os.path.join(RESULTS, f"R14-stats-{stamp}.log")
    open(out, "w").write("\n".join(lines) + "\n")
    print(f"log: {os.path.relpath(out, DEV)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
