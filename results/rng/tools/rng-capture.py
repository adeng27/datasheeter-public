#!/usr/bin/env python3
"""Decode the R14 cold captures into one binary file (R14.transfer).

    python3 -I code/tools/rng-capture.py ladder/results/R14-<stamp>.log ...
    python3 -I code/tools/rng-capture.py --self-test [ladder/results/R14-<stamp>.log]

For each R14 log (code/tests/r14-capture.c), in the order given:
  - the log counts only with ladder/results/R14-cold-receipt-<same stamp>.log
    naming it and ending in VERDICT PASS (code/tools/cold-receipt.py);
  - datasheeter/method/rx-bulk.py decodes it into
    ladder/results/R14-capture/<log-stem>/ (cleared first); a block is taken
    only if rx-bulk wrote <name>.bin (every row CRC and the block CRC good) and
    its size and CRC-32 equal the log's BULK END line;
  - the log's taken blocks, concatenated in block order, must have the CRC-32
    and word count of its 'R14 DONE words=<n> crc32=<crc>' line.  That check
    only applies when every block was taken.
Taken blocks of counted logs are concatenated, in log order then block order,
into ladder/results/R14-capture/rng-cold.bin (32-bit words as read, little-
endian).  A damaged block is reported and left out of the file and the total.
The transfer report goes to ladder/results/R14-transfer-<stamp>.log with the
per-block bytes and CRCs, the totals and the sha256 of rng-cold.bin.

Exit 0 only if every log counted, rx-bulk exited 0 on each, every block was
taken and every DONE CRC matched.

--self-test works on a copy of the given R14 log (or, with no log, a
synthetic 3-block log) in a temporary directory: it checks
that the clean copy gives every block and a matching DONE CRC, then corrupts
one hex digit of one BULK ROW in a copy and checks that exactly that block is
reported damaged and left out of the total.  No hardware access; standard
library only.
"""
import datetime
import hashlib
import os
import random
import re
import shutil
import subprocess
import sys
import tempfile
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
DEV = os.path.normpath(os.path.join(HERE, "..", ".."))
ROOT = os.path.normpath(os.path.join(DEV, ".."))
RESULTS = os.path.join(DEV, "ladder", "results")
RX_BULK = os.path.join(ROOT, "datasheeter", "method", "rx-bulk.py")

BEGIN = re.compile(r"^BULK BEGIN name=(\S+) bytes=(\d+)\s*$")
END = re.compile(r"^BULK END name=(\S+) rows=(\d+) bytes=(\d+) crc=([0-9a-fA-F]{1,8})\s*$")
DONE = re.compile(r"^R14 DONE words=(\d+) crc32=(0x[0-9a-fA-F]+)\s*$")
STAMP = re.compile(r"^R14-(\d{8}-\d{6})\.log$")


def crc(b):
    return zlib.crc32(b) & 0xFFFFFFFF


def receipt_ok(log):
    """(ok, why): the log's cold receipt names it and reads VERDICT PASS."""
    base = os.path.basename(log)
    m = STAMP.match(base)
    if not m:
        return False, "name is not R14-<stamp>.log"
    rc = os.path.join(os.path.dirname(os.path.abspath(log)), f"R14-cold-receipt-{m[1]}.log")
    if not os.path.exists(rc):
        return False, "no cold receipt " + os.path.basename(rc)
    lines = open(rc, errors="replace").read().splitlines()
    if not lines or base not in lines[0]:
        return False, os.path.basename(rc) + " does not name " + base
    if lines[-1].strip() != "VERDICT PASS":
        return False, os.path.basename(rc) + " does not end in VERDICT PASS"
    return True, os.path.basename(rc) + " VERDICT PASS"


def one_log(log, outdir, say):
    """Decode one log.  Returns (taken [(name, bytes)], clean)."""
    lines = open(log, errors="replace").read().splitlines()
    blocks, ends, done = [], {}, None
    for l in lines:
        l = l.strip()
        m = BEGIN.match(l)
        if m:
            blocks.append((m[1], int(m[2])))
        m = END.match(l)
        if m:
            ends[m[1]] = (int(m[3]), int(m[4], 16))
        m = DONE.match(l)
        if m:
            done = (int(m[1]), int(m[2], 16))
    if os.path.isdir(outdir):
        shutil.rmtree(outdir)
    os.makedirs(outdir)
    p = subprocess.run([sys.executable, "-I", RX_BULK, log, "--out", outdir],
                       capture_output=True, text=True)
    for l in p.stdout.splitlines():
        say("  rx-bulk: " + l)
    for l in p.stderr.splitlines():
        say("  rx-bulk stderr: " + l)
    say(f"  rx-bulk.py exit {p.returncode}")
    clean = p.returncode == 0
    say(f"  BULK blocks in log: {len(blocks)}; R14 DONE: "
        + (f"words={done[0]} crc32={done[1]:#010x}" if done else "missing"))
    if not done or not blocks:
        clean = False
    taken = []
    for name, n in blocks:
        path = os.path.join(outdir, name + ".bin")
        if not os.path.exists(path):
            say(f"  block {name}: DAMAGED (rx-bulk wrote no clean file), left out")
            clean = False
            continue
        data = open(path, "rb").read()
        c = crc(data)
        end = ends.get(name)
        if not end or len(data) != n or end != (len(data), c):
            say(f"  block {name}: DAMAGED ({len(data)} bytes crc {c:#010x} vs END {end}), left out")
            clean = False
            continue
        say(f"  block {name}: taken, {len(data)} bytes, crc32 {c:#010x} = BULK END crc")
        taken.append((name, data))
    if done and len(taken) == len(blocks) and blocks:
        whole = b"".join(d for _, d in taken)
        c = crc(whole)
        ok = c == done[1] and len(whole) == 4 * done[0]
        say(f"  concatenation: {len(whole)} bytes ({len(whole) // 4} words), crc32 {c:#010x}; "
            f"R14 DONE words={done[0]} crc32={done[1]:#010x}: {'MATCH' if ok else 'MISMATCH'}")
        clean &= ok
    else:
        say("  concatenation vs R14 DONE: not checkable (missing blocks or DONE line)")
    return taken, clean


def run(logs, capdir, report, need_receipt=True):
    """Returns (exit code, total bytes, list of report lines)."""
    out = []
    say = out.append
    say(f"R14 transfer report (rng-capture.py), {datetime.datetime.now():%Y-%m-%d %H:%M:%S}")
    say(f"logs: {[os.path.basename(l) for l in logs]}")
    allok = bool(logs)
    data = []
    for log in logs:
        say(f"log {os.path.basename(log)}")
        if need_receipt:
            ok, why = receipt_ok(log)
            say(f"  cold receipt: {why}")
            if not ok:
                say("  SKIPPED: no PASS cold receipt")
                allok = False
                continue
        stem = os.path.splitext(os.path.basename(log))[0]
        taken, clean = one_log(log, os.path.join(capdir, stem), say)
        allok &= clean
        n = sum(len(d) for _, d in taken)
        say(f"  log {'CLEAN' if clean else 'DAMAGED'}: {len(taken)} blocks taken, {n} bytes")
        data += [d for _, d in taken]
    blob = b"".join(data)
    os.makedirs(capdir, exist_ok=True)
    binpath = os.path.join(capdir, "rng-cold.bin")
    with open(binpath, "wb") as f:
        f.write(blob)
    say(f"total taken: {len(blob)} bytes ({len(blob) // 4} words) -> "
        f"{os.path.relpath(binpath, DEV)}")
    say(f"sha256 {hashlib.sha256(blob).hexdigest()}  rng-cold.bin")
    say(f"at least 8388608 bytes: {len(blob) >= 8388608}")
    say(f"RESULT {'PASS' if allok else 'FAIL'}")
    if report:
        with open(report, "w") as f:
            f.write("\n".join(out) + "\n")
    return (0 if allok else 1), len(blob), out


def synth_log(path, nblocks, blk, seed):
    rng = random.Random(seed)
    whole = bytes(rng.getrandbits(8) for _ in range(nblocks * blk))
    L = ["R14 capture: synthetic (rng-capture.py self-test)"]
    for b in range(nblocks):
        d = whole[b * blk:(b + 1) * blk]
        name = f"r14-b{b:02d}"
        L.append(f"BULK BEGIN name={name} bytes={len(d)}")
        rows = [d[i:i + 64] for i in range(0, len(d), 64)]
        L += [f"BULK ROW {i} {r.hex()} {crc(r):x}" for i, r in enumerate(rows)]
        L.append(f"BULK END name={name} rows={len(rows)} bytes={len(d)} crc={crc(d):x}")
    L.append(f"R14 DONE words={len(whole) // 4} crc32={crc(whole):#x}")
    open(path, "w").write("\n".join(L) + "\n")
    return L


def selftest(base=None):
    ok = True
    with tempfile.TemporaryDirectory() as td:
        good = os.path.join(td, "R14-20000101-000000.log")
        if base:
            print(f"SELFTEST on a copy of {base}")
            shutil.copyfile(base, good)
            lines = open(good, errors="replace").read().splitlines()
            sizes = [int(m[2]) for m in map(BEGIN.match, lines) if m]
            nb, blk = len(sizes), (sizes[0] if sizes else 0)
            if nb < 2 or any(n != blk for n in sizes):
                print("SELFTEST FAIL: the log needs at least 2 equal-size BULK blocks")
                return 1
        else:
            nb, blk = 3, 4096
            lines = synth_log(good, nb, blk, 14)
        rc, total, out = run([good], os.path.join(td, "cap-good"), None, need_receipt=False)
        print("\n".join("clean| " + l for l in out))
        c1 = rc == 0 and total == nb * blk
        print(f"SELFTEST clean copy: exit {rc}, total {total} (want 0, {nb * blk}): "
              f"{'ok' if c1 else 'BAD'}")
        # corrupt one hex digit of one BULK ROW of block 1
        bad = os.path.join(td, "R14-20000101-000001.log")
        idx = next(i for i, l in enumerate(lines) if l.startswith("BULK BEGIN name=r14-b01")) + 5
        parts = lines[idx].split(" ")
        h = parts[3]
        parts[3] = h[:10] + ("0" if h[10] != "0" else "1") + h[11:]
        corrupt = list(lines)
        corrupt[idx] = " ".join(parts)
        open(bad, "w").write("\n".join(corrupt) + "\n")
        print(f"SELFTEST corrupted line {idx + 1}: {lines[idx][:40]}... -> {corrupt[idx][:40]}...")
        rc, total, out = run([bad], os.path.join(td, "cap-bad"), None, need_receipt=False)
        print("\n".join("corrupt| " + l for l in out))
        damaged = [l for l in out if "DAMAGED" in l and "block r14-b" in l]
        c2 = (rc != 0 and total == (nb - 1) * blk and len(damaged) == 1
              and "r14-b01" in damaged[0])
        print(f"SELFTEST corrupted copy: exit {rc}, total {total} (want nonzero, "
              f"{(nb - 1) * blk}), damaged blocks {len(damaged)} (want r14-b01 only): "
              f"{'ok' if c2 else 'BAD'}")
        ok = c1 and c2
    print(f"SELFTEST {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


def main(argv):
    if argv[1:2] == ["--self-test"] and len(argv) <= 3:
        return selftest(argv[2] if len(argv) == 3 else None)
    logs = argv[1:]
    if not logs or any(a.startswith("-") for a in logs):
        print(__doc__)
        return 2
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    report = os.path.join(RESULTS, f"R14-transfer-{stamp}.log")
    rc, _, out = run(logs, os.path.join(RESULTS, "R14-capture"), report)
    print("\n".join(out))
    print(f"report: {os.path.relpath(report, DEV)}")
    return rc


if __name__ == "__main__":
    sys.exit(main(sys.argv))
