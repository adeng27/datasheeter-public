#!/usr/bin/env python3
"""R5: decode the live SDC configuration (R2), the LPDDR2 mode registers (R4)
and the SDRAM clock (R1/R2) into fields, counts, ns and geometry, and scan the
stock bootcode.bin / start.elf for stores into the SDC configuration words.

usage: python3 -I code/tools/r5-sdc-decode.py R1LOG R2LOG R4LOG [--out DIR]
  (paths relative to device/ or absolute)
Writes ladder/results/R5-decode-<time>.log.  Host-side only: reads logs and
firmware files; nothing in the firmware files is executed (disassembly with
code/tools/vc4-dis.py through r3-sdmr-scan.py's sweep/step).

Field layouts: sdc_ctrl.h (source sdram-brcm-sdc-ctrl, flag-only), line
numbers next to each field.  JEDEC minima: device facts lpd.* (fact id next to
each) and the Micron 4Gb AC table (sdram-micron-4gb-lpddr2, text copy line).
Two readings of the SC/SD/SE/MRT counts are printed: k=0 (field = tCK) and
k=2 (field = tCK - 2).  Neither is documented; the log only shows which one
meets the minima.
"""
import datetime
import importlib.util
import math
import os
import re
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEV = os.path.dirname(os.path.dirname(HERE))
_spec = importlib.util.spec_from_file_location("r3scan", os.path.join(HERE, "r3-sdmr-scan.py"))
r3 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(r3)

# (register, field, msb, lsb, header line of *_BITS)
FIELDS = {
    "SD_CS": [("STALLING", 24, 24, 7), ("EXCEPTION", 23, 23, 13), ("ASHDN_T", 22, 19, 19),
              ("DEL_KEEP", 18, 18, 25), ("ASHDNE", 17, 17, 31), ("RDH_IDLE", 16, 16, 37),
              ("SDUP", 15, 15, 43), ("CLKOFF", 14, 14, 49), ("DLLCAL", 11, 10, 55),
              ("IDLE", 9, 9, 61), ("SREF2RUN", 8, 8, 67), ("STOP", 7, 7, 73),
              ("STATEN", 6, 6, 79), ("SDTST", 5, 5, 85), ("PUSKIP", 4, 4, 91),
              ("STBY", 3, 3, 97), ("DPD", 2, 2, 103), ("EN", 1, 1, 109), ("RESTRT", 0, 0, 115)],
    "SD_SA": [("RFSH_T", 31, 16, 124), ("PGEHLD_IDL", 15, 15, 130), ("PGEHLDE", 8, 8, 136),
              ("CLKSTOP", 7, 7, 142), ("POWSAVE", 0, 0, 148)],
    "SD_SB": [("STBY_T", 31, 20, 157), ("INHIBIT_LA", 8, 8, 163), ("REORDER", 7, 7, 169),
              ("BANKLOW", 6, 5, 175), ("EIGHTBANK", 4, 4, 181), ("ROWBITS", 3, 2, 187),
              ("COLBITS", 1, 0, 193)],
    "SD_SC": [("T_RFC", 30, 24, 202), ("T_RRD", 23, 20, 208), ("T_WR", 11, 8, 214),
              ("T_WTR", 6, 4, 220), ("WL", 2, 0, 226)],
    "SD_SD": [("T_RPab", 31, 28, 235), ("T_RC", 24, 20, 241), ("T_XP", 18, 16, 247),
              ("T_RAS", 12, 8, 253), ("T_RPpb", 7, 4, 259), ("T_RCD", 3, 0, 265)],
    "SD_SE": [("RL_EN", 28, 28, 274), ("RL", 25, 20, 280), ("T_FAW", 17, 12, 286),
              ("T_RTP", 10, 8, 292), ("T_XSR", 5, 0, 298)],
    "SD_SF": [("PHYHOLD", 29, 29, 307), ("PGEHLD_T", 28, 19, 313), ("POWSAV_T", 18, 9, 319),
              ("MDLL_CAL", 8, 0, 325)],
    "SD_MRT": [("T_MRW", 8, 0, 379)],
    "SD_PT1": [("T_INIT3", 27, 8, 388), ("T_INIT1", 7, 0, 394)],
    "SD_PT2": [("T_INIT5", 15, 0, 403)],
}
# header *_MASK line and value (implemented bits per the header)
MASKS = {"SD_CS": (5, 0x01FFFFFF), "SD_SA": (122, 0xFFFFFFFF), "SD_SB": (155, 0xFFF001FF),
         "SD_SC": (200, 0x7FF00F77), "SD_SD": (233, 0xF1F71FFF), "SD_SE": (272, 0x13F3F73F),
         "SD_SF": (305, 0x3FFFFFFF), "SD_MRT": (377, 0x000001FF), "SD_PT1": (386, 0x0FFFFFFF),
         "SD_PT2": (401, 0xFFFFFFFF)}

# JEDEC/Micron minima for the timing fields: (minimum ns, minimum tCK, fact id or Micron text line).
MINIMA = {
    "T_RFC": (130.0, 0, "lpd.refresh.4gb.trfcab"),
    "T_RRD": (10.0, 0, "lpd.timing.trrd"),
    "T_WR": (15.0, 0, "lpd.timing.twr"),
    "T_WTR": (7.5, 0, "lpd.timing.twtr_800"),
    "T_RPab": (21.0, 0, "lpd.timing.trpab_8bank"),
    "T_RC": (63.0, 0, "lpd.timing.trc (all-bank)"),
    "T_XP": (7.5, 0, "lpd.timing.txp"),
    "T_RAS": (42.0, 0, "lpd.timing.tras_min"),
    "T_RPpb": (18.0, 0, "lpd.timing.trppb"),
    "T_RCD": (18.0, 0, "lpd.timing.trcd"),
    "T_FAW": (50.0, 0, "lpd.timing.tfaw"),
    "T_RTP": (7.5, 2, "lpd.timing.trtp (MAX(2, RU(tRTP/tCK)))"),
    "T_XSR": (140.0, 2, "sdram-micron-4gb-lpddr2 L9489: tXSR = tRFCab + 10 ns, 2 tCK"),
    "T_MRW": (0.0, 3, "sdram-micron-4gb-lpddr2 L9467: tMRW 3 tCK (figure title L392 shows 5)"),
}
# tCK minima of the ns parameters apply only for tCK > 6 ns (the lpd facts' titles), so 0 here.
DEVICE_LAT = {"RL": (6, "lpd.timing.rl_800"),
              "WL": (3, "lpd.timing.wl_800")}
INIT = {"T_INIT1": (100e-9, ">=", "sdram-micron-4gb-lpddr2 L4591 tINIT1 >= 100 ns"),
        "T_INIT3": (200e-6, ">=", "sdram-micron-4gb-lpddr2 L4594 tINIT3 >= 200 us"),
        "T_INIT5": (10e-6, "<=", "sdram-micron-4gb-lpddr2 L4596 tINIT5 <= 10 us"),
        "RFSH_T": (3.9e-6, "<=", "lpd.refresh.4gb.trefi 3.9 us")}
# bootcode.bin default timing struct (found by this tool's scan): file offset, word names
BOOT_STRUCT = 0xC3F8


def path(p):
    return p if os.path.isabs(p) else os.path.join(DEV, p)


def field(v, msb, lsb):
    return (v >> lsb) & ((1 << (msb - lsb + 1)) - 1)


def parse_r2(text):
    regs = {}
    for m in re.finditer(r"NOTE REG (\S+) off=(0x[0-9a-f]+) class=\S+ a=(0x[0-9a-f]+) b=(0x[0-9a-f]+)", text):
        regs[m.group(1)] = (int(m.group(2), 16), int(m.group(3), 16), int(m.group(4), 16))
    return regs


def scan_sdc_stores(name, d, secs, out):
    """stores whose base register holds a known SDC-block constant."""
    names = {0x0: "SD_CS", 0x4: "SD_SA", 0x8: "SD_SB", 0xC: "SD_SC", 0x10: "SD_PT2", 0x14: "SD_PT1",
             0x64: "SD_MRT", 0x90: "SD_MR", 0x94: "SD_SD", 0x98: "SD_SE", 0xB4: "SD_SF"}
    n = 0
    for sec in secs:
        ins = r3.sweep(d, sec)
        regs = {}
        for i, (pc, ln, t) in enumerate(ins):
            m = r3.MEM.match(t)
            if m and m.group(1).startswith("st"):
                base = regs.get(m.group(4), r3.UNK)
                if base.full() and (base.v & 0xFFFFF000) == 0x7EE00000:
                    ea = (base.v + int(m.group(5) or 0)) & r3.M32
                    reg = names.get(ea - 0x7EE00000)
                    if reg:
                        val = regs.get(m.group(3), r3.UNK)
                        prev = ins[i - 1][2] if i else ""
                        vs = ("0x%x" % val.v) if val.full() else "unknown (previous: %s)" % prev
                        out.append("NOTE STORE %s 0x%08x %s -> %s = %s" % (name, pc, t, reg, vs))
                        n += 1
            if r3.is_term(ins, i):
                regs = {}
            else:
                r3.step(regs, t)
    return n


def main(argv):
    args = [a for a in argv if not a.startswith("--")]
    outdir = path("ladder/results")
    if "--out" in argv:
        outdir = argv[argv.index("--out") + 1]
        args.remove(outdir)
    if len(args) != 3:
        print(__doc__)
        return 2
    r1, r2, r4 = (open(path(a)).read() for a in args)
    out = ["RUNG R5 BEGIN (host: code/tools/r5-sdc-decode.py)"]
    out.append("NOTE inputs: R1 %s, R2 %s, R4 %s" % tuple(os.path.basename(a) for a in args))

    # clock
    m = re.search(r"RESULT cyc_rate_x100_lo=(\d+)", r1)
    m2 = re.search(r"RESULT cyc_rate_x100_hi=(\d+)", r1)
    lo, hi = int(m.group(1)) / 100.0, int(m2.group(1)) / 100.0
    f_mhz = (lo + hi) / 2
    tck = 1000.0 / f_mhz
    fw = re.search(r"GET_CLOCK_RATE id 8: ok rate=(\d+)", r2)
    vco = re.search(r"VCO_FREQ_CNTRL0=(0x[0-9a-f]+)", r2)
    out.append("NOTE CLOCK SD_CYC rate %.2f-%.2f counts/us (R1) -> f=%.2f MHz tCK=%.4f ns; "
               "firmware GET_CLOCK_RATE(8)=%s Hz; VCO_FREQ_CNTRL0=%s (NDIV %d: 19.2 MHz x %d / 4 = %.1f MHz)"
               % (lo, hi, f_mhz, tck, fw.group(1), vco.group(1), int(vco.group(1), 16) & 0x3FF,
                  int(vco.group(1), 16) & 0x3FF, 19.2 * (int(vco.group(1), 16) & 0x3FF) / 4))

    regs = parse_r2(r2)
    for reg, flds in FIELDS.items():
        off, a, b = regs[reg]
        ml, mask = MASKS[reg]
        named = 0
        for _, msb, lsb, _ in flds:
            named |= ((1 << (msb - lsb + 1)) - 1) << lsb
        out.append("NOTE RAW %s off=0x%x value=0x%08x (both passes: %s) header mask 0x%08x (L%d): "
                   "set outside mask 0x%x; set in mask but unnamed 0x%x"
                   % (reg, off, a, "same" if a == b else "0x%x/0x%x" % (a, b), mask, ml,
                      a & ~mask & 0xFFFFFFFF, a & mask & ~named & 0xFFFFFFFF))
        for fname, msb, lsb, hl in flds:
            v = field(a, msb, lsb)
            line = "NOTE FIELD %s.%s [%d:%d] (sdc_ctrl.h L%d) = %d (0x%x)" % (reg, fname, msb, lsb, hl, v, v)
            if fname in MINIMA:
                mn_ns, mn_ck, cite = MINIMA[fname]
                need = max(mn_ck, math.ceil(mn_ns / tck - 1e-9))
                r0 = v * tck
                r2_ = (v + 2) * tck
                ok0 = v >= need
                ok2 = v + 2 >= need
                line += ("; k=0: %d tCK = %.1f ns %s; k=2: %d tCK = %.1f ns %s; min %s ns/%d tCK -> needs %d tCK [%s]"
                         % (v, r0, "ok" if ok0 else "BELOW", v + 2, r2_, "ok" if ok2 else "BELOW",
                            mn_ns, mn_ck, need, cite))
            elif fname in DEVICE_LAT:
                dv, cite = DEVICE_LAT[fname]
                line += "; device latency %d tCK -> field - device = %d [%s]" % (dv, v - dv, cite)
            elif fname in INIT:
                lim, rel, cite = INIT[fname]
                t = v * tck * 1e-9
                line += "; at tCK: %.4g s (%s %.4g s) [%s]" % (t, rel, lim, cite)
            out.append(line)

    # geometry from MR8 (R4) and documented 4Gb x32 addressing
    mr = re.search(r"NOTE MRVALUES MR5=(0x[0-9a-f]+) MR6=(0x[0-9a-f]+) MR7=(0x[0-9a-f]+) MR8=(0x[0-9a-f]+)", r4)
    mr5, mr6, mr7, mr8 = (int(x, 16) for x in mr.groups())
    typ, dens, iow = mr8 & 3, (mr8 >> 2) & 0xF, (mr8 >> 6) & 3
    out.append("NOTE MR MR5=0x%02x MR6=0x%02x MR7=0x%02x MR8=0x%02x: MR8 type=%d (S4=0) density=%d (4Gb=6) io=%d (x32=0)"
               % (mr5, mr6, mr7, mr8, typ, dens, iow))
    dens_bits = 64 << dens   # Mb, MR8 density code 0 = 64 Mb, doubling (lpd.mr8.density.4gb notes)
    banks, rows, cols, width = 8, 14, 10, 32   # lpd.geom.4gb.banks / 4gb_x32.row_bits / col_bits
    prod = banks * (1 << rows) * (1 << cols) * width // 8
    bm = re.search(r"memsize_code=(\d+) -> (\d+) MiB", r2)
    am = re.search(r"GET_ARM_MEMORY base=(0x[0-9a-f]+) size=(0x[0-9a-f]+).*GET_VC_MEMORY base=(0x[0-9a-f]+) size=(0x[0-9a-f]+)", r2)
    out.append("NOTE GEOM die density %d Mb = %d MiB; banks %d x 2^%d rows x 2^%d cols x %d bytes = %d bytes = %d MiB"
               % (dens_bits, dens_bits // 8, banks, rows, cols, width // 8, prod, prod >> 20))
    out.append("NOTE GEOM board revision memory code %s -> %s MiB: product %s; ARM %s+%s, VC %s+%s -> %d MiB handed out"
               % (bm.group(1), bm.group(2), "EQUAL" if prod >> 20 == int(bm.group(2)) else "DIFFERS",
                  am.group(1), am.group(2), am.group(3), am.group(4),
                  (int(am.group(2), 16) + int(am.group(4), 16)) >> 20))

    # firmware: bootcode.bin default struct and SDC stores
    bc = open(path("docs/firmware-abfb4be3/bootcode.bin"), "rb").read()
    w = struct.unpack_from("<14I", bc, BOOT_STRUCT)
    out.append("NOTE BOOTSTRUCT bootcode.bin file 0x%x (+8..+52 as read by 0x80006D70): "
               "+8=0x%x +12=0x%x +16(PLL NDIV)=0x%x SA=0x%08x SB=0x%x SC=0x%08x SD=0x%08x SE=0x%08x "
               "CS=0x%x PT1=0x%08x PT2=0x%x MRT=0x%x"
               % ((BOOT_STRUCT,) + w[2:14]))
    store = []
    n1 = scan_sdc_stores("bootcode.bin@0x80000000", bc, [dict(name="all", off=0, addr=0x80000000, size=len(bc))], store)
    se = open(path("docs/firmware-abfb4be3/start.elf"), "rb").read()
    n2 = scan_sdc_stores("start.elf", se, [s for s in r3.sections(se) if s["flags"] & r3.SHF_EXECINSTR], store)
    out += [s for s in store if "SD_SB" in s or "SD_SA" in s or "SD_CS" in s or "SD_SC" in s
            or "SD_SF" in s or "SD_PT" in s or "SD_MRT" in s or "SD_SD" in s or "SD_SE" in s]
    out.append("NOTE STORES %d configuration-word stores in bootcode.bin, %d in start.elf (SD_MR stores: R3 scan)"
               % (n1 - sum("SD_MR " in s for s in store if "bootcode" in s),
                  n2 - sum("SD_MR " in s for s in store if "start.elf" in s)))
    # bootcode's final programming: base r7 = 0x7EE00000 is set in the caller
    # 0x80006D70 before "bl 0x80006da8", so the linear scan above (which resets
    # registers at a return) does not attribute these stores; list them.
    ins = r3.sweep(bc, dict(name="all", off=0, addr=0x80000000, size=len(bc)))
    for pc, n, t in ins:
        if pc in (0x80006D84, 0x80006D8A) or 0x80006E48 <= pc <= 0x80006E54 or 0x80006E76 <= pc <= 0x80006E98 or 0x80006EB4 <= pc <= 0x80006EBC:
            out.append("NOTE LISTING bootcode.bin 0x%08x %s" % (pc, t))
    out.append("RUNG R5 END")
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    dst = os.path.join(outdir, "R5-decode-%s.log" % stamp)
    with open(dst, "w") as f:
        f.write("\n".join(out) + "\n")
    print("\n".join(out))
    print("wrote", dst)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
