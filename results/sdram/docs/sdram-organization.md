# BCM2835 SDRAM controller and LPDDR2: live configuration, geometry, part identity

Board: the run's Raspberry Pi Zero W (board revision 0x19000C1), stock firmware of
17 Nov 2017 (`start.elf`/`bootcode.bin` from raspberrypi/firmware@abfb4be3; running
revision 0x5A0EFDE4, same build date: `ladder/results/R3-decision-20261203-130710.log:L4-5`).
Everything here was read without writing a controller register. The only SDC
stores ever made were R4's mode-register reads through SD_MR.

## Conventions

- **Log citations** are `ladder/results/<log>:L<n>` (paths relative to `device/`).
  Most numbers below come from `ladder/results/R5-decode-20261203-133213.log`.
  `code/tools/r5-sdc-decode.py` wrote that log from the R1/R2/R4 hardware logs
  and the firmware files, and running it again gives the same numbers.
- **Source citations** use the source ids in `facts/sources.sdram.toml` with a line
  number:
  - `sdc_ctrl.h` is `sdram-brcm-sdc-ctrl` (`docs/sdram/rpi-open-firmware-christinaa/sdc_ctrl.h`).
  - `sdram.c` is `sdram-rof-sdram-c` (rpi-open-firmware, same directory).
  - "Micron 4Gb" is `sdram-micron-4gb-lpddr2` (text copy
    `docs/text/sdram/micron-4gb-mobile-lpddr2-u80m.txt`).
  - Firmware offsets are in `docs/firmware-abfb4be3/` (`codec-fw-bootcode-bin`,
    `codec-fw-start-elf`).
  - Fact ids (`sdc.*`, `lpd.*`) refer to `facts/sdc.toml` and `facts/lpddr2.toml`.
- **Encoding status** of each field:
  - **documented**: a register layout or JEDEC/vendor table states it. Note that
    `sdc_ctrl.h` is a leaked Broadcom header under the flag-only policy, so
    "documented (header)" means "stated by that flagged header". The header is
    not authoritative for this silicon: its SD_VER reset value is refuted
    (section 1).
  - **inferred**: follows from our measurements plus arithmetic or analogy, with
    no source stating it.
  - **unknown**: no evidence either way.

## 1. Read route, control and repeatability

| Item | Observation | Evidence |
|---|---|---|
| ARM route 0x20E00000 | Guarded ARM loads of SD_CS, SD_CYC, SD_VER, gap +0x5C and past-block +0x190 all return 0, with no abort. | `R1-20261203-121758.log:L20-21`; matches Sperl's Linux report (`sdc.arm_access.reads_zero_report`) |
| DMA route (bus 0x7EE00000) | All words 0, no DMA error. | `R1-20261203-121758.log:L22-23` |
| **VPU route (used)** | Our VPU code, run with EXECUTE_CODE, does `ld` from bus 0x7EE00000. SD_CS = 0x218C43 (SDUP and EN set), +0x9C = 0xD twice, gap/past words 0x7364636F. | `R1-20261203-121758.log:L25-26,L33-34` |
| Control: not RAM, not an undecoded hole | SD_CYC goes 0xAD1 → 0x61DFF over 1 ms inside one VPU call, at a rate of 398.36–398.42 counts/µs over five 10 ms trials. RAM at ARM 0x00E00000+off holds different words (0xFFF1ECAF, …). The unnamed gap and past-block words (0x7364636F) differ from every named register. | `R1-20261203-121758.log:L24-27,L39-44`; `R1-20261203-121700.log:L24-27,L43` |
| Two boots (R1) | Both boots: fresh (entry CLO 108.7 s then 58.3 s, so the timer restarted), same route, same raw CS/VER/gap/past values. Verdict PASS. | `R1-two-boots-20261203-121939.log:L4-10` |
| Two boots (R2) | 73 named registers read twice per boot, 10 ms apart, in two fresh boots (entry CLO 91.1 s, 56.6 s). All 60 compared configuration words are identical. Verdict PASS. | `R2-two-boots-20261203-123746.log:L4-5,L71-75` |

**SD_VER, a refuted source claim.** The header gives `SD_VER` at 0x7EE0009C as read-only,
`SD_VER_RESET 0x00000009` (`sdc_ctrl.h L779-782`, also `sdram-msperl-region-sd L47`).
On this controller the word reads **0xD** in every read of every boot:
- R1: `R1-20261203-120529.log`, `-120629`, `-121511`, `-121700`, `-121758` (e.g. `R1-20261203-121758.log:L25`).
- R2: `R2-20261203-123647.log:L55`, `R2-two-boots-20261203-123746.log:L28`.

`sdc.ver.reset_value` (0x9) therefore stays a source claim that this hardware
refutes. Its REFUTES observation is the one from the first R1 program. 0xD is
recorded only as the observed live value (`q.sdc.ver.live_value`). It is not
a measured reset value, and the read alone does not prove the word is a
version number. The likeliest reading is that the header describes another
revision of this controller. That is **inferred**, and it is why every
header encoding below is treated with care.

## 2. Raw configuration (identical in both passes of both R2 boots)

| Reg | Offset | Value | Log |
|---|---|---|---|
| SD_CS | 0x00 | 0x00218C43 / 0x0021CE43 (status bits CLKOFF, IDLE toggle) | `R2-20261203-123647.log:L19` |
| SD_SA | 0x04 | 0x0C244195 | `R2-20261203-123647.log:L20` |
| **SD_SB** | 0x08 | **0x00000000** | `R2-20261203-123647.log:L21`, `R2-two-boots-20261203-123746.log:L8` |
| SD_SC | 0x0C | 0x32200743 | L22 |
| SD_PT2 | 0x10 | 0x00000F90 | L29 |
| SD_PT1 | 0x14 | 0x01374028 | L28 |
| SD_MRT | 0x64 | 0x00000003 | L27 |
| SD_SD | 0x94 | 0x71810F66 | L23 |
| SD_SE | 0x98 | 0x10412136 | L24 |
| SD_SF | 0xB4 | 0x2100152C | L25 |
| SD_MR | 0x90 | 0x9002560A at entry (the firmware's last op: MR4 read, then the MR10 ZQ write) | L26; R3 analysis in `ladder/LADDER.md` |
| SECSRT0-3/SECEND0-3, PHYC, TMC, VIN, VAD, STALL | | 0 | `R2-two-boots-20261203-123746.log:L12-29` |

Nothing outside each header `_MASK` is set, and only SD_SA has set bits inside
its mask that the header does not name (0x4014). See
`R5-decode-20261203-133213.log:L4,L24,L30,L38,L44,L51,L57,L62,L64,L67`.

R4 read SD_CS/SA/SB/SC/SD/SE again before and after its mode-register reads
and got the same values (`R4-20261203-131637.log:L44,L77`).

## 3. SD_SB decode, and comparison with rpi-open-firmware's 0xDA

The live value is 0x00000000. Field positions are from `sdc_ctrl.h L155-198`
(mask 0xFFF001FF). Values are from `R5-decode-20261203-133213.log:L30-37`. The
open-firmware column decodes 0xDA, which `sdram.c L254-259` composes as
REORDER | banklow<<5 | EIGHTBANK | rowbits<<2 | colbits. It uses defaults
rowbits 2, colbits 1, banklow 2 (L199-202) and sets colbits 2 when MR8 is 0x18
(L573-575). A Pi Zero read 0xDA back under that firmware
(`sdram-gist-pizero-bootlog L30`, `sdc.sb.open_fw_512mb_value`).

| Field | Bits (header line) | Live | Open fw 0xDA | Encoding status |
|---|---|---|---|---|
| STBY_T | 31:20 (L157) | 0 | 0 | Position: documented (header). Unit/meaning unknown. |
| *(unnamed)* | 19:9 | 0 | 0 | Outside the header mask (L155). Read as 0, so not implemented as far as a read shows. |
| INHIBIT_LA | 8 (L163) | 0 | 0 | Position: documented (header). Meaning unknown: the name suggests inhibiting look-ahead, which is inferred from the name only. |
| REORDER | 7 (L169) | 0 | 1 | Position: documented (header). Effect unknown (`q.sdc.sb.reorder_eightbank`). |
| BANKLOW | 6:5 (L175) | 0 | 2 | Position: documented (header). The code→bank-bit-position mapping is unknown (`q.sdc.sb.rowcol_encoding`). |
| EIGHTBANK | 4 (L181) | 0 | 1 | Position: documented (header). That 1 selects 8 banks is inferred from the name and from open firmware setting it for 8-bank dies. |
| ROWBITS | 3:2 (L187) | 0 | 2 | Position: documented (header). Code→row-bit count: inferred candidate 12+code (below). |
| COLBITS | 1:0 (L193) | 0 | 2 | Position: documented (header). Code→column-bit count: inferred candidate 8+code (below). |

**The comparison.** Live SD_SB (0) differs from open firmware's 0xDA in every
non-zero field. It is also not the header's reset value: ROWBITS and COLBITS
reset to 1 (`sdc_ctrl.h L192,L198`), which would read 0x5. Under the only
available encoding it decodes to something the hardware visibly does not do.
The inferred candidate fits the librerpi reports (`sdc.sb.colbits_reach`:
COLBITS 1 bus-errors above 256 MB, COLBITS 2 reaches 512 MB, with ROWBITS 2):
- COLBITS code c → 8+c column bits;
- ROWBITS code r → 12+r row bits;
- EIGHTBANK 0 → 4 banks.

With all codes 0 that gives 4 × 2^12 × 2^8 × 4 B = 16 MiB. Yet the firmware
runs from, and hands out, 256 MiB. Our programs use ARM 0x00000000–0x08000000
and VideoCore memory at 0x08000000–0x10000000; the VPU buffer sits at bus
0xCEBF8000 (`R2-20261203-123647.log:L105`, `R1-20261203-121758.log:L19`).
The die has 8 banks (section 6). So either:
- (a) SD_SB does not set the addressing on this controller revision (VER 0xD), or
- (b) its encoding is not the header/open-firmware one.

Which one holds is **open**. Reading the register cannot tell whether firmware
wrote 0 or whether the word reads 0 whatever is written, and writing it is
forbidden. That SB is readable at all is supported by the Pi Zero reading back
0xDA (`sdram-gist-pizero-bootlog L30`).

**What the stock firmware writes to SD_SB** (static scan,
`R5-decode-20261203-133213.log:L72-134`):
- `bootcode.bin` early init stores the constant 0xF9 to SD_SB at 0x80000B60.
  This is open firmware's "magic" 0xF9, `sdc.sb.open_fw_early_value`, and is
  part of the same nine-word set as `sdram.c L517-526` (L73-81).
- `bootcode.bin`'s final programming routine at 0x80006DA8 is entered with
  r7 = 0x7EE00000 (set at 0x80006D84). It stores words +20..+52 of a parameter
  struct into SA, **SB (struct +24, at 0x80006E7C)**, SC, SD, SE, PT1, PT2 and
  MRT, then +40 into CS (L108, L115-134). The struct's static default in the file
  (offset 0xC3F8) holds SB = 0xF9, SA 0x0C293395, SC 0x32200743,
  SD 0x71810F66, SE 0x10412136, CS 0x200042, PT1 0x0137B828, PT2 0xF96, MRT 3
  (L72). The SC/SD/SE words are byte-for-byte the live values, and are also
  what `sdram.c` composes (`sdc.init.open_fw_final_sequence`). So open firmware's
  timing set was evidently taken from this table (**inferred**).
- `start.elf`'s `.crypto` routine 0xCEC00E20 (an R3-classified RUN-TIME
  function) re-stores SA, **SB (0xCEC0100A)**, SC, SD, SE, PT1, PT2, MRT and SF
  from an argument struct whose values are not known statically (L86-94).

So the live 0 was written either by bootcode after it changed the struct's SB
word, or by start.elf's re-programming routine. Which one, and why, is
**unknown**. The firmware's own table value (0xF9) differs from 0xDA only in
BANKLOW (3 vs 2) and COLBITS (1 vs 2).

## 4. Clock: the unit for the timing fields

| Quantity | Value | Evidence |
|---|---|---|
| Firmware SDRAM clock, GET_CLOCK_RATE(8) | 400 000 000 Hz | `R2-20261203-123647.log:L99` |
| DDR PLL VCO_FREQ_CNTRL0 | 0x10053 (NDIV 83, PDIV 1 in the Kona layout), LOCK bit set | `R2-20261203-123647.log:L102`; `sdc.ddr_pll.open_fw_setting` |
| SD_CYC rate | 398.36–398.42 counts/µs (five 10 ms trials, two boots) | `R1-20261203-121758.log:L44`, `R1-20261203-121700.log:L43` |
| 19.2 MHz × 83 / 4 | 398.4 MHz; tCK = 2.510 ns | `R5-decode-20261203-133213.log:L3` (the /4 is the librerpi fit, `sdram-librerpi-sdram-txt L16-19`) |
| CM_SDCCTL / CM_SDCDIV | 0x4006 / 0x3000. CTRL field (bits 15:12) 4 matches bootcode struct +8 = 4, which 0x80006D8A loads and 0x80006E48-54 shifts into CM_SDCCTL bits 15:12 | `R2-20261203-123647.log:L101`, `R5-decode…:L72,L109-114` |

SD_CYC counts SDRAM clocks at 398.4 MHz, not 400 MHz (**measured**). The SA and
PT counts are clearly in these clocks. Bootcode's table values (made for
400 MHz) were recomputed for the real 398.4 MHz clock:
- RFSH_T: 7.8 µs × 398.4 = 3107.5 → 3108 live (0xC29 = 3113 in the table).
- T_INIT3: 200 µs × 398.4 = 79 680 live (79 800 in the table).
- T_INIT5: 10 µs × 398.4 = 3984 live (3990 in the table).

Each live count times 2.510 ns gives exactly the JEDEC round figure
(`R5-decode…:L25,L65,L68`). So **SA RFSH_T and the PT fields count tCK:
inferred, strongly supported.** For SC/SD/SE/MRT the unit is tCK by the same
inference, but with an offset (next section).

## 5. Timing fields: counts, ns, JEDEC minima

The tCK is 2.510 ns. JEDEC minima are the LPDDR2 4Gb values in `facts/lpddr2.toml`
(Micron 4Gb, the TYP column, TCASE ≤ 85 °C). The tCK minima of those
parameters apply only for tCK > 6 ns, so they do not apply here. "k=0"
reads the field as a plain tCK count. "k=2" reads it as tCK − 2, that is
cycles = field + 2. Every row is a `R5-decode-20261203-133213.log` line.

| Field (header line) | Count | k=0 ns | k=2 ns | JEDEC min | Needs tCK | Log |
|---|---|---|---|---|---|---|
| SC.T_RFC 30:24 (L202) | 50 | 125.5 ✗ | 130.5 ✓ | tRFCab 130 ns (`lpd.refresh.4gb.trfcab`) | 52 | L39 |
| SC.T_RRD 23:20 (L208) | 2 | 5.0 ✗ | 10.0 ✓ | 10 ns (`lpd.timing.trrd`) | 4 | L40 |
| SC.T_WR 11:8 (L214) | 7 | 17.6 ✓ | 22.6 ✓ | 15 ns (`lpd.timing.twr`) | 6 | L41 |
| SC.T_WTR 6:4 (L220) | 4 | 10.0 ✓ | 15.1 ✓ | 7.5 ns @800 Mb/s (`lpd.timing.twtr_800`) | 3 | L42 |
| SC.WL 2:0 (L226) | 3 | — | — | device WL 3 @400 MHz (`lpd.timing.wl_800`) | field = WL | L43 |
| SD.T_RPab 31:28 (L235) | 7 | 17.6 ✗ | 22.6 ✓ | 21 ns (`lpd.timing.trpab_8bank`) | 9 | L45 |
| SD.T_RC 24:20 (L241) | 24 | 60.2 ✗ | 65.3 ✓ | 63 ns all-bank (`lpd.timing.trc`) | 26 | L46 |
| SD.T_XP 18:16 (L247) | 1 | 2.5 ✗ | 7.5 ✓ | 7.5 ns (`lpd.timing.txp`) | 3 | L47 |
| SD.T_RAS 12:8 (L253) | 15 | 37.7 ✗ | 42.7 ✓ | 42 ns (`lpd.timing.tras_min`) | 17 | L48 |
| SD.T_RPpb 7:4 (L259) | 6 | 15.1 ✗ | 20.1 ✓ | 18 ns (`lpd.timing.trppb`) | 8 | L49 |
| SD.T_RCD 3:0 (L265) | 6 | 15.1 ✗ | 20.1 ✓ | 18 ns (`lpd.timing.trcd`) | 8 | L50 |
| SE.RL_EN 28 (L274) | 1 | — | — | — | — | L52 |
| SE.RL 25:20 (L280) | 4 | — | — | device RL 6 @400 MHz (`lpd.timing.rl_800`) | field = RL − 2 | L53 |
| SE.T_FAW 17:12 (L286) | 18 | 45.2 ✗ | 50.2 ✓ | 50 ns (`lpd.timing.tfaw`) | 20 | L54 |
| SE.T_RTP 10:8 (L292) | 1 | 2.5 ✗ | 7.5 ✓ | 7.5 ns, ≥2 tCK (`lpd.timing.trtp`) | 3 | L55 |
| SE.T_XSR 5:0 (L298) | 54 | 135.5 ✗ | 140.6 ✓ | tRFCab + 10 = 140 ns (Micron 4Gb L9489) | 56 | L56 |
| MRT.T_MRW 8:0 (L379) | 3 | 7.5 ✓ | 12.6 ✓ | 3 tCK (Micron 4Gb L9467; its figure title L392 says 5) | 3 | L63 |
| SA.RFSH_T 31:16 (L124) | 3108 | 7.80 µs | — | tREFI 3.9 µs at 1× rate (`lpd.refresh.4gb.trefi`) | see below | L25 |
| PT1.T_INIT3 27:8 (L388) | 79680 | 200.0 µs | — | ≥ 200 µs (Micron 4Gb L4594) | ✓ | L65 |
| PT1.T_INIT1 7:0 (L394) | 40 | 100.4 ns | — | ≥ 100 ns (Micron 4Gb L4591) | ✓ | L66 |
| PT2.T_INIT5 15:0 (L403) | 3984 | 10.0 µs | — | ≤ 10 µs max (Micron 4Gb L4596) | ✓ | L68 |

Status of the timing encodings:
- **Field positions: documented (header).**
- **SA/PT unit = tCK, no offset: inferred** (section 4).
- **SC/SD/SE/MRT unit = tCK: inferred.** On a plain count (k=0), 11 of the
  13 fields that JEDEC specifies in ns fall below their minimum: every one
  except T_WR and T_WTR. Taken as cycles = field + 2, all 13 meet their
  minimum, and those same 11 meet it with exactly the round-up count
  ⌈min/tCK⌉, as a table computed for this clock would give.
- SE.RL = 4 against device RL 6 follows the same −2 pattern.
- SC.WL = 3 equals device WL 3, so WL has no offset.
- T_WR and T_WTR are over-provisioned under both readings.
- T_MRW is 3 under k=0 and 5 under k=2. The Micron table (3 tCK) and figure
  title (5 tCK) disagree, so T_MRW cannot decide between the readings.

The **"field + 2" encoding is inferred**, not documented. No source states it.
Open firmware carries the same counts and labels them "(ns)"
(`sdram.c L179-191`), which they cannot be. `sdc.timing.units` and
`q.sdc.se.rl_encoding` record this. Device RL/WL come from the 400 MHz JEDEC
grade. MR2 was not read: it is write-only (`lpd.mr.read_only_set`).

**Refresh.** RFSH_T = 7.80 µs is twice JEDEC's 1× tREFI of 3.9 µs for a 4Gb
die. The firmware polls MR4 at run time (R3). The RDATA field left in SD_MR
by its MR4-read + MR10-write pair is 0x02 (`R2-20261203-123647.log:L26`,
`R3-20261203-130223.log:L25`). MR4 OP[2:0] = 010b means "2 × tREFI"
(Micron 4Gb L4888; `lpd.mr4.refresh_rate.mask`), which permits 7.8 µs
exactly. Two parts of this are **inferred**: that RDATA still holds MR4's
value after the MR10 write, and that the firmware scales refresh from MR4.
Sperl's hedged report backs the second (`sdc.mr.live_read_precedent`).

**SD_SF and others.** Positions are documented (header L305-330), but the
units are unknown and the fields are not JEDEC timings:
- PHYHOLD = 1.
- PGEHLD_T = 32 (header reset 0x100).
- POWSAV_T = 10 (reset 0x40).
- MDLL_CAL = 300 (= header reset 0x12C).

(`R5-decode…:L58-61`). SD_SA's named flags are PGEHLDE = 1, CLKSTOP = 1,
POWSAVE = 1 and PGEHLD_IDL = 0 (L26-29). Unnamed set bits 14, 4 and 2
(0x4014) have **unknown** meaning. Bootcode's table had 0x3214 there
(`q.sdc.sa.unnamed_bits`).

SD_CS config bits:
- ASHDN_T = 4, RDH_IDLE = 1, STATEN = 1, EN = 1, RESTRT = 1.
- Status: SDUP = 1, DLLCAL = 3, EXCEPTION = 0 (L4-23).
- This matches open firmware's final CS of ASHDN_T 4 | STATEN | EN | RESTRT
  (`sdc.init.open_fw_final_sequence`). Bootcode's final store does
  `bset #0; bic #0x88` on struct +40 (`R5-decode…:L131-134`).

## 6. Part identity (R3 GO → R4 mode-register reads)

R3 decided GO under its fixed rule. The rule's two terms were:
- the port was idle over 1000 samples in 1 s;
- the matching start.elf issues plain MR reads at run time (0xCEC016C4 reads
  MR5–MR8 the same way).

Sources: `R3-decision-20261203-130710.log:L4-11`,
`R3-fwscan-20261203-130710.log:L41-50`, `R3-20261203-130223.log:L25,L29`.

R4 then read each register three times per boot, in two boots, with DONE=1,
TIMEOUT=0 and ADDR equal to the requested MR. MR8 was read first and alone.
RAM, SDC config and the mailbox were checked undisturbed after MR8 and after
MR5–7 (`R4-20261203-131637.log:L35,L44,L66-68,L77-82`; `R4-20261203-131750.log`
same lines):

| MR | Value | Decode | Status |
|---|---|---|---|
| MR5 | 0x05 | Manufacturer **Nanya** | documented (`lpd.mr5.nanya`: `sdram-linux-jedec-ddr-h L119`, `sdram.c L67-68`) |
| MR6 | 0x01 | Revision ID1 = 1 | documented as vendor-specific (`lpd.mr6.vendor_specific`); its meaning for Nanya is unknown |
| MR7 | 0x00 | Revision ID2 = 0 | vendor-specific (`lpd.mr7.vendor_specific`) |
| MR8 | 0x18 | Type 00b = **S4**, density 0110b = **4 Gb**, I/O 00b = **x32** | documented (Micron 4Gb L4944-4962; `lpd.mr8.*`) |

Control: MR5 (0x05) differs from MR8 (0x18), and each read's ADDR field echoed
our MR number (`R4-20261203-131637.log:L79`).

**Part:** a Nanya LPDDR2-S4 4 Gb x32 die, revision ID 0x01/0x00.
- start.elf's SDRAM part-name table has a "Nanya PoP 4Gbit" entry at file
  0x28DBC0 (`sdram-fw-abfb4be3-strings L51`). The firmware reads MR5..MR8
  itself and packs them as MR5|MR6<<8|MR7<<16|MR8<<24
  (`R3-fwscan-20261203-130710.log:L43-47`). It has an "SDRAM not supported:
  Manufacturer ID … Organisation …" message (strings L19). So this part is one
  the firmware expects (**inferred**: the table's key format was not decoded).
- The community wiki names the Zero W RAM as Elpida B4432BBPA
  (`lpd.part.zero_w_name`), and a Pi Zero under open firmware read Elpida
  (`lpd.part.pi_zero_mr_readout`). **This board's die is not Elpida.** Boards
  evidently ship with more than one vendor.
- The exact Nanya part number is **unknown**. No Nanya datasheet is in the
  sources, and MR6/MR7 encodings are vendor-specific.

## 7. Geometry and size

| Quantity | Value | Status / evidence |
|---|---|---|
| Banks | 8 (BA[2:0]) | documented for a 4 Gb S4 die (`lpd.geom.4gb.banks`, `lpd.geom.bank_addr_bits`; Micron 4Gb L9181, L5063). The 4 Gb comes from MR8, measured. |
| Row bits | 14 (16K rows, A[13:0]) | documented for 4 Gb x32 (`lpd.geom.4gb_x32.row_bits`; Micron 4Gb L87-97) |
| Column bits | 10 (1K columns, A[9:0]) | documented for 4 Gb x32 (`lpd.geom.4gb_x32.col_bits`; Micron 4Gb L87-100) |
| Bus width | 32 bits (4 bytes per column) | MR8 I/O = x32, measured (`R4-20261203-131637.log:L68`). One die: see below |
| Row (page) size | 4 KiB per bank | computed from 2^10 columns × 4 B (`lpd.geom.4gb_x32.row_bytes`) |
| Total | 8 × 2^14 × 2^10 × 4 B = 536 870 912 B = **512 MiB** | `R5-decode-20261203-133213.log:L70` |

**Check against the firmware.** Board revision 0x19000C1 has memory-size code 1,
which is 512 MiB (`R2-20261203-123647.log:L104`), and equals the product
(`R5-decode…:L71`). One die is **inferred**:
- one x32 die already fills the 32-bit bus and the 512 MiB the firmware
  reports;
- MR8 describes one die only (`lpd.mr8.rof_size_table`);
- a second die on another chip select would double the size beyond what the
  board revision states.

**The 256 MiB gap.** GET_ARM_MEMORY (0x0, 128 MiB) plus GET_VC_MEMORY
(0x08000000, 128 MiB) add up to only **256 MiB** in both boots
(`R2-20261203-123647.log:L105`, `R2-two-boots…` info lines). The card's
config.txt sets gpu_mem=64 (`datasheeter/host/HOST-LESSONS.md` L17), yet VC
gets 128 MiB. So the firmware is not using its normal 512 MiB split. The cause
is **unknown**. Candidates, none tested:
- The card has no `fixup.dat` (HOST-LESSONS L15-16). start.elf may fall back to
  a default memory layout without it. This is inferred from the file's absence
  only.
- Live SD_SB = 0 might limit the controller to 256 MiB. Under the inferred
  encoding SB=0 would allow far less than 256 MiB, which argues against a plain
  SB limit.

The address-mapping goal can settle whether physical 256–512 MiB is
reachable and distinct (`q.sdc.sb.zero_live`).

## 8. What address-mapping should take from this

- Expected DRAM structure (documented for the die): 8 banks, 16K rows of 4 KiB
  per bank, 512 MiB. A row-buffer hit, versus a conflict in the same bank,
  should therefore show at 4 KiB-row granularity, with 3 bank bits somewhere in
  the physical address.
- SD_SB gives no usable prediction. Every field reads 0, which under the only
  known encoding contradicts the hardware (section 3). Each relation between
  BANKLOW, EIGHTBANK, ROWBITS, COLBITS, REORDER and the measured mapping
  starts **open**.
- Timing for the latency classes, at k=2 (inferred):
  - tRCD = 8 tCK, tRP(pb) = 8 tCK, tRAS = 17 tCK, tRC = 26 tCK (≈ 65 ns).
  - RL = 6 tCK at tCK = 2.51 ns.
  - A same-bank row conflict should cost about tRP + tRCD ≈ 40 ns more than a
    row hit, at the DRAM.

Sections 9-12 give what the address-mapping rungs (R6-R9) then measured.

## 9. Address mapping: method, DRAM-reach control and latency classes

**Method** (`ladder/LADDER.md` "R6 run notes", "R7 run notes"). Our VPU code,
run with EXECUTE_CODE, does a warm-up load of A and then 64 chained 32-bit
loads A,B,A,B,… through the bus **0xC alias**, which bypasses the VC L2
(`mpath.alias.direct_bypasses_l2`). Each trial runs with VPU interrupts off
(`di`/`ei`). The timer is the ARM-timer free-running counter at prescale 0:
250 054 counts per 1000 µs of CLO, so one count is 4.0 ns
(`R6-20261203-181641.log:L21`). Each "64-load total" below is one trial's
count for all 64 loads. "Per load" is that total divided by 64. Only owned
memory is timed:
- ARM RAM phys 0x200000..0x8000000 (bus 0xC0200000..0xC8000000);
- one GPU block we ALLOCATE/LOCK ourselves (handle 0x4, ARM phys
  0x0ABF9000..0x0EBF9000);
- the 1 MiB results scratch (phys 0x100000..0x200000) is not timed.

Sources: `R7-20261203-183329.log:L15,L19`, `R6-20261203-181641.log:L19`.
The ARM cannot be used for the timed loads. Its RAM accesses always go
through the L2-allocating 0x4 alias (`l2c.arm.alias_not_switchable`), and
flushing the live L2 would mean a controller write.

**DRAM-reach control** (R6, two boots: entry CLO 139 s, then 48.8 s). Each
row is 3200 trials, 32 bases × 100 trials:

| Access | Per-load counts min / median / p90 / max | 64-load totals | Log |
|---|---|---|---|
| 0x4 alias, A repeated (L2 hit after the warm-up) | 15.09 / 15.14 / 15.16 / 15.50 (2nd boot median 15.13) | 966..992 | `R6-20261203-181641.log:L27-28`, `R6-20261203-181841.log:L27-28` |
| 0xC alias, A repeated (direct) | 26.13 / 26.61 / 26.75 / 27.25 (2nd boot max 27.13) | 1672..1744 (2nd boot 1672..1736) | `R6-20261203-181641.log:L29-30`, `R6-20261203-181841.log:L29-30` |
| 0xC alias, A,A+32 alternating | 26.13 / 26.61 / 26.75 / 27.66 (2nd boot max 27.19) | 1672..1770 (2nd boot 1672..1740) | `R6-20261203-181641.log:L31-32`, `R6-20261203-181841.log:L31-32` |

Per-load figures are the Pi's two-decimal rounding of total/64. The host
recompute rounds the same totals down by 0.01 in places (min 26.12, 2nd-boot
0x4 median 15.12, `R6-amap-sweep-20261203-181841.log:L6,L8`); the 64-load
totals agree exactly.

What the control shows:
- **Fast class is a cache hit.** Every 0x4 trial is faster than every 0xC
  trial (max 992 < min 1672, 3200/3200). Verdict `PASS R6.dram_reach`
  (`R6-20261203-181641.log:L33-38`).
- **0xC is not served from a line fill.** A,A+32 (the neighbouring 32-byte
  line) has the same median as A repeated (1703 = 1703). Had the 0xC loads
  been served from a buffer filled by the previous load, A+32 would have been
  slower.
- The host summaries recompute the control from the shipped raw data, with
  VERDICT PASS (distributions L6-12, `CHECK reach: PASS` and `VERDICT PASS`
  L72-74, in both `R6-amap-sweep-20261203-181641.log` and
  `R6-amap-sweep-20261203-181841.log`). The fit re-checks it in
  `R7-amap-fit-20261203-183329.log:L13-14`.

**Latency classes.** The fit (`R7-amap-fit-20261203-183329.log`) splits the
5600 per-measurement medians (each the median of 50 or 100 trials, from R6 and
R7) at their largest gaps, with no hand-set threshold (L15-18):

| Class (model) | Measurements | Medians (64-load) | All trials: per-load min / median / p90 / max | Log |
|---|---|---|---|---|
| Row hit (same row) | 926 | 1702..1705 | 26.09 / 26.61 / 26.75 / 27.66 (75 000 trials) | L148-150 |
| Different bank | 1218 | 1707..1710 | 26.05 / 26.70 / 26.81 / 27.75 (70 600 trials) | L151-153 |
| Same-bank row conflict | 3456 | 2321..2327 | 36.12 / 36.31 / 36.64 / 37.34 (210 400 trials) | L154-156 |

Each row has a histogram (4-count bins) on the next line of that log
(L149, L152, L155). The R6 reach distributions are repeated at L157-164.

- **Conflict vs no-conflict** is a clean split. The gap between medians is
  611 counts per 64 loads. Over all trials the no-conflict maximum is 1776 and
  the conflict minimum is 2312.
- **Row hit vs different bank** separate only on medians, by a gap of 2
  counts per 64 loads (1705 vs 1707). Individual trials overlap fully. Every
  bit assignment below therefore rests on per-measurement medians.
- A conflict costs 36.31 − 26.61 = 9.70 counts ≈ **38.8 ns per load** more
  than a row hit. That is the open-page signature: the controller keeps the
  row open, so the same-row load needs no new activate (`q.amap.page_policy`,
  answered by the fit log). Live SD_SA has PGEHLDE = 1
  (`R5-decode-20261203-133213.log:L27`). That this bit is what keeps the row
  open is **inferred** from its name only.
- **Bearing on `q.sdc.timing.offset`** (inferred, not settled). Reading SD_SD
  as "field + 2" gives tRP(pb) + tRCD = 8 + 8 = 16 tCK = 40.2 ns. A plain
  count (k=0) gives 6 + 6 = 12 tCK = 30.1 ns. The measured 38.8 ns is within
  one tCK of the k=2 figure. This assumes the penalty is exactly
  precharge + activate, which is not measured.

## 10. Address-bit table

**Address forms.** The VPU bus address is alias bits 31:30 over physical bits
29:0. ARM physical is `bus & 0x3FFFFFFF` (`mpath.alias.phys_mask`), so one
physical bit *n* is bit *n* in both forms. The aliases:
- 0x0 (bus 0x00000000 | phys): L1 and L2 cached;
- 0x4 (0x40000000 | phys): L2 allocating;
- 0x8 (0x80000000 | phys): L2 coherent;
- 0xC (0xC0000000 | phys): direct.

These select the cache path, not the DRAM location (`mpath.alias.*`). Every
timed load went through **0xC**. The 0x4 loads in the control hit L2, so they
never reached the DRAM decode. That the 0x0/0x4/0x8 aliases decode the same
physical bits the same way when they miss L2 is therefore **inferred**
(`q.amap.alias_bits` stays open). The ARM physical form is
**inferred-equivalent** for the same reason. On the ARM side, physical
0x20000000 and up is the peripheral window, so ARM physical bit 29 never
addresses RAM.

**Measured** means decided by the cited single-bit flips (R6) and pair flips
(R7), with the fit's verdict `CHECK R7.fit: PASS` (agreement 5600/5600,
`R7-amap-fit-20261203-183329.log:L145,L168`). The fit log gives each bit's
deciding lines at L21-140.

| Phys bit (bus = alias<<30 \| phys; ARM phys = phys) | Role | Status | Deciding measurements |
|---|---|---|---|
| 0-1 | byte within a 32-bit column | **inferred**: x32 bus (MR8, `R4-20261203-131637.log:L68`). Not sweepable: inside one load. | — (`R7-amap-fit…:L140`) |
| 2-4 | column (3 low column bits) | **inferred**: 10 column bits are documented for 4 Gb x32 (`amap.col.count_bits`) and 7 are measured at 5-11. Not sweepable: inside one 32-byte line. | — (`R7-amap-fit…:L140`) |
| 5 | column | measured | single: row hit, 84/84 measurements with delta 0x20, median 1703 (fit L22): the 64 single-flip records, 32 per boot (`R6-20261203-181641.log:L39-40`, `R6-20261203-181841.log:L39-40`), plus the 20 A,A+32 control records whose A+32 equals A ^ 0x20. Pairs: with row bits conflict, 13/13 (e.g. (5,15) `R7-20261203-183329.log:L42`). With bank bits different bank, 3/3. Fit L21-25. |
| 6 | column | measured | single row hit 64/64 (`R6-…181641.log:L41`). Pairs agree 22/22. Fit L26-30. |
| 7 | column | measured | single row hit 64/64 (`R6-…181641.log:L43`). Fit L31-35. |
| 8 | column | measured | single row hit 64/64 (`R6-…181641.log:L45`). Fit L36-40. |
| 9 | column | measured | single row hit 64/64 (`R6-…181641.log:L47`). Fit L41-45. |
| 10 | column | measured | single row hit 64/64 (`R6-…181641.log:L49`). Fit L46-50. |
| 11 | column | measured | single row hit 64/64 (`R6-…181641.log:L51`). With row bits conflict 13/13 (e.g. (11,15) `R7-…:L165`). Fit L51-55. |
| 12 | bank input (bank function f0 = a12) | measured | single different bank, 64/64, median 1709 (`R6-…181641.log:L53`). With every row bit 15-27 still different bank, 13/13 (e.g. (12,15) `R7-…:L182`). With 13 and with 14 different bank (`R7-…:L180-181`). Fit L56-60. |
| 13 | bank input (f1 = a13) | measured | single different bank 64/64 (`R6-…181641.log:L55`). With row bits different bank 13/13 (e.g. (13,15) `R7-…:L198`). Fit L61-65. |
| 14 | bank input (f2 = a14) | measured | single different bank 64/64 (`R6-…181641.log:L57`). With row bits 13/13 (e.g. (14,15) `R7-…:L213`). Fit L66-70. |
| 15-27 | row (13 bits) | measured | each single flip a conflict, median 2324, on 32 bases (bits 15-21), 29 (22, 27), 30 (23), 26 (24), 22 (25), 16 (26) per boot (`R6-amap-sweep-20261203-181641.log:L35-60`). Each row bit with each column bit is a conflict and with each bank bit is different bank (`R7-…` pair lines). Fit L71-135. |
| 28 | **unknown** (expected: 14th row bit) | unknown: never measured | No owned partner. A flip lands at ≥ 256 MiB, which the firmware never hands out (`R6-amap-sweep-…:L61`; `R7-20261203-183329.log:L333`, 47 pairs unreachable; fit L136-137). The 14-row-bit die (`amap.row.count_bits`) and the 512 MiB total suggest row bit 13. That is **inferred** only. |
| 29 | **unknown** | unknown | Beyond a 2^29-byte die. No partner was owned (fit L138-139). Whether bus bit 29 aliases, faults or is ignored is untested. |

**Bank functions** (XOR form): BA_f0 = a12, BA_f1 = a13, BA_f2 = a14, which
are masks 0x1000, 0x2000 and 0x4000 (`R7-amap-fit…:L142`). Each is a
single-term XOR, and no other swept bit (5-27) enters any of them. A bit
feeding a bank function would change the bank on its own, but every row bit
flips alone into the conflict class (same bank), and every column bit flips
alone into the row-hit class. The three functions are independent (rank 3):
- the pairs 12^13, 12^14 and 13^14 all change the bank;
- the triple 12^13^14 changes the bank on 16/16 bases, median 1709
  (`R7-20261203-183329.log:L32`; fit L143).

So there are **8 banks** (measured; `amap.bank.count_bits` SUPPORTS 3).

What timing cannot tell, listed as unknown:
- **Which DRAM bank-address pin each function drives.** The f0/f1/f2 to
  BA0/BA1/BA2 pairing is not observable, since a timing pair only shows
  "same bank" or "different bank". The fit's labels BA0 = a12 etc. are a
  naming choice.
- **Which column or row address line each column or row bit drives.** The
  natural order (column bit c at phys 2+c, row bit r at phys 15+r) is
  **inferred**.
- **Whether bit 28 (or 29) enters a bank function as an XOR term.** A bank
  function such as a12 ^ a28 would look exactly like a12 inside the owned
  256 MiB.

**Summary.** Column = phys 11:2 (10 bits: 5-11 measured, 2-4 inferred).
Bank = phys 14:12 (measured). Row = phys 27:15 measured, plus 28 inferred,
for 14 bits. Page = 4 KiB. Same-bank row stride = 32 KiB
(`amap.row.same_bank_stride`, `amap.page.bytes`: SUPPORTS in the fit log
L170-175). The layout is **row : bank : column** (RBC) with bank bits directly
above the 4 KiB page.

**Size check.** 2^10 columns × 4 B × 8 banks × 2^14 rows = 512 MiB, which
matches section 7 and the firmware's memory-size code. Bits 0-27 (256 MiB)
are exercised. The upper half (bit 28) is untested, so `q.sdc.sb.zero_live`
(is RAM above 256 MiB reachable and distinct?) stays open.

## 11. Held-out prediction (R8, and R9 after a power cycle)

**Rule** (`code/tools/amap-predict.py` L23-27, L224-229). The input is the
frozen model `code/tools/amap-model.json`, sha256 fc0e41fa…33ff0, equal to
the R7-accepted file (`R8-amap-predict-20261203-184612.log:L3`). For a pair
A, B with D = A ^ B:
- if any bank mask has odd parity over D, predict **no conflict** (different
  bank);
- otherwise, if D has a row bit set, predict **conflict**;
- otherwise predict no conflict (same row).

The measured class is "conflict" when the 64-load median is ≥ 2016, the
boundary the model carries (L4).

**Held-out pairs.** Each of A and B is drawn independently and uniformly over
every owned 32-byte line, from a seeded LCG. The draw covers ARM phys
0x200000..0x8000000 and the GPU block minus its first 64 KiB, which holds the
kernel code (L5). The host regenerates the 400 pairs from the logged seed and
checks they equal the shipped index (L9). None of them is among the 4830
R6/R7 fitting pairs, and no held-out delta equals a fitting delta (L14). The
random pairs flip about 13 bits, where the fit used 1-3.

| Run | Seed | Pairs (ARM-ARM / ARM-GPU / GPU-GPU) | Address span | Confusion | Agreement | Verdict log |
|---|---|---|---|---|---|---|
| R8 | 0x52380008 | 400 (173 / 181 / 46) | 0x28A900..0xEBB0420 | conflict→conflict 49, no-conflict→no-conflict 351 | **400/400 = 100 %** | `R8-amap-predict-20261203-184612.log:L5,L10,L419-425` (CHECK R8.predict PASS) |
| R9 (after a power cycle) | 0x52390009 | 400 (168 / 187 / 45); 0 shared with R8 | 0x231980..0xEBE5EA0 | conflict→conflict 53, no-conflict→no-conflict 347 | **400/400 = 100 %** | `R9-amap-predict-20261203-190035.log:L5,L10,L15,L421-427` (CHECK R9.predict PASS) |

Class medians:
- R8: predicted conflicts measured 2323..2327 and predicted no-conflicts
  1708..1712 (L420-421).
- R9: 2322..2326 and 1708..1712 (L422-423).

Every no-conflict pair drawn was a different-bank pair, since no same-row pair
came up. So these checks test conflict versus no-conflict, not row hit versus
different bank.

**Power cycle.** The receipt `R9-cold-receipt-20261203-190035.log` records
this sequence (L9-19, L28-35, VERDICT PASS):
1. a branch-to-self fixture timed out (PI_DOWN);
2. the broker ran `pi-power cycle 2000` (rc = 0, 18:59:44);
3. a clean H0 ran (`H0-20261203-185949.log`);
4. the run resumed (19:00:29);
5. the R9 program was the first hardware run after the resume (log starts
   19:00:35).

The receipt also checks that the R9 binary, the model and the H0 image have
the hashes prepared beforehand (L4-7). The R9 predict log names this receipt
as PASS (L16).

**Limits.** All held-out addresses lie below 256 MiB, because nothing above it
is owned. So the prediction says nothing about bit 28 or 29
(`R8-amap-predict…:L422`: "deltas outside the model's swept bits: 0").

## 12. Measured mapping versus SD_SB

Live SD_SB = 0x00000000 in every field (`R2-20261203-123647.log:L21`,
`R2-two-boots-20261203-123746.log:L8`; section 3). There are two reference
values:
- open firmware's 0xDA for this part (`sdc.sb.open_fw_512mb_value`):
  REORDER 1, BANKLOW 2, EIGHTBANK 1, ROWBITS 2, COLBITS 2;
- the stock bootcode.bin table value 0xF9 (`R5-decode-20261203-133213.log:L72`;
  also open firmware's early value, `sdc.sb.open_fw_early_value`): REORDER 1,
  BANKLOW 3, EIGHTBANK 1, ROWBITS 2, COLBITS 1.

No source documents the code-to-geometry encodings. The candidates used below
are all **inferred**:
- COLBITS c → 8 + c column bits, and ROWBITS r → 12 + r row bits (section 3,
  `q.sdc.sb.rowcol_encoding`, fitted to the librerpi reach reports in
  `sdc.sb.colbits_reach`);
- EIGHTBANK 1 → 8 banks (from the name);
- for BANKLOW, the only published table, for the Pi 4/5 LPDDR4 controller
  (`amap.banklow.pi45_encoding`): BANKLOW = the number of low bank bits placed
  between column and row, the rest going above the row. With 3 bank bits,
  BANKLOW 3 = all low is an extrapolation, since the table lists 0, 2 and 4
  for 4 bank bits.

Each measured quantity in the table below cites section 10.

| Field | Measured quantity | Live 0 | Open fw 0xDA | Bootcode table 0xF9 | Status of the relation |
|---|---|---|---|---|---|
| EIGHTBANK (bit 4) | 8 banks: 3 independent bank functions, rank 3 | 0 → 4 banks: **contradicts** | 1 → 8: consistent | 1 → 8: consistent | Bank count **measured**. Field meaning **inferred** (name). So it is inferred that live EIGHTBANK does not describe the decode. |
| BANKLOW (6:5) | bank bits 12-14, all directly above the column bits; bits 26-27 are row bits | 0 → (Pi 4/5 table) bank on top, i.e. bits 26-28. **Contradicted**: flips of 26 and 27 measured as same-bank conflicts | 2 → bank[1:0] at 12-13, bank[2] above the row (bit 28). **Contradicted**: bit 14 is measured as a bank bit, not a row bit | 3 → all three bank bits low, at 12-14: **matches** (extrapolated) | Bank-bit positions **measured**. The relation to BANKLOW is **open**: the encoding is unknown for this controller, and the only candidate table comes from another controller. |
| COLBITS (1:0) | column boundary at bit 11/12: 5-11 measured, 10 column bits with 2-4 inferred | 0 → 8 column bits, bank starting at bit 10: **contradicts** (bits 10-11 measured as row-hit bits) | 2 → 10: **matches** | 1 → 9, bank from bit 11: **contradicts** (bit 11 measured as column) | Boundary **measured**. Encoding 8 + c **inferred**. Under it, only 0xDA matches. |
| ROWBITS (3:2) | ≥ 13 row bits measured (15-27); 14 documented for the die | 0 → 12: **contradicts** (13 measured) | 2 → 14: consistent | 2 → 14: consistent | Row-bit count ≥ 13 **measured**. 14th bit and encoding 12 + r **inferred**. |
| REORDER (7) | no XOR or swizzle among bits 5-27: each bank function is one address bit | 0 | 1 | 1 | **Open.** The measured decode is the same plain RBC layout one would expect with or without reordering. REORDER may be a scheduling bit (request reordering), which timing alternating loads cannot show. Testing it would need a write to SD_SB, which is forbidden. |
| ROW/COL/BANK order | row : bank : column | — | — | — | **measured** for bits 5-27 |

**What this says about live SD_SB.**
- Under every candidate encoding, the value 0 predicts a smaller or
  differently arranged memory than the one measured: 4 banks, 8 column bits
  and 12 row bits, which comes to 16 MiB (section 3). The measured decode
  covers at least 256 MiB, as 8 banks × 1K columns × ≥ 13 row bits.
- So the word read at SD_SB on this controller (SD_VER 0xD) **does not
  describe the active address decode**. The mismatch itself is **measured**
  for EIGHTBANK, COLBITS and ROWBITS. It rests on **inferred** encodings, so
  the conclusion is inferred.
- The measured geometry fits open firmware's 0xDA in every field we can relate
  (EIGHTBANK, COLBITS, ROWBITS). BANKLOW is the exception, and only under the
  foreign table.
- The geometry fits bootcode's own table value 0xF9 in EIGHTBANK, ROWBITS and
  (extrapolated) BANKLOW, but not in COLBITS.
- Possible explanations, none tested and none distinguishable without a
  register write:
  - SD_SB is write-only or reads back 0;
  - the decode is latched elsewhere;
  - the start.elf routine 0xCEC00E20 reprogrammed SD_SB (section 3) with a
    value the hardware no longer uses for addressing.
- `q.sdc.sb.zero_live` therefore stays **open**, narrowed: SB = 0 is not the
  addressing in effect for the lower 256 MiB.

## 13. Address-mapping acceptance: evidence per line

One entry per `address-mapping` acceptance line in `GOAL.toml`, in order. Each
entry points to the section that carries the detail and to the log lines that
decide it. Logs are under `ladder/results/`. Every number below was checked
against its cited line in R11 (`ladder/LADDER.md`, "R11 run notes").

**1. DRAM-reach control and latency classes** (section 9).
- Control, two boots (entry CLO 139 357 620 µs and 48 756 288 µs,
  `R6-20261203-181641.log:L9`, `R6-20261203-181841.log:L9`), 3200 trials per
  row in each boot:
  - 0x4 alias, one line repeated (L2 hit): 64-load totals 966..992, per-load
    median 15.14 (2nd boot 15.13). Lines L27-28 of both logs.
  - The same line through the cache-bypassing 0xC alias: totals 1672..1744
    (2nd boot 1672..1736), per-load median 26.61. Lines L29-30.
  - 0xC, A,A+32 alternating: totals 1672..1770 (2nd boot 1672..1740), median
    26.61, equal to A repeated, so the 0xC loads are not served from a line
    fill. Lines L31-32.
  - The distributions do not overlap: `0x4 max 15.50 < 0xC min 26.13`
    (L33), `RESULT reach_l2_max_x64=992`, `reach_direct_min_x64=1672`
    (L34-35), `PASS R6.dram_reach: 0x4 all faster than 0xC (3200/3200
    trials), control 1` (L38), in both logs. The host recompute from the raw
    trials agrees (`R6-amap-sweep-20261203-181641.log` and `-181841.log`:
    L6-12, `CHECK reach: PASS` and `VERDICT PASS` at L72-74), and so does the
    fit (`R7-amap-fit-20261203-183329.log:L13-14`).
- Latency classes over repeated trials (`R7-amap-fit-20261203-183329.log`;
  per-load counts are 4 ns, L147):
  - row hit: 926 measurements, n = 75 000 trials, per-load
    26.09 / 26.61 / 26.75 / 27.66 (min / median / p90 / max), per-measurement
    medians 1702..1705 (L148-150, histogram L149);
  - different bank: 1218 measurements, n = 70 600, 26.05 / 26.70 / 26.81 /
    27.75, medians 1707..1710 (L151-153, histogram L152);
  - same-bank row conflict: 3456 measurements, n = 210 400, 36.12 / 36.31 /
    36.64 / 37.34, medians 2321..2327 (L154-156, histogram L155);
  - the split points come from the data (largest gaps 611 and 2, L15-18),
    and the three classes are `CHECK R7.classes: PASS` (L169).

**2. Bit-to-bank/row/column mapping** (section 10, the address-bit table, and
its bank-function paragraph).
- Form: the table lists physical bits 0-29. Bit *n* is bus bit *n* under each
  alias 0x0, 0x4, 0x8 and 0xC (bus = alias << 30 | phys; bits 31:30 select the
  alias only), and ARM-physical bit *n* (`mpath.alias.phys_mask`). Only the
  0xC alias was timed, so equivalence of the other aliases is marked inferred.
- Roles, each citing its deciding R6 single-flip and R7 pair lines and the fit
  lines L21-140:
  - column: 5-11 measured, 2-4 and 0-1 inferred (not sweepable);
  - bank: XOR functions BA_f0 = a12, BA_f1 = a13, BA_f2 = a14 (masks
    0x1000/0x2000/0x4000, L142), rank 3 from the triple 12^13^14
    (`R7-20261203-183329.log:L32`, fit L143), no other swept bit in any
    function;
  - row: 15-27 measured;
  - fit: `CHECK R7.fit: PASS`, agreement 5600/5600 (L145, L168).
- Unknown: bits 28 and 29, plus the f→BA pin pairing, the order of the address
  lines inside each field, and possible XOR terms from bit 28 (section 10,
  "What timing cannot tell"). Why bits 28-29 could not be reached:
  - firmware memory split: `GET_ARM_MEMORY base=0x0 size=0x8000000`,
    `GET_VC_MEMORY base=0x8000000 size=0x8000000`, `sum 256 MiB`
    (`R2-20261203-123647.log:L105`; the same in both boots,
    `R2-two-boots-20261203-123746.log:L70`);
  - owned ARM RAM: `host_mem_check: ok 1, ARM memory base 0x0 size
    0x8000000` and timed range phys 0x200000..0x8000000
    (`R6-20261203-181641.log:L14-15`; `R7-20261203-183329.log:L14-15`);
  - owned GPU RAM: `ALLOCATE 0x4000000 align 0x4000000: ok handle 0x0` (no
    block), `ALLOCATE 0x4000000 align 0x1000: ok handle 0x4`, `LOCK handle
    0x4: ok bus 0xcabf9000`, ARM phys 0xabf9000..0xebf9000
    (`R6-20261203-181641.log:L16-19`; `R7-20261203-183329.log:L16-19`);
  - so every owned address is below 0xEBF9000 < 2^28, and A ^ 2^28 or
    A ^ 2^29 is never owned: `bit 28 (0 bases, 32 skipped)`,
    `bit 29 (0 bases, 32 skipped)` (`R6-20261203-181641.log:L85-86`), and
    `pairs: 253 with 16 bases, 0 short, 47 unreachable (of 300)`
    (`R7-20261203-183329.log:L333`).

**3. Held-out prediction** (section 11). `code/tools/amap-predict.py` with
the frozen model (sha256 fc0e41fa…33ff0, unchanged from R7):
- R8 (`R8-amap-predict-20261203-184612.log`):
  - seed 0x52380008, 400 pairs over ARM phys 0x200000..0x8000000 and GPU phys
    0xac09000..0xebf9000 (L5);
  - regenerated from the seed and equal to the shipped index (L9);
  - 527 ARM and 273 GPU addresses, pairs ARM-ARM 173 / ARM-GPU 181 / GPU-GPU
    46, span 0x28a900..0xebb0420 (L10);
  - 0 of them among the 4830 R6/R7 fitting pairs, 0 shared deltas (L14);
  - agreement 400/400 = 100.00 % (L423), `CHECK R8.predict: PASS`,
    `VERDICT PASS` (L424-425).
- R9 (`R9-amap-predict-20261203-190035.log`):
  - seed 0x52390009 (L5), regenerated (L9);
  - 523 ARM and 277 GPU addresses, pairs 168 / 187 / 45, span
    0x231980..0xebe5ea0 (L10);
  - 0 fitting pairs or deltas (L14), 0 pairs shared with R8 (L15);
  - agreement 400/400 = 100.00 % (L425), `CHECK R9.predict: PASS`,
    `VERDICT PASS` (L426-427).
- Power cycle before R9 (`R9-cold-receipt-20261203-190035.log`):
  - fixture pi_down (L10-11), then `pi-power cycle 2000 rc=0` at 18:59:44
    (L13), resume at 19:00:29 (L14);
  - clean H0 after the cycle (L28-29);
  - the R9 log starts at 19:00:35, after the resume, and is the first hardware
    run after it (L18, L31);
  - `CHECK R9.power_cycle: PASS`, `VERDICT PASS` (L34-35). The R9 predict log
    checks the receipt names its hardware log and says PASS (L16).
- The draw covers the whole owned RAM except the 1 MiB results scratch and the
  64 KiB kernel-code page at the start of the GPU block
  (`R8-20261203-184612.log:L21`).

**4. SD_SB relation** (section 12, its field table and "What this says about
live SD_SB"). R2 live value of every field: 0, from SD_SB = 0x0 in both
passes (`R2-20261203-123647.log:L21`) and both boots
(`R2-two-boots-20261203-123746.log:L8`).

| Field | Live (R2) | Relation to the measured mapping | Mark | Citations |
|---|---|---|---|---|
| EIGHTBANK | 0 | 8 banks measured (rank 3); 0 → 4 banks under the inferred encoding, so it contradicts the measurement | count measured; relation inferred | fit L142-143; `R7-20261203-183329.log:L32`; encoding: section 3 |
| BANKLOW | 0 | bank bits 12-14 measured directly above the column; the Pi 4/5 encoding would put 0 → bank on top (26-28), contradicted by 26-27 being row bits | positions measured; relation open (no encoding for this controller) | fit L56-70, L126-135; `amap.banklow.pi45_encoding` |
| ROWBITS | 0 | ≥ 13 row bits measured (15-27); 0 → 12 under the inferred encoding, contradicts | count ≥ 13 measured; relation inferred | fit L71-135; `q.sdc.sb.rowcol_encoding`, `sdc.sb.colbits_reach` |
| COLBITS | 0 | column boundary at 11/12 measured; 0 → 8 column bits under the inferred encoding, contradicts | boundary measured; relation inferred | fit L21-55, L56-60; `q.sdc.sb.rowcol_encoding` |
| REORDER | 0 | no XOR or swizzle among bits 5-27; plain row:bank:column whatever REORDER does | open | fit L141-142; `q.amap.reorder_meaning` |

## Open questions raised here

- `q.sdc.sb.zero_live`: is SD_SB = 0 the addressing config on this revision?
  Is RAM above 256 MiB reachable and distinct?
- `q.sdc.timing.offset`: do the SC/SD/SE/MRT timing fields encode cycles − 2?
- Already open: `q.sdc.sb.rowcol_encoding`, `q.sdc.sb.reorder_eightbank`,
  `q.sdc.sa.unnamed_bits`, `q.sdc.se.rl_encoding`.
- From the mapping (section 12): `q.amap.banklow_meaning`,
  `q.amap.reorder_meaning` and `q.amap.rowbits_colbits_encoding` stay open,
  with the relations marked there. `q.amap.alias_bits` also stays open: only
  the 0xC alias was timed at the DRAM.
- Answered by the R7 fit log: `q.amap.bank_bits`, `q.amap.row_col_split`,
  `q.amap.bank_xor` (none among bits 5-27) and `q.amap.page_policy` (open
  page).
