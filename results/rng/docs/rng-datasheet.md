# BCM2835 hardware RNG: register-level datasheet

All paths are relative to `device/`. Logs are in `ladder/results/`. Checked by
`python3 -I code/tools/doc-check.py --stats-log ladder/results/R14-stats-20261206-163739.log`
(see "How this document is checked" at the end).

## Overview

The BCM2835 RNG is a small APB block at ARM physical 0x20104000 (bus 0x7E104000) with five
32-bit registers at +0x00..+0x10: CTRL (enable, rate doubling, a bypass clock with divider, and
two six-bit fields with no visible effect), STATUS (a 20-bit warm-up counter and the count of
words waiting), DATA (pops one 32-bit word), FF_THRES (interrupt threshold in words) and INT_MASK
(a write-only interrupt-off bit). Words go through a 4-word FIFO. The interrupt is GPU IRQ 61
(pending 2 bit 29), a level that is set while the count is at or above the threshold.

At ARM program start, after a soft reboot or a full power cycle, the block is idle (CTRL 0,
STATUS 0x40000, nothing queued). A reader needs one write, CTRL ← 0x1. It then polls STATUS
until the count is nonzero and reads DATA once per counted word. The first word arrives about
0.92 s after the enable. After that the output is about 25.8 k words/s, or about 51.5 k
words/s with RBG2X set.

The document has four parts:

- **Observed at the interface.** Only results backed by hardware runs. Every table row cites a
  fact with a hardware verdict (SUPPORTS or REFUTES from the verdict harness) and the program
  and mode that reproduce it, or it is marked unknown (no fact verdict). Unknown rows still give
  the measured value and its log.
- **Output characterization.** Statistics of 9 MiB of captured words. These are properties of
  the delivered words only.
- **Hypotheses about the entropy source.** What might lie behind the interface. Every item is
  a hypothesis, with evidence for, evidence against and a deciding experiment.
- **How this document is checked.**

Conventions: "mode X" is the mode of `code/src/fields.c` (masks, ctrl, status, irq) or of the
timing code (fifo, rate, startup, startup-cold) that a program runs. Programs that do a single
job are cited as mode run (the whole program). A REFUTES verdict means the hardware contradicts
a source's claim named in the fact. The row then says what the hardware showed instead.

## Observed at the interface

### Address

| Item | Value | Evidence | Reproduce |
|---|---|---|---|
| ARM physical base | 0x20104000 | `rng.base.arm_addr` SUPPORTS (R2.enable, `R2-20261205-021130` line 43) | `r2-live.c` mode run |
| Bus base | 0x7E104000 | unknown (no fact verdict): `rng.base.bus_addr` comes from the device tree and Linux (ARM base + 0x5E000000); the ARM side never uses the bus address | — |
| Distinct registers | +0x00 .. +0x10 (span 0x14 bytes) | `rng.block.span` SUPPORTS (R2.extent, `R2-20261205-021130` line 1455) | `r2-live.c` mode run |
| +0x14 .. +0xFFC | read 0x00726E67, constant; writes of 0, ~0 and each single bit to +0x14/+0x18/+0x1C do not stick and change nothing else | unknown (no fact verdict): R1 sweeps, R2.extent, R5/R8 mode masks; +0x20.. were only read | `r1-dump.c` mode run, `r8-fields-all.c` mode masks |
| −0x100 .. −0x04 | read 0x00617673, the neighbouring block | unknown (no fact verdict): R1 and R3 sweeps (read only) | `r1-dump.c` mode run |

The register names (CTRL, STATUS, DATA, FF_THRES, INT_MASK) follow Linux `bcm2835-rng.c`.
Hardware ties each name to its offset by behavior: R2 for CTRL, STATUS and DATA (enable, count,
words), R5 and R7 for FF_THRES and INT_MASK (masks, interrupt).

### Register map

Start value: what each register reads at ARM program start, identical after a soft reboot
(pi-install) and after a full power cycle. Raw values are in "Start state" below. Whether these
are silicon reset values or firmware writes is unknown (the `rng.ctrl.reset`-style facts have no
verdict). Access and the writable mask come from writing all-0, all-1 and each single bit, reading
back, and restoring (mode masks).

| Offset | Name | Start value | Access | Width | Writable mask | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| +0x00 | CTRL | 0x00000000 | RW | 32 | 0x0FFFFF33 | `rng.ctrl.access` SUPPORTS; `rng.ctrl.reserved_mask` REFUTES (R5 ×2, R8 ×3) | `r8-fields-all.c` mode masks |
| +0x04 | STATUS | 0x00040000 | RW bits 19:0, RO 31:24 | 32 | 0x000FFFFF | `rng.status.access` SUPPORTS; `rng.status.rnd_val.access` SUPPORTS (R5 ×2, R8 ×3) | `r8-fields-all.c` mode masks |
| +0x08 | DATA | 0x00000000 (nothing generated yet) | RO, a read pops one word | 32 | none | `rng.data.access` SUPPORTS; `rng.data.read_pops_fifo` SUPPORTS (R2, R5, R8, R9) | `r8-fields-all.c` mode masks; `r9-fifo.c` mode fifo |
| +0x0C | FF_THRES | 0x00000010 | RW bits 4:0 | 32 | 0x0000001F | `rng.ff_thres.thresh.mask` SUPPORTS (R5 ×2, R8 ×3) | `r8-fields-all.c` mode masks |
| +0x10 | INT_MASK | 0x00000000 | bit 0 write-only, reads 0 | 32 | none (bit 0 has an effect but reads 0) | `rng.int_mask.reserved_mask` SUPPORTS; `rng.int_mask.int_off.mask` SUPPORTS (R5, R7, R8) | `r8-fields-all.c` modes masks, irq |
| +0x14 .. +0x1C (to +0xFFC) | — | 0x00726E67 | RO (writes ignored) | 32 | none | unknown (no fact verdict); see Address | `r8-fields-all.c` mode masks |

### Start state at ARM program start

Raw values from the first guarded sweep of each dump, taken before any write (`S1` lines 75–82
of each log). Reading DATA pops the FIFO; with the count at 0 it read 0. No fact covers start
values (the reset facts are unresolved), so every row is marked unknown (no fact verdict).

Soft reboot (pi-install), R1 (`code/tests/r1-dump.c`, mode run):

| Offset | Name | `R1-20261205-020111` (after H0) | `R1-20261205-020232` (after H0) | `R1-20261205-020337` (after `x-r1-leave-enabled`) | `R1-20261205-020447` (after `x-r1-leave-enabled`) | Evidence |
|---|---|---|---|---|---|---|
| +0x00 | CTRL | 0x00000000 | 0x00000000 | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x04 | STATUS | 0x00040000 | 0x00040000 | 0x00040000 | 0x00040000 | unknown (no fact verdict) |
| +0x08 | DATA | 0x00000000 | 0x00000000 | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x0C | FF_THRES | 0x00000010 | 0x00000010 | 0x00000010 | 0x00000010 | unknown (no fact verdict) |
| +0x10 | INT_MASK | 0x00000000 | 0x00000000 | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x14 | — | 0x00726E67 | 0x00726E67 | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |
| +0x18 | — | 0x00726E67 | 0x00726E67 | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |
| +0x1C | — | 0x00726E67 | 0x00726E67 | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |

The fixture `x-r1-leave-enabled` (`XR1-20261205-020308`, `XR1-20261205-020417`) left CTRL 0x1,
STATUS 0x040FFFFF (4 words queued) and FF_THRES 0xB. After the soft reboot all were back to the
values above. Every word was constant across all three sweeps in every R1 run.

Full power cycle, then one H0 run, R3 (`code/tests/r3-cold-dump.c`, mode run; receipts
`R3-cold-receipt-20261205-022207`, `R3-cold-receipt-20261205-022636`, both VERDICT PASS,
showing that H0 and the host layer never reference the block). The R8 cold run
`R8-20261205-072408` (`NOTE START` lines) and the R14 cold captures (`R14-20261206-155639`,
`R14-20261206-161920`) read the same values.

| Offset | Name | `R3-20261205-022207` (cold #1) | `R3-20261205-022636` (cold #2) | Evidence |
|---|---|---|---|---|
| +0x00 | CTRL | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x04 | STATUS | 0x00040000 | 0x00040000 | unknown (no fact verdict) |
| +0x08 | DATA | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x0C | FF_THRES | 0x00000010 | 0x00000010 | unknown (no fact verdict) |
| +0x10 | INT_MASK | 0x00000000 | 0x00000000 | unknown (no fact verdict) |
| +0x14 | — | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |
| +0x18 | — | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |
| +0x1C | — | 0x00726E67 | 0x00726E67 | unknown (no fact verdict) |

The cold and soft start states are identical: the generator is off (CTRL 0, count 0) and STATUS
holds 0x40000. The firmware on this SD card does not enable the RNG, so a reader must.

### Enable sequence and minimal reader

Program: `code/tests/r4-reader.c`. It is one C file whose only include is libpi's `rpi.h` (the
host layer's basic MMIO `GET32`/`PUT32` and UART `printk`). It uses no timer, no harness and no
generated headers. Every register access it makes, in order:

| # | Offset | Register | R/W | Value | Reason | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 1 | +0x00 | CTRL | W | 0x00000001 | Set RBGEN (bit 0) to start the generator. At program start CTRL is 0, and the count stays 0 while RBGEN is clear, so this write is required. It is a plain write, not read-modify-write, because CTRL reads 0 at start. | `rng.ctrl.rbgen.mask` SUPPORTS (R2.enable, `R2-20261205-021130` lines 41–43; R6, R8) | `r4-reader.c` mode run |
| 2 | +0x04 | STATUS | R (repeated) | — | Poll until bits 31:24 (the available-word count n) are nonzero, so no word is read before one is reported. | `rng.status.rnd_val.shift` SUPPORTS (R2.count_tracks_reads, `R2-20261205-021130` lines 329–331) | `r4-reader.c` mode run |
| 3 | +0x08 | DATA | R, n times | — | Each read returns one 32-bit word and lowers the count by one, so n reads after a STATUS read of n never read an empty FIFO. Steps 2–3 repeat until 1024 words are read. | `rng.data.offset` SUPPORTS (line 304); `rng.data.read_pops_fifo` SUPPORTS (line 330) | `r4-reader.c` mode run |
| 4 | +0x00 | CTRL | W | 0x00000000 | Cleanup only: stop the generator so the block is left as found. Queued words stay, and a soft reboot resets the block anyway. Not needed to read words. | `rng.disable.sequence` SUPPORTS (R9.disable_queued, `R9-20261205-080917`) | `r4-reader.c` mode run; `r9-fifo.c` mode fifo |

What is not written, and why:

- **STATUS (warm-up count) is not written.** Linux writes STATUS ← 0x40000 before enabling. At
  program start STATUS already holds 0x40000. R2.enable_ctrl_only showed that CTRL ← 1 alone from
  that state gives the first word after 922860 µs, the same as with the STATUS write
  (924051–926233 µs) (`R2-20261205-021130` lines 15, 28–44). A previous program can leave the
  warm field at 0xFFFFF, after which CTRL ← 1 alone gives a word within 1–2 µs, but a soft reboot
  restores 0x40000 (R1).
- **FF_THRES and INT_MASK are not written.** They only affect the interrupt (see Interrupt); a
  polling reader does not use it.

Hardware runs of this exact file (sha256 of `r4-reader.c`
f6a110af108c50d413f0264aef2a7136fe4fcff1300f2dd0bb48d854d12e8646 in every run). The binary was
rebuilt once with the source unchanged, because host-layer rungs H10–H12 changed the linked host
library, so two `r4-reader.bin` sha256 values exist:

- b5ea9767f7393545146e26ff0e2140916505b126adf23250d6f7292d4d6f8198: the R4 runs
  (`R4-20261205-023027`, `R4-20261205-023537`).
- 80b3a431931fdddf14e42c2522180fe01d0fdd629f94f650339ebf89813b95ed: the R16 fresh cold rerun
  (`R16-20261206-172203`). This is the current build.

| Log | Boot | Result | Evidence |
|---|---|---|---|
| `R4-20261205-023027` | soft reboot | 1024 words, 0 consecutive repeats; first nonzero STATUS 0x010FFFFF after 1263550 STATUS reads; the count never exceeded 1 while reading and printing nothing | unknown (no fact verdict; checks R4.reader PASS) |
| `R4-20261205-023537` | full power cycle + H0, with the reader as the next hardware run (receipt `R4-cold-receipt-20261205-023537`, VERDICT PASS: sha256 values recorded before the cycle and equal at the run; H0 and the host layer never reference the block) | enable write line 9, cleanup write line 10, 1024 words on lines 11–1034, 0 consecutive repeats (line 1037); first nonzero STATUS 0x010FFFFF after 1263510 STATUS reads (line 1035); 1024 batches, count never above 1 (line 1036) | unknown (no fact verdict; checks R4.cold_reader PASS) |
| `R16-20261206-172203` | fresh cold rerun: first hardware run after a logged full power cycle + H0 (receipt `R16-cold-receipt-20261206-172203`, VERDICT PASS; r4-reader.bin 80b3a431…, r4-reader.c f6a110af…, both recorded before the cycle and equal at the run; H0 and the host layer never reference the block) | writes in the order and with the values of the table above: CTRL ← 0x1 (line 9), then CTRL ← 0x0 (line 10); 1024 words on lines 11–1034, 0 consecutive repeats (line 1037); first nonzero STATUS 0x010FFFFF after 1268191 STATUS reads (line 1035); 1024 batches, count never above 1 (line 1036) | unknown (no fact verdict; check R16.cold_reader_rerun PASS) |

**Fresh cold reruns.** The two final reruns, each the first hardware run after its own logged
full power cycle, matched this document: `R15-20261206-170540` (receipt
`R15-cold-receipt-20261206-170540`, VERDICT PASS) printed every FIELD line PASS, matching the
Field test table (30 of 30, `doc-check.py --fields-log` (f) PASS), and `R16-20261206-172203`
(receipt `R16-cold-receipt-20261206-172203`, VERDICT PASS) made the reader's register accesses
in the order and with the values of the table above and printed 1024 words with 0 consecutive
repeats.

The reader prints its two CTRL writes as `R4 WRITE CTRL(+0x0) <- …`, then `W <i> <word>` for
each word, then the STATUS-poll statistics and `R4 RESULT words=… consecutive repeats=…`. Words
are stored in RAM while reading and printed after the cleanup write, so the UART does not pace
the reads. That is why the cleanup write appears in the log before the words.

### Field tables

There is one table per register. Every row cites the fact(s) whose hardware verdict backs it,
with the verdict and the runs, and names the program and fields mode (`code/src/fields.c`, modes
masks, ctrl, status, irq) that reproduces it. The per-rung wrappers are `code/tests/r5-masks.c`
(mode masks), `code/tests/r6-effects.c` (modes ctrl, status) and `code/tests/r7-irq.c` (mode
irq). `code/tests/r8-fields-all.c` runs all four. Rows with no verdict are marked unknown, with
what was tried. Start values are at ARM program start (R1, R3, R5, R8 `START` lines).
"Writable" is the set of bits that read back 1 after their single-bit write and 0 after a write of
0 (mode masks; R5 logs `R5-20261205-030127`, `R5-20261205-030223`; R8 `R8-20261205-065603`,
`R8-20261205-071201` and the cold run `R8-20261205-072408`). `code/tools/doc-fields-check.py`
(R8's checker) also checks these tables.

#### +0x00 CTRL (start 0x00000000, writable 0x0FFFFF33)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:0 | (whole register) | RW | 0x00000000 | 0x0FFFFF33 | The entry value, written back, reads back equal. | `rng.ctrl.access` SUPPORTS (R5, R8) | `r8-fields-all.c` mode masks |
| 31:28 | reserved | RO, reads 0 | 0 | 0 | Read 0 after every write (0, ~0, each single bit). The spec's "bits 31:2 reserved" is wrong: bits 27:8 and 5:4 are writable. The bits that always read 0 are 0xF00000CC. | `rng.ctrl.reserved_mask` REFUTES (R5 ×2, R8) | `r8-fields-all.c` mode masks |
| 27:22 | `COMBLK2_OSC_DIS` | RW | 0 | 0x0FC00000 | No effect seen: with 0x3F set, the rate and the word statistics (consecutive equal words, OR/AND, one-bit fraction over 4096 words) match the cleared setting. | `rng.ctrl.comblk2_osc_dis.mask` SUPPORTS (R5, R8); `rng.ctrl.comblk_osc_dis.effect` REFUTES (R6 ×2, R8) | `r8-fields-all.c` modes masks, ctrl |
| 21:16 | `COMBLK1_OSC_DIS` | RW | 0 | 0x003F0000 | Same as bits 27:22: no change in rate or word statistics, alone or together with them. | `rng.ctrl.comblk1_osc_dis.mask` SUPPORTS (R5, R8); `rng.ctrl.comblk_osc_dis.effect` REFUTES (R6 ×2, R8) | `r8-fields-all.c` modes masks, ctrl |
| 15:8 | JCLK_BYP_DIV_CNT | RW | 0 | 0x0000FF00 | Has an effect only with JCLK_BYP_SEL=1 and SRC=1. There, rate · 2(n+1) ≈ 581.8 k words/s for n = 1..255 (n=1 145453, n=255 1135 words/s), but n=0 gives 282351 words/s (product 564.7 k), so the strict 2(n+1) divider claim fails at n=0. No effect with SEL=0. | `rng.ctrl.jclk_byp_div_cnt.mask` SUPPORTS (R5, R8); `rng.ctrl.jclk_byp_div_cnt.effect` REFUTES (R6 ×2, R8) | `r8-fields-all.c` modes masks, ctrl |
| 7:6 | reserved | RO, reads 0 | 0 | 0 | Read 0 after every write (part of the 0xF00000CC set). | `rng.ctrl.reserved_mask` REFUTES (R5 ×2, R8) | `r8-fields-all.c` mode masks |
| 5 | JCLK_BYP_SRC | RW | 0 | 0x00000020 | With JCLK_BYP_SEL=1: SRC=1 gives the divided clock (rates above); SRC=0 gives no word in 5 s at any DIV_CNT. | `rng.ctrl.jclk_byp_src.mask` SUPPORTS (R5, R8); `rng.ctrl.jclk_byp_src.effect` SUPPORTS (R6 ×2, R8) | `r8-fields-all.c` modes masks, ctrl |
| 4 | JCLK_BYP_SEL | RW | 0 | 0x00000010 | 1 replaces the default clocking (~25.9 k words/s, drifting ~0.3 %) with the bypass clock selected by SRC/DIV_CNT (steady to ±1 word/s). | `rng.ctrl.jclk_byp_sel.mask` SUPPORTS (R5, R8); `rng.ctrl.jclk_byp_sel.effect` SUPPORTS (R6 ×2, R8) | `r8-fields-all.c` modes masks, ctrl |
| 3:2 | reserved | RO, reads 0 | 0 | 0 | Read 0 after every write. | `rng.ctrl.reserved_mask` REFUTES (R5 ×2, R8) | `r8-fields-all.c` mode masks |
| 1 | RBG2X | RW | 0 | 0x00000002 | Writable, start 0 (the rate effect is in the next row). | `rng.ctrl.rbg2x.mask` SUPPORTS (R5, R8) | `r8-fields-all.c` mode masks |
| 1 | RBG2X rate effect | RW | 0 | 0x00000002 | With JCLK_BYP_SEL=0, setting RBG2X raises the delivered-word rate about twofold. R8.rbg2x_increase uses 10 brackets of 1 s windows at CTRL 0x1/0x3/0x1 and 10 interleaved sham 0x1/0x1/0x1 brackets. It passed after a logged full power cycle in `R8-20261205-072408` (receipt `R8-cold-receipt-20261205-072408`): on 51592–51828 words/s vs off 25785–25926, every on-rate above both neighbouring off-rates, ratio on/mean(offs) 1.9985–2.0034, sham ratios 0.9984–1.0020 (control: max sham < min real). The soft-reboot run `R8-20261205-071201` gave the same. Whether the factor is exactly 2 is unknown: the ratio wanders by ~±0.3 % between 1 s windows (`XRBG2X-20261205-070208`: 1.9958–2.0026). R6's criterion (2 inside a 5-trial range-ratio interval) therefore gave SUPPORTS in R6 ×2 and REFUTES in `R8-20261205-065603` by chance, and was dropped for R8; `rng.ctrl.rbg2x.effect` keeps those historical verdicts, and `q.rng.rbg2x_rate` is open. With JCLK_BYP_SEL=1 SRC=1 there is no effect (ratio 1.0000, XRBG2X, an experiment without a verdict). What RBG2X trades is in the hypotheses section. Tried: R6 range-ratio test (unstable), XRBG2X paired windows, R8 brackets. | unknown (no fact verdict for the increase); check R8.rbg2x_increase PASS (`R8-20261205-072408`, `R8-20261205-071201`) | `r8-fields-all.c` mode ctrl (rbg2x_increase brackets) |
| 0 | RBGEN | RW | 0 | 0x00000001 | 1 starts the generator (first word after ~0.92 s from STATUS 0x40000); 0 stops new words (count stays 0 for 2 s after a drain); queued words stay. | `rng.ctrl.rbgen.mask` SUPPORTS (R6 ×2, R8) | `r8-fields-all.c` mode ctrl |

#### +0x04 STATUS (start 0x00040000, writable 0x000FFFFF)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:0 | (whole register) | RW (bits 19:0) | 0x00040000 | 0x000FFFFF | The entry value, written back, reads back equal. | `rng.status.access` SUPPORTS (R5, R8) | `r8-fields-all.c` mode masks |
| 31:24 | RND_VAL | RO | 0 | 0 | Words available in the FIFO: grows from 0 after RBGEN is set, at most 4 unread, and drops by 1 per DATA read (4→3→2→1→0 with RBGEN clear). Writes never change it. | `rng.status.rnd_val.mask` SUPPORTS (R6 ×2, R8); `rng.status.rnd_val.access` SUPPORTS (R5, R8) | `r8-fields-all.c` modes status, masks |
| 23:20 | reserved | RO, reads 0 | 0 | 0 | Read 0 after every write. | `rng.status.reserved_mask` SUPPORTS (R5, R8) | `r8-fields-all.c` mode masks |
| 19:0 | WARM_CNT | RW | 0x40000 | 0x000FFFFF | Counts up from the written value while RBGEN is set (~850 k counts/s) and holds while it is clear. The first word comes when it reaches 0xFFFFF, so a larger value means a shorter wait (0x0 1.23 s, 0x1000 1.22 s, 0x10000 1.15 s, 0x40000 0.92 s). The source's reading (a warm-up that discards initial output, with larger values waiting longer) is refuted. | `rng.status.warm_cnt.mask` SUPPORTS (R5, R8); `rng.warmup.purpose` REFUTES (R6 ×2, R8) | `r8-fields-all.c` modes masks, status |

#### +0x08 DATA (start 0x00000000, writable none)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:0 | RNG_NUM | RO | 0x00000000 (FIFO empty) | 0 | Each read with a nonzero count returns the next word. 4096 words OR to 0xFFFFFFFF and AND to 0, with no consecutive repeats. 34 writes (0, ~0, each bit) are never read back and leave the count at 0. | `rng.data.access` SUPPORTS (R5, R8); `rng.data.rng_num.mask` SUPPORTS (R6 ×2, R8) | `r8-fields-all.c` modes masks, status |

#### +0x0C FF_THRES (start 0x00000010, writable 0x0000001F)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:5 | reserved | RO, reads 0 | 0 | 0 | Writing 0xFFFFFFFF reads back 0x1F. | `rng.ff_thres.thresh.mask` SUPPORTS (R5, R8) | `r8-fields-all.c` mode masks |
| 4:0 | THRESH | RW | 0x10 | 0x0000001F | Interrupt threshold in words: the RNG interrupt asserts when the count reaches THRESH (FF_THRES 1/2/3/4 → first set at count 1/2/3/4 in every trial). 0 asserts at count 0. Values above 4 (5, 8, 0x10) assert only when the 4-word FIFO is full. | `rng.ff_thres.thresh.mask` SUPPORTS (R5, R8); `rng.ff_thres.unit` SUPPORTS (R7, R8); `rng.irq.trigger` SUPPORTS (R7, R8) | `r8-fields-all.c` modes masks, irq |

#### +0x10 INT_MASK (start 0x00000000, writable none)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:1 | reserved | reads 0 | 0 | 0 | No bit reads back a written 1. Writing 0x10000 (the VC header's INT_ENABLE) has no effect on the interrupt. | `rng.int_mask.reserved_mask` SUPPORTS (R5, R8) | `r8-fields-all.c` modes masks, irq |
| 0 | INT_OFF | WO (reads 0) | 0 | 0 (write-only) | Writing 1 masks the RNG interrupt (pending 2 bit 29 clears with the FIFO full and FF_THRES 1); writing 0 unmasks it. The bit always reads 0, so its state cannot be read back. | `rng.int_mask.int_off.mask` SUPPORTS (R7, R8); `rng.int_mask.int_off.polarity` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |

#### +0x14 .. +0x1C (and up to +0xFFC)

| Bits | Name | Access | Start | Writable | Effect | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 31:0 | — | reads 0x00726E67 | 0x00726E67 | 0 | Unknown (no function found). Every write of 0, ~0 and each single bit to +0x14, +0x18 and +0x1C read back 0x00726E67, and CTRL/FF_THRES/INT_MASK did not change across them (R5.tail_mask, R8.masks PASS; R5 ×2, R8). No fact covers it. Tried: the R5 writable-bit pattern set, with bracketing reads of the named registers. | unknown, no fact | `r8-fields-all.c` mode masks |

### Field test (all fields in one program)

    hwctl run code/tests/r8-fields-all.bin --tag R8 --timeout 600

(The R15 rerun used the same binary with `--tag R15`.) `code/tests/r8-fields-all.c` runs the
fields modes masks, ctrl, status and irq in turn (about 330 s). It prints:

- the start value of +0x00..+0x1C (`NOTE START` lines);
- the RBG2X brackets (`BRACKET real|sham <i>` lines, with CTRL written and read back, words,
  words/s and the ratio of every window);
- the line `CHECK rbg2x_increase PASS|FAIL`;
- one line per claimed field:

      FIELD <reg>.<field> PASS|FAIL <fact> <mode> verdict=<this run> expected=<R5–R7 verdict>

PASS means the fact's verdict in this run equals the one the accepted R5–R7 logs gave. An
expected REFUTES is a finding above, and it must recur. R6's exact-doubling check
(`rng.ctrl.rbg2x.effect`) is not run; mode ctrl runs the rbg2x_increase brackets in its place
(see the RBG2X rate-effect row).

The claimed fields, one FIELD line each, with the verdict every run must reproduce:

| FIELD line | Fact and expected verdict | Mode | `R8-20261205-072408` (cold) | Reproduce |
|---|---|---|---|---|
| `FIELD CTRL.access` | `rng.ctrl.access` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.reserved` | `rng.ctrl.reserved_mask` REFUTES | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.RBG2X.mask` | `rng.ctrl.rbg2x.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.COMBLK1_OSC_DIS` | `rng.ctrl.comblk1_osc_dis.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.COMBLK2_OSC_DIS` | `rng.ctrl.comblk2_osc_dis.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.JCLK_BYP_DIV_CNT` | `rng.ctrl.jclk_byp_div_cnt.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.JCLK_BYP_SRC` | `rng.ctrl.jclk_byp_src.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.JCLK_BYP_SEL` | `rng.ctrl.jclk_byp_sel.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD STATUS.access` | `rng.status.access` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD STATUS.RND_VAL.access` | `rng.status.rnd_val.access` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD STATUS.WARM_CNT.mask` | `rng.status.warm_cnt.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD STATUS.reserved` | `rng.status.reserved_mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD DATA.access` | `rng.data.access` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD FF_THRES.THRESH.mask` | `rng.ff_thres.thresh.mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD INT_MASK.reserved` | `rng.int_mask.reserved_mask` SUPPORTS | masks | PASS | `r8-fields-all.c` mode masks |
| `FIELD CTRL.RBGEN` | `rng.ctrl.rbgen.mask` SUPPORTS | ctrl | PASS | `r8-fields-all.c` mode ctrl |
| `FIELD CTRL.JCLK_BYP_SEL.effect` | `rng.ctrl.jclk_byp_sel.effect` SUPPORTS | ctrl | PASS | `r8-fields-all.c` mode ctrl |
| `FIELD CTRL.JCLK_BYP_SRC.effect` | `rng.ctrl.jclk_byp_src.effect` SUPPORTS | ctrl | PASS | `r8-fields-all.c` mode ctrl |
| `FIELD CTRL.JCLK_BYP_DIV_CNT.effect` | `rng.ctrl.jclk_byp_div_cnt.effect` REFUTES | ctrl | PASS | `r8-fields-all.c` mode ctrl |
| `FIELD CTRL.COMBLK_OSC_DIS.effect` | `rng.ctrl.comblk_osc_dis.effect` REFUTES | ctrl | PASS | `r8-fields-all.c` mode ctrl |
| `FIELD STATUS.RND_VAL` | `rng.status.rnd_val.mask` SUPPORTS | status | PASS | `r8-fields-all.c` mode status |
| `FIELD DATA.RNG_NUM` | `rng.data.rng_num.mask` SUPPORTS | status | PASS | `r8-fields-all.c` mode status |
| `FIELD STATUS.WARM_CNT.effect` | `rng.warmup.purpose` REFUTES | status | PASS | `r8-fields-all.c` mode status |
| `FIELD IRQ.bank` | `rng.irq.bank` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD IRQ.bit` | `rng.irq.bit` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD IRQ.gpu_number` | `rng.irq.gpu_number` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD FF_THRES.THRESH.trigger` | `rng.irq.trigger` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD FF_THRES.THRESH.unit` | `rng.ff_thres.unit` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD INT_MASK.INT_OFF` | `rng.int_mask.int_off.mask` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |
| `FIELD INT_MASK.INT_OFF.polarity` | `rng.int_mask.int_off.polarity` SUPPORTS | irq | PASS | `r8-fields-all.c` mode irq |

Runs of `r8-fields-all`:

| Log | Boot | Result | Evidence |
|---|---|---|---|
| `R8-20261205-065603` | soft reboot, old RBG2X criterion | 30 of 31 PASS, `CTRL.RBG2X.effect` FAIL (criterion since replaced) | unknown (superseded program) |
| `R8-20261205-071201` | soft reboot, current program | 30 of 30 FIELD PASS, `CHECK rbg2x_increase PASS` | unknown (no fact verdict; all FIELD verdicts as expected) |
| `R8-20261205-072408` | first hardware run after a logged full power cycle (receipt `R8-cold-receipt-20261205-072408`, VERDICT PASS) | START +0x00..+0x1C = 0, 0x40000, 0, 0x10, 0, 0x726E67 ×3; 30 of 30 FIELD PASS (30 SUPPORTS, the 4 expected REFUTES, 0 INCONCLUSIVE), `CHECK rbg2x_increase PASS` | unknown (no fact verdict; all FIELD verdicts as expected) |
| `R15-20261206-165352` | first hardware run after a logged full power cycle (receipt `R15-cold-receipt-20261206-165352`, VERDICT PASS) | 29 of 30 FIELD PASS: `STATUS.WARM_CNT.effect` came back INCONCLUSIVE because its drift control required the two 3-trial 0x1000 latency ranges to overlap exactly (they missed by 278 µs). The control now allows the ranges to be up to 6000 µs apart (`WARM_TOL_US` in `code/src/fields.c`, from the R11 fit's maximum re-enable residual of 5.7 ms); the expected verdict is unchanged. The run's observations were deleted (known control bug); the log is kept | unknown (superseded program) |
| `R15-20261206-170540` | first hardware run after a logged full power cycle (receipt `R15-cold-receipt-20261206-170540`, VERDICT PASS; r8-fields-all.bin sha256 a413441e…, fields.c f24a564b…) | START +0x00..+0x1C = 0, 0x40000, 0, 0x10, 0, 0x726E67 ×3; 30 of 30 FIELD PASS (30 SUPPORTS, the 4 expected REFUTES, 0 INCONCLUSIVE), `CHECK rbg2x_increase PASS` | unknown (no fact verdict; all FIELD verdicts as expected) |

The `STATUS.WARM_CNT.effect` test compares 3 re-enable latencies at 0x40000 against 3 at 0x1000 run before and after them. Its drift control requires the two 0x1000 sets to lie within 6000 µs of each other (the R11 fit's largest re-enable residual is 5.7 ms); the 0x40000 latency is about 300 ms shorter, far outside that tolerance.

### FIFO

Measured by `code/tests/r9-fifo.c` (timing mode fifo), log `R9-20261205-080917` (soft reboot;
ARM 700 MHz and CORE 250 MHz from the firmware; cycle counter 699.994–700.001 counts/µs against
the 1 MHz system timer; `CLK` lines at start and end). Rerun:

    hwctl run code/tests/r9-fifo.bin --tag R9 --timeout 300

| Result | Measurement (R9-20261205-080917) | Fact and verdict | Reproduce |
|---|---|---|---|
| Depth is 4 words; a full FIFO left unread stays at 4 | Warm field 0xFFFFF, CTRL=0x1 and then CTRL=0x31 (JCLK_BYP_SEL=1 SRC=1 DIV_CNT=0), no DATA read for 2 s, STATUS read every 1 ms: max count 4 in both, reached by the first poll (1 ms), and all of the last 1000 polls read 4. The count never goes above 4, so words made while the FIFO is full are not counted. | `rng.fifo.depth` SUPPORTS (`max4_4_tailfull`) | `r9-fifo.c` mode fifo, check depth |
| One word per DATA read | After each hold, CTRL=0x0, then STATUS/DATA pairs: count 4→3→2→1→0 with 4 different words, in both settings. | `rng.data.read_pops_fifo` SUPPORTS (`pops4_4`) | `r9-fifo.c` mode fifo, check drain |
| An empty read returns one repeated value | RBGEN clear, count 0: 1000 DATA reads all returned 0x4663FDDC; STATUS 0x000FFFFF before and after every read (the count stays 0). At ARM program start, with nothing generated since reset, DATA reads 0x0 (entry line). | `rng.data.empty_read.value` SUPPORTS (`0x4663fddc`) | `r9-fifo.c` mode fifo, check empty_read |
| An empty read does not stall the bus | Cycles per read (min/median/max): empty DATA 247/248/251 (353/354/359 ns); FF_THRES 256/257/269; DATA with a word available (4 per refill, RBGEN clear, 1000 reads) 238/244/254. The slowest empty read is within the slowest reference read. | `rng.data.empty_read.no_stall` SUPPORTS (`251cyc_vs_269cyc`) | `r9-fifo.c` mode fifo, check empty_read |
| During warm-up DATA returns one repeated value | STATUS warm 0x0, CTRL=0x1: 1000 timed DATA reads 0–1356 µs after the enable, all with count 0 before and after: all 0x6C0C0212 (247/248/251 cycles). The first word came 1233863 µs after the enable. | `rng.warmup.output_during_warmup` SUPPORTS (`0x6c0c0212`) | `r9-fifo.c` mode fifo, check empty_read_warmup |
| CTRL=0x0 stops new words | FIFO full, CTRL=0x0: count 4 for the next 1 s (1 ms polls); after draining, 0 for 1 s. Control: the same 1 s trace with CTRL=0x1 after a drain went back up to 4. | `rng.disable.sequence` SUPPORTS (`stops`) | `r9-fifo.c` mode fifo, check disable_queued |
| Disable keeps queued words | Count 4 before CTRL=0x0 and right after; 4 different words drained, one per read. | `rng.ctrl.rbgen.clear_keeps_fifo` SUPPORTS (`kept4_of4_drained4`) | `r9-fifo.c` mode fifo, check disable_queued |
| Re-enable keeps queued words | FIFO full → CTRL=0x0 → CTRL=0x1: count 4 right after, 4 words drained. The next word came 38 µs after the re-enable with STATUS not rewritten (warm 0xFFFFF, no new warm-up). It came 925979 µs after it when STATUS warm 0x40000 was written between disable and re-enable (a full warm-up from 0x40000), with the 4 queued words still delivered first. | `rng.ctrl.rbgen.reenable_keeps_fifo` SUPPORTS (`drained4_4`) | `r9-fifo.c` mode fifo, check reenable_queued |
| STATUS writes don't change the count | FIFO full, RBGEN clear: STATUS ← 0x040FFFFF, 0xFF0FFFFF, 0x000FFFFF, 0x00040000 → count 4 before and after each, 4 words drained afterwards. | `rng.status.rnd_val.access` SUPPORTS (`count_unchanged`) | `r9-fifo.c` mode fifo, check status_write_queued |
| A STATUS warm write while running restarts the warm-up and keeps the queue | RBGEN set, 2 of 4 words read, STATUS ← 0x40000: read back 0x02040001 1.2 µs later (warm 0x40001, count 2 unchanged). The count stayed 2 for 924 ms, then rose to 4 (first increase 924847 µs after the write). | `rng.status.access` SUPPORTS (`warm0x40001_cnt2_2`) | `r9-fifo.c` mode fifo, check status_write_queued |
| Order of words | Not observable: the words are random and nothing at the interface records when a word was generated or which slot holds it, so first-in-first-out cannot be tested from the values. Only the count (one per read) is observable. | unknown (not observable at the interface) | — |
| Empty-read value vs earlier words | In `R9-20261205-080917` the repeated empty-read value 0x4663FDDC equals the *first* of the four words of the drain just before it (the `depth_fast` drain), not the last. Seen in one run; in `R9-20261205-080620` that drain was not printed. What this suggests is hypothesis H7. | unknown (one observation, no fact or check) | `r9-fifo.c` mode fifo |
| Clearing RBGEN alone with JCLK_BYP_SEL=1 | `code/tests/x-bypass-stop.c` (`XBYPSTOP-20261205-080804`): with CTRL=0x30 or 0xFF30 (RBGEN clear, JCLK_BYP_SEL=1 SRC=1) words keep arriving at the bypass rate, even from idle (one word per ~881 µs at DIV_CNT 255), and drains with 0x30 popped 6 words from count 4. Writing CTRL=0x0 stopped words in every case. So stop the generator with CTRL=0x0, not by clearing RBGEN alone (`q.rng.rbgen_bypass` open). | unknown (experiment, no fact verdict) | `x-bypass-stop.c` mode run |

### Output rate

Measured by `code/tests/r10-rate.c` (timing mode rate), log `R10-20261205-115644` (soft reboot;
the `CLK` lines at start and end show identical ARM and CORE rates). Rerun:

    hwctl run code/tests/r10-rate.bin --tag R10 --timeout 900

The tables below are generated from the log by
`python3 -I code/tools/r10-rate-table.py ladder/results/R10-20261205-115644.log`. No fact covers
a rate, so every row is marked unknown (no fact verdict) and still gives the measured value.

Method. For each setting: CTRL ← 0x0, drain, STATUS warm ← 0xFFFFF (no warm-up), CTRL ←
setting, drain to an empty poll. Then a loop of STATUS read + cycle-counter read (+ DATA reads)
runs until there are 100000 resolved intervals. A word is resolved when the poll that sees it
shows count 1 and the poll before showed count 0; it is stamped with the cycle counter at that
poll. An interval is resolved when two consecutive words are. Polls with count > 1 (backlog
events) and count-1 polls not preceded by an empty one (unbracketed) are counted and kept out of
the histogram; there were none at any setting. "words/s (all words)" is all words read over the
system-timer (1 MHz) duration of the loop. "resolved only" is resolved intervals divided by the
sum of resolved intervals (cycle counter), shown beside it as the check's control (agreement
within 1 percent; worst 6 ppm). An interval's timestamp is uncertain by one poll period
(0.70–1.03 µs here, from the `polls` count and duration in each `RATE` line). The histograms
show that quantisation as alternately empty bins; the min–max spread of 1.0–1.9 µs is one to
three poll periods.

Checks in that log: `R10.rate` PASS ×9 (8 settings + SEL=1 SRC=0), `R10.sample_count` PASS ×8,
`R10.clocks_same_run` PASS, `R10.arm_clock` PASS. No fact verdicts (the rung settles none).

ARM 700 MHz, CORE 250 MHz (GET_CLOCK_RATE, start and end); cycle counter 699.998 counts/µs (mean of 10 × 100 ms windows against the 1 MHz system timer). Log `R10-20261205-115644`.

| CTRL | words/s (all words) | words/s (resolved only) | words read | resolved intervals | backlog events (words) | min / median / max interval | ARM / CORE | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|---|---|
| 0x1 | 25769 | 25769 (0 ppm) | 100001 in 3.881 s | 100000 | 0 (0) | 37.863 / 38.802 / 39.740 µs (26504 / 27161 / 27818 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s0 | `code/tests/r10-rate.c` mode rate |
| 0x3 | 51477 | 51477 (0 ppm) | 100001 in 1.943 s | 100000 | 0 (0) | 18.544 / 19.324 / 20.263 µs (12981 / 13527 / 14184 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s1 | `code/tests/r10-rate.c` mode rate |
| 0x31 | 282352 | 282352 (0 ppm) | 100001 in 0.354 s | 100000 | 0 (0) | 3.124 / 3.331 / 4.120 µs (2187 / 2332 / 2884 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s2 | `code/tests/r10-rate.c` mode rate |
| 0x131 | 145455 | 145454 (6 ppm) | 100001 in 0.688 s | 100000 | 0 (0) | 6.196 / 6.769 / 7.553 µs (4337 / 4738 / 5287 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s3 | `code/tests/r10-rate.c` mode rate |
| 0x331 | 72727 | 72727 (0 ppm) | 100001 in 1.375 s | 100000 | 0 (0) | 13.069 / 13.700 / 14.431 µs (9148 / 9590 / 10102 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s4 | `code/tests/r10-rate.c` mode rate |
| 0x731 | 36364 | 36364 (0 ppm) | 100001 in 2.750 s | 100000 | 0 (0) | 26.819 / 27.552 / 28.180 µs (18773 / 19286 / 19726 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s5 | `code/tests/r10-rate.c` mode rate |
| 0xf31 | 18182 | 18182 (0 ppm) | 100001 in 5.500 s | 100000 | 0 (0) | 54.320 / 55.000 / 55.680 µs (38024 / 38500 / 38976 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s6 | `code/tests/r10-rate.c` mode rate |
| 0xff31 | 1136 | 1136 (0 ppm) | 100001 in 88.000 s | 100000 | 0 (0) | 879.318 / 880.003 / 880.683 µs (615521 / 616000 / 616476 cycles) | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` RATE/IVL/HIST s7 | `code/tests/r10-rate.c` mode rate |
| 0x11 (SEL=1 SRC=0) | 0 words in a 5 s window | — | — | — | — | — | 700 / 250 MHz | unknown (no fact verdict); `R10-20261205-115644` NOSRC | `code/tests/r10-rate.c` mode rate |

Histograms of the resolved intervals (64 bins from the minimum, bin width chosen so the bins reach the 99.9th percentile, plus an overflow bin). Each line: bin lower edge in µs, then the 8 counts of that line's bins.

CTRL 0x1: origin 26504 cycles, bin width 19 cycles (27.1 ns), overflow 92, sum 100000

```
    37.863 µs       3      7     13     59      7    165      0    343
    38.080 µs       0    676      0   1368      0   1486      0   1692
    38.297 µs       0   2007      0   1967      1   2225      4   1738
    38.514 µs    1492   1851   2932   3147   7032      2   9105      3
    38.732 µs    5932      0  10336      0   7530      0   7302      2
    38.949 µs    6124      0   3914      1   3774      1   2508    518
    39.166 µs    1231    615   1300   1923      4   3379      0   1641
    39.383 µs       0   1101      0    925      0    357      0    165
  overflow      92
```

CTRL 0x3: origin 12981 cycles, bin width 18 cycles (25.7 ns), overflow 21, sum 100000

```
    18.544 µs       1     13      9     34     34    138    105    229
    18.750 µs     163    267    332    141    512     62    617      1
    18.956 µs     414      3    171      2    457      2   3629      0
    19.161 µs    7518      1  11212      2  11847      0  12825      0
    19.367 µs   10318      0   6527      1   5444      2   3216      0
    19.573 µs    1830      0   1579      0    421      0    482      0
    19.779 µs    1348      1   4716      0   4635      0   2885      0
    19.984 µs    4101      0    996      0    603      0    133      0
  overflow      21
```

CTRL 0x31: origin 2187 cycles, bin width 11 cycles (15.7 ns), overflow 0, sum 100000

```
     3.124 µs       1      0      0  14047      0      0  21607      1
     3.250 µs       0   7074   6957      0     11   6378      1      1
     3.376 µs      28      3      0      0      1      0      0      1
     3.501 µs       0      0      1      0      0      0      0      0
     3.627 µs       0      0      0      0      0      0      0      0
     3.753 µs       0      0      0      0      0      0   6126      0
     3.879 µs       0  20930      5      0   5170   6366      0      1
     4.004 µs    4712      1      0    565      6      0      4      2
  overflow       0
```

CTRL 0x131: origin 4337 cycles, bin width 15 cycles (21.4 ns), overflow 0, sum 100000

```
     6.196 µs      70      0     39      0      2      0      0      2
     6.367 µs       0      0      0      0      1      0      0      0
     6.539 µs       0      0      0   5759      0   3722  12830      0
     6.710 µs   22127      0  21053     12      5   8835      0   3704
     6.881 µs       2     27    408      0    141      0      6      5
     7.053 µs       0      3      0      0      0      0      0      0
     7.224 µs       1      0      0   1303      0   6606      0    643
     7.396 µs    5840      0   4144      1   2497      3      0    209
  overflow       0
```

CTRL 0x331: origin 9148 cycles, bin width 15 cycles (21.4 ns), overflow 0, sum 100000

```
    13.069 µs     611      0    993      0      3   1430      0    902
    13.240 µs       2    205    143      0    201      0     42      2
    13.411 µs       1     22      0     65      1     65   3613      0
    13.583 µs   10637      0   8216   6891      0  18675      0  12925
    13.754 µs      10      2  12297      3   6484      1    385   3449
    13.926 µs       0   2224      1    339    291      0    145      0
    14.097 µs      35      7      1     15      0    609      0     32
    14.269 µs    1227      0   4846      0    392    787      0    773
  overflow       0
```

CTRL 0x731: origin 18773 cycles, bin width 15 cycles (21.4 ns), overflow 0, sum 100000

```
    26.819 µs     271      0    956      0    288   1464      0   3268
    26.990 µs       0   1834   1170      0   3582      1   4302      7
    27.162 µs       1   2853      0   2939      0    115   1780      1
    27.333 µs    1407      0   1393    711      0   2002      0  18608
    27.504 µs      58      0   6257      0  10647      0      6   8792
    27.676 µs       0   6932      0   5591    927      0   3736      0
    27.847 µs    3529     88      1   2111      0   1072      2      3
    28.019 µs     604      0    343      0    252     32      0     64
  overflow       0
```

CTRL 0xf31: origin 38024 cycles, bin width 15 cycles (21.4 ns), overflow 0, sum 100000

```
    54.320 µs     203      0    421      0    152    767      0   1295
    54.492 µs       0   1862      2      2   3610      1   4543      0
    54.663 µs     114   3297      0   8267      0    325   4786      0
    54.834 µs    6663      1   7187     14      1   4670      1  10404
    55.006 µs       0      6   4038      0   4845      2      9   3480
    55.177 µs       0   2790      2   5495    885      2   3363      0
    55.349 µs    4743      6      4   4242      0   3131      0     85
    55.520 µs    2248      0   1260      0    410    180      0    186
  overflow       0
```

CTRL 0xff31: origin 615521 cycles, bin width 15 cycles (21.4 ns), overflow 0, sum 100000

```
   879.318 µs     129      0    955      2      0    993      0   2218
   879.490 µs       0    329   1747      0   3223      0   3026    901
   879.661 µs       0   2960      0   6011      4      0   4134      1
   879.833 µs    5665      1    390   6165      0   4737      0  12245
   880.004 µs     525      0   4756      1   6254     41      0   5928
   880.175 µs       0   4121      0      7   5969      0   3158      1
   880.347 µs    3297    661      0   3207      0   1981     49      0
   880.518 µs    2127      0   1005      0      1    958      0    117
  overflow       0
```


Observed relations (from the table, no fact verdict): in bypass clocking (JCLK_BYP_SEL=1 SRC=1)
the median interval is 55.000 µs at DIV_CNT 15 and 880.003 µs at DIV_CNT 255, i.e. 3.4375 µs ×
(DIV_CNT + 1) to within 0.0004 percent. The all-words rates at DIV_CNT 1/3/7 (145455, 72727,
36364 words/s) are 1 / (3.4375 µs × (DIV_CNT + 1)) to the word. DIV_CNT 0 gives a 3.331 µs
median (282352 words/s), not the 3.4375 µs the relation gives (see the JCLK_BYP_DIV_CNT row,
`rng.ctrl.jclk_byp_div_cnt.effect` REFUTES). In default clocking the rate in this run was 25769
(CTRL 0x1) and 51477 (CTRL 0x3) words/s, ratio 1.9976. Default-clocking rates drift by ~0.3
percent over tens of seconds (R6), so these are one run's values.

**The ARM clock does not change the output rate** (`R10.arm_clock`, same log, `ARMCLK`/`ARMWIN`
lines). Words/s in five 1 s system-timer windows:

| ARM clock (CCNT-measured mean, counts/s) | CORE | CTRL 0x1 | CTRL 0xF31 (SEL=1 SRC=1 DIV_CNT 15) | Evidence |
|---|---|---|---|---|
| entry 700 MHz (699998436) | 250 MHz | 25755 25808 25729 25723 25680 | 18181 18182 18182 18182 18182 | unknown (no fact verdict); `r10-rate.c` mode rate |
| SET 600 MHz, reply 600000000 (599998200) | 250 MHz | 25775 25752 25720 25725 25764 | 18181 18182 18182 18182 18182 | unknown (no fact verdict); `fwclk.set_rate.reply_rate` SUPPORTS (H12) for the SET |
| restored 700 MHz (699999237) | 250 MHz | — | — | unknown (no fact verdict) |

At 600 MHz the bypass rate is identical to the word, and the default rate is within the
window-to-window wander seen at 700 MHz, so neither depends on the ARM clock. The restored CCNT
mean differs from the entry mean by 801 counts/s, inside the entry calibration spread of 7790
counts/s. CORE read 250 MHz after each SET. The core clock was not changed (it moves the console
baud), so whether the RNG clock follows CORE is not tested.

### Startup timing

Measured by `code/tests/r11-startup.c` (timing mode startup; re-enable trials after a soft
reboot), logs `R11-20261206-151611` and `R11-20261206-151729` (two separate boots), and by the
cold-start programs `code/tests/r12-cold-w00000.c` / `code/tests/r13-cold-w40000.c` (timing mode
startup-cold; one cold trial per logged full power cycle). Fit and tables:
`code/tools/fit-startup.py`, output saved as `ladder/results/R11-fit-startup.txt`. Rerun:

    hwctl run code/tests/r11-startup.bin --tag R11 --timeout 300
    python3 -I code/tools/fit-startup.py ladder/results/R11-<a>.log ladder/results/R11-<b>.log \
        --cold ladder/results/R12-2*.log ladder/results/R13-2*.log

**Timers and clocks.** Latency is timed with the 1 MHz system timer (`timer_get_usec`) and, as a
cross-check, with the ARM1176 cycle counter (CCNT, divider off). CCNT was calibrated against the
system timer in H10 (`H10-20261205-075003`) and again in each log's `CLK` line (10 × 100 ms
windows). Every R11, R12 and R13 log prints `CLK` at start and end: ARM 700 MHz and CORE 250 MHz
(firmware GET_CLOCK_RATE), CCNT 699.992–700.001 counts/µs. The two timers agree to 2.4 µs or
better over all 236 trials (fit-startup.py cross-check line); the tables use the system timer.

**Method (re-enable).** Warm values 0x0, 0x40000, 0x80000, 0xC0000, 0xFFFFF; 20 rounds, one
trial per value per round, with the value order rotated each round. Each trial: CTRL ← 0x0, drain
to count 0, STATUS ← warm (read back; all 200 equal to the value written), CTRL ← 0x1 (read back
0x1), then poll STATUS until the count is nonzero. The latency is the time from the enable to the
first poll showing a word. `R11.reenable` PASS in both logs (5 values × 20 trials, 0 timeouts).

**Re-enable latency per warm value** (µs, 20 trials per value per log):

| warm | log | count | min | median | max | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 0x0 | R11-20261206-151611 | 20 | 1236588 | 1239438 | 1242885 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0x0 | R11-20261206-151729 | 20 | 1231517 | 1235821 | 1238220 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0x40000 | R11-20261206-151611 | 20 | 927110 | 929732 | 930770 | `rng.warmup.first_word_latency` SUPPORTS ("about 1 s"); SUMMARY line | `r11-startup.c` mode startup |
| 0x40000 | R11-20261206-151729 | 20 | 924319 | 926450 | 928599 | `rng.warmup.first_word_latency` SUPPORTS ("about 1 s"); SUMMARY line | `r11-startup.c` mode startup |
| 0x80000 | R11-20261206-151611 | 20 | 618312 | 619513 | 621108 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0x80000 | R11-20261206-151729 | 20 | 616202 | 617829 | 619096 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0xC0000 | R11-20261206-151611 | 20 | 309271 | 309909 | 310853 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0xC0000 | R11-20261206-151729 | 20 | 307936 | 308802 | 309567 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0xFFFFF | R11-20261206-151611 | 20 | 36 | 36 | 38 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |
| 0xFFFFF | R11-20261206-151729 | 20 | 36 | 37 | 38 | unknown (no fact verdict); SUMMARY line | `r11-startup.c` mode startup |

**Fitted relation** (least squares over all 200 re-enable trials of both logs, fit-startup.py;
no fact verdict):

    latency_µs = a + b · (0x100000 − warm),  a = 81.6 µs,  b = 1.179835 µs/count,  1/b = 847576 counts/s

Residuals (µs): per-value mean −2.7 (0x0), −78.5 (0x40000), +119.0 (0x80000), +8.3 (0xC0000),
−46.1 (0xFFFFF); max |residual| 5711.7, rms 1549.1 (0.12 % of the 0x0 latency). Every per-trial
residual is listed in `ladder/results/R11-fit-startup.txt`. The line fits to about 0.5 % at
worst. The residuals scale with the latency and have opposite signs in the two boots (per-log
mean at 0x0: +1922 in `-151611`, −1928 in `-151729`). Fitting each log on its own gives 1/b =
846290 and 848865 counts/s (rms 1.0 ms each). So the residuals come from the rate drifting by
~0.3 % between and within runs (as in R6), not from curvature. The fit does not pin down the
intercept well: the directly measured latency at 0xFFFFF (warm field already saturated) is 36–38
µs, 46 µs below the fitted a. That is about one word interval at the default rate (38.8 µs
median, Output rate), so the first word arrives about one word time after the warm field
saturates.

**`rng.warmup.first_word_latency`** ("about 1 s" from enable at warm 0x40000, stated to whole
seconds): **SUPPORTS** in both logs (`R11.linux_latency`, value `1s`; median 929732 µs in
`R11-20261206-151611`, 926450 µs in `R11-20261206-151729`).

**Cold-boot trials** are the first enable after a logged full power cycle, one per cycle. Each is
the first hardware run after its cycle, with a cold receipt reading VERDICT PASS, and passes the
per-log controls (CLK at start and end, start CTRL RBGEN clear and count 0, warm read-back).
Residuals are against the re-enable fit above.

| warm | log | receipt | latency µs | fit µs | residual µs | Evidence | Reproduce |
|---|---|---|---|---|---|---|---|
| 0x0 | R12-20261205-121157 | R12-cold-receipt-20261205-121157 PASS | 1234362 | 1237229 | −2867 | unknown (no fact verdict) | `r12-cold-w00000.c` mode startup-cold |
| 0x0 | R12-20261205-121759 | R12-cold-receipt-20261205-121759 PASS | 1232205 | 1237229 | −5024 | unknown (no fact verdict) | `r12-cold-w00000.c` mode startup-cold |
| 0x0 | R12-20261205-122357 | R12-cold-receipt-20261205-122357 PASS | 1229693 | 1237229 | −7536 | unknown (no fact verdict) | `r12-cold-w00000.c` mode startup-cold |
| 0x40000 | R13-20261206-145946 | R13-cold-receipt-20261206-145946 PASS | 926684 | 927942 | −1258 | `rng.warmup.first_word_latency` SUPPORTS (re-enable); cold value no verdict | `r13-cold-w40000.c` mode startup-cold |
| 0x40000 | R13-20261206-150603 | R13-cold-receipt-20261206-150603 PASS | 927254 | 927942 | −688 | `rng.warmup.first_word_latency` SUPPORTS (re-enable); cold value no verdict | `r13-cold-w40000.c` mode startup-cold |
| 0x40000 | R13-20261206-151226 | R13-cold-receipt-20261206-151226 PASS | 926432 | 927942 | −1510 | `rng.warmup.first_word_latency` SUPPORTS (re-enable); cold value no verdict | `r13-cold-w40000.c` mode startup-cold |

Cold summary: 0x0, 3 trials, min/median/max 1229693/1232205/1234362 µs (mean residual −5142);
0x40000, 3 trials, 926432/926684/927254 µs (mean residual −1152). Excluded by fit-startup.py:
`R12-20261205-120302` (soft-boot trial, no receipt) and `R13-20261206-145355` (no receipt).

Comparison with the R11 re-enable residual range at the same value (0x0: −5712 to +5656 µs;
0x40000: −3623 to +2828 µs):

- All three 0x40000 cold residuals (−688, −1258, −1510 µs) lie inside it.
- At 0x0, two cold residuals (−2867, −5024 µs) lie inside it, but the one from
  `R12-20261205-122357` (−7536 µs, −0.61 %) lies **outside** it, 1.8 ms below the lowest
  re-enable residual.
- That whole boot ran fast. Its 5 `reenable-cold` trials (1230764–1231590 µs, residuals −6465
  to −5639) are also below the R11 range at 0x0. The cold trial is 1071 µs (0.09 %) below the
  fastest of them.

Against the `reenable-cold` trials of the same boot (fit-startup.py per-log table):

| log | cold µs | same-boot re-enable range µs | cold vs that range | Evidence |
|---|---|---|---|---|
| R12-20261205-121157 | 1234362 | 1231724–1236997 | inside | unknown (no fact verdict) |
| R12-20261205-121759 | 1232205 | 1233636–1235611 | 1431 µs (0.12 %) below | unknown (no fact verdict) |
| R12-20261205-122357 | 1229693 | 1230764–1231590 | 1071 µs (0.09 %) below | unknown (no fact verdict) |
| R13-20261206-145946 | 926684 | 926440–928473 | inside | unknown (no fact verdict) |
| R13-20261206-150603 | 927254 | 926609–928897 | inside | unknown (no fact verdict) |
| R13-20261206-151226 | 926432 | 924939–926170 | 262 µs (0.03 %) above | unknown (no fact verdict) |

What this shows:

- No cold trial is slower than its boot's re-enables by more than 262 µs (0.03 %), so no
  cold-start *penalty* is seen.
- At 0x0, though, two of the three cold trials are 0.09–0.12 % *faster* than every re-enable of
  the same boot, and all three are below their boot's re-enable median.
- That offset is smaller than the boot-to-boot rate drift (±0.3 %) and the within-log spread at
  0x0 (0.5 % in R11). With 3 trials per value it cannot be told apart from drift.
- So the data show a first enable after power-up taking the same time as a re-enable to within
  about 0.1 % at 0x0 and 0.03 % at 0x40000. They do not show that the times are identical.
- Deciding experiment: more cold cycles at 0x0, each paired with same-boot re-enables, to test
  whether the cold-minus-re-enable offset is non-zero.

### Interrupt

The RNG drives one ARM interrupt line. Measured by `code/tests/r7-irq.c` (`R7-20261205-032542`)
and rerun in mode irq of every `r8-fields-all` run. Only the enable/disable bit of this one
interrupt is written in the ARM interrupt controller.

| Item | Observed | Evidence | Reproduce |
|---|---|---|---|
| Line | GPU IRQ 61: pending 2 bit 29, enable/disable 2 bit 29; also basic pending bit 9 (bank 2 summary) | `rng.irq.gpu_number` SUPPORTS; `rng.irq.bank` SUPPORTS; `rng.irq.bit` SUPPORTS; `bcm.intc.basic_pending.bank2_bit` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |
| Start state | Disabled at ARM program start (enable 2 bit 29 clear; only GPU IRQ 9 enabled, H11) | `bcm.intc.enable2` SUPPORTS (H11) | `r7-irq.c` mode irq |
| Gated by the enable | Pending 2 bit 29 is seen only while enable 2 bit 29 is set | `bcm.intc.pending.masked_by_enable` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |
| Level, by threshold | Set while the count ≥ FF_THRES (in words); FF_THRES 1/2/3/4 first set at count 1/2/3/4; FF_THRES 0 asserts at count 0; FF_THRES > 4 (including the start value 0x10) asserts only when the 4-word FIFO is full. Reading words below the threshold clears it (a level, not a latched event). | `rng.irq.trigger` SUPPORTS; `rng.ff_thres.unit` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |
| Mask | INT_MASK ← 1 removes it (pending 2 bit 29 clear with the FIFO full and FF_THRES 1); INT_MASK ← 0 restores it; INT_MASK reads 0 either way | `rng.int_mask.int_off.mask` SUPPORTS; `rng.int_mask.int_off.polarity` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |
| Driver consequence | With the start values (FF_THRES 0x10, INT_MASK 0) the interrupt fires only when the FIFO is full; to be interrupted per word, write FF_THRES 1. Because the line is a level, a handler must read words (or write INT_MASK 1) before returning. | `rng.irq.trigger` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |

### Quirks

| Quirk | Evidence | Reproduce |
|---|---|---|
| CTRL bits 27:8 and 5:4 are writable, although the RPi spec calls bits 31:2 reserved. Write CTRL with plain values (0x1 to enable, 0x0 to stop), not with read-modify-write that keeps unknown bits. | `rng.ctrl.reserved_mask` REFUTES (R5 ×2, R8) | `r8-fields-all.c` mode masks |
| WARM_CNT counts *up* to 0xFFFFF: a larger value written means a *shorter* wait. Writing 0xFFFFF before CTRL ← 1 gives the first word in ~37 µs. | `rng.warmup.purpose` REFUTES (R6 ×2, R8) | `r8-fields-all.c` mode status; `r11-startup.c` mode startup |
| After a run, WARM_CNT stays at 0xFFFFF, so a re-enable without a STATUS write produces words at once; a soft reboot restores 0x40000. | `rng.ctrl.rbgen.reenable_keeps_fifo` SUPPORTS (R9: next word 38 µs after re-enable) | `r9-fifo.c` mode fifo |
| A DATA read with the count at 0 does not stall: it returns a repeated stale value (0x0 at program start), and the count stays 0. Always check the count first. | `rng.data.empty_read.value` SUPPORTS; `rng.data.empty_read.no_stall` SUPPORTS (R9) | `r9-fifo.c` mode fifo |
| During warm-up DATA returns one repeated value with count 0. | `rng.warmup.output_during_warmup` SUPPORTS (R9) | `r9-fifo.c` mode fifo |
| INT_MASK bit 0 is write-only: its state cannot be read back. | `rng.int_mask.int_off.mask` SUPPORTS (R7, R8) | `r8-fields-all.c` mode irq |
| JCLK_BYP_DIV_CNT does not follow a strict 2(n+1) divider at n = 0. | `rng.ctrl.jclk_byp_div_cnt.effect` REFUTES (R6 ×2, R8) | `r8-fields-all.c` mode ctrl |
| Bits 27:16 (`COMBLK1_OSC_DIS`, `COMBLK2_OSC_DIS`) are writable but change neither the rate nor the measured word statistics. | `rng.ctrl.comblk_osc_dis.effect` REFUTES (R6 ×2, R8) | `r8-fields-all.c` mode ctrl |
| With JCLK_BYP_SEL=1, clearing only RBGEN does not stop words; write CTRL=0x0. | unknown (experiment `XBYPSTOP-20261205-080804`, no fact verdict) | `x-bypass-stop.c` mode run |
| A soft reboot (pi-install) resets the block to its start state even when the previous program left it running with words queued and FF_THRES changed. | unknown (no fact verdict; R1 fixture `XR1-20261205-020308` then `R1-20261205-020337`) | `x-r1-leave-enabled.c` mode run, then `r1-dump.c` mode run |
| The default-clocking rate and the warm-up count rate drift by ~0.3 % over tens of seconds and between boots; in bypass clocking (CTRL 0xF31 etc.) the rate is steady to ±1 word/s. Compare settings with interleaved trials. | unknown (no fact verdict; R6, R10, R11 logs) | `r10-rate.c` mode rate |

## Output characterization

All statistics here describe the captured 32-bit words as delivered at the interface. They are
not evidence about how the words are made, and they do not prove that the output is
unpredictable or carries any particular amount of entropy. A deterministic generator could pass
every one of them.

**Capture.** Two captures, each by `code/tests/r14-capture.c`, each the first program after its
own logged full power cycle. Each uses the minimal reader's accesses (no STATUS write, CTRL ←
0x1, STATUS-count-checked DATA reads of 1179648 words into RAM, CTRL ← 0x0), then sends the
words as 18 CRC-checked BULK blocks:

| Capture | Log | Cold receipt | Words | Whole-buffer CRC-32 |
|---|---|---|---|---|
| 1 | `R14-20261206-155639` | `R14-cold-receipt-20261206-155639` VERDICT PASS | 1179648 | 0xfce8ecbb |
| 2 | `R14-20261206-161920` | `R14-cold-receipt-20261206-161920` VERDICT PASS | 1179648 | 0x8a1b9a20 |

Both captures started from CTRL 0x0 and STATUS 0x40000, ran at ARM 700 MHz and CORE 250 MHz, saw
the first word after 0.924–0.926 s, and filled at 25728 and 25732 words/s with the count never
above 1. `code/tools/rng-capture.py` decoded all 36 blocks with `method/rx-bulk.py`, with every
block CRC equal to its BULK END line and each log's concatenation equal to its DONE CRC (transfer
log `R14-transfer-20261206-163733`; its damaged-block control is
`R14-transfer-selftest-20261206-163801`). The result is `ladder/results/R14-capture/rng-cold.bin`:
9437184 bytes (≥ 8 MiB), sha256 73b5aa9455f4a08cab01d31faa9c08a30ad230b844bfde106216593293017c36.

**Byte order.** The file holds the 32-bit words in the order read, each little-endian, so byte k
of word i is file byte 4i+k and word bit j is bit j%8 of byte j//8. Bit-stream statistics (runs,
bit MCV, compression) take the file's bytes in order, most significant bit first.

**Tools.** `python3 -I code/tools/rng-stats.py ladder/results/R14-capture/rng-cold.bin`
(standard library only) wrote `R14-stats-20261206-163739`. Its self-test
(`rng-stats.py --self-test`, log `R14-stats-selftest-20261206-163801`: zero bytes, a byte
counter, and P(1)=0.75 bits) shows that each statistic responds to the defect it targets. ent and
dieharder are not installed on this host (the log records "ent on PATH: no; dieharder on PATH:
no"), and nothing was installed. No pass/fail threshold is applied to the RNG data.

**Uniform-input reference.** For comparison, the same tool was run on 9437184 bytes from Python's
seeded `random.Random(2835)` (`R15-stats-uniform-ref-20261206-164357`). Values from the
reference are in the right-hand column. They show what each statistic gives on ideal uniform
input of the same size, not a pass mark.

Statistics over all 9437184 bytes (values exactly as printed in `R14-stats-20261206-163739`):

| Statistic | Value | Uniform-input reference |
|---|---|---|
| Overall ones fraction, z vs 1/2 | 0.4999369 over 75497472 bits, z -1.097 | 0.4999213, z −1.367 |
| Ones fraction per word bit position (32 positions) | most extreme b31 0.499458 (-1.67), b01 0.500507 (+1.56) | largest abs z 2.10 (b08 0.499315) |
| Byte-frequency chi-square, 255 dof | 260.907, upper-tail p 0.3863; byte counts min 36351 max 37403 (expected 36864.0) | 236.803, p 0.7870 |
| Byte arithmetic mean | 127.49630 | 127.47760 (127.5 exact) |
| Byte serial correlation coefficient (ent definition, cyclic) | -0.000156 | +0.000554 |
| 32-bit word lag-1 correlation coefficient (cyclic) | +0.001494 | −0.000053 |
| SP 800-22 runs test | V_obs 37751615, p 0.5074 | p 0.9111 |
| SP 800-90B 6.3.1 MCV estimate, bits | 0.999390 bits per bit | 0.999345 |
| SP 800-90B 6.3.1 MCV estimate, 8-bit symbols | 7.9600 bits per byte (0.995001 per bit) | 7.9587 (0.994843) |
| SP 800-90B 6.3.4 compression estimate (b=6, d=1000), bits | 0.954978 bits per bit | 0.940967 |
| zlib -9 / lzma -9 size ratio | 1.00031 / 1.00006 | 1.00031 / 1.00006 |

Each capture on its own (same log):

| Statistic | Value | Note |
|---|---|---|
| Capture 1 ones fraction, z | 0.4998683, z -1.618 | |
| Capture 2 ones fraction, z | 0.5000055, z +0.067 | |
| Capture 1 / 2 byte chi-square, p | 286.465 p 0.0855 / 282.343 p 0.1152 | |
| Capture 1 / 2 word lag-1 correlation | +0.002070 / +0.000916 | |
| Capture 1 / 2 byte serial correlation | +0.000248 / -0.000561 | |
| Capture 1 / 2 runs test p | 0.3310 / 0.9725 | |
| Capture 1 / 2 compression estimate | 0.940305 / 0.944114 bits per bit | |

What the numbers say about the delivered words:

- Bit balance, per-position balance, byte frequencies, byte serial correlation, runs and
  compressibility of the 9 MiB are all within the range the same tool gives on seeded uniform
  input of the same size.
- The 32-bit word lag-1 correlation over both captures, +0.001494, is about 2.3 standard errors
  from 0 at n = 2.36 M words (SE ≈ 1/√n ≈ 0.00065). The per-capture values are +0.002070 (≈ 2.2
  SE at n = 1.18 M) and +0.000916 (≈ 1.0 SE). That is reported, not judged: with this many
  statistics one value near 2 SE is expected by chance. A third capture would show whether it
  persists.
- The SP 800-90B MCV estimates are 0.99939 bits/bit and 7.96 bits/byte. The compression estimate
  is 0.955 bits/bit, but the same estimator gives 0.941 on the uniform reference, so on 9 MiB it
  is limited by the estimator, not by the data. None of these is a validated min-entropy claim
  for the device: SP 800-90B assessment needs raw samples taken before any processing, and the
  interface may not deliver those (see hypothesis H2).

## Hypotheses about the entropy source

Everything in this section is a hypothesis: not established at the interface, and possibly
wrong. Each item gives the evidence for it, the evidence against it, and an experiment that
could decide it. Sources are cited by fact id from `facts/rng-lineage.toml` and
`facts/rng.toml`. Those facts are about other chips or are author statements, unless the fact
says otherwise.

### H1. Ring oscillators behind COMBLK1/2_OSC_DIS

**Hypothesis:** The block samples free-running ring oscillators in two combiner blocks of six
oscillators each, and each bit of CTRL bits 21:16 and 27:22 disables one of them.

**Evidence for:** The field names (`COMBLK1_OSC_DIS`, `COMBLK2_OSC_DIS`, six bits each) come from
Broadcom's register databases for sibling chips (`rngfam.sib.ctrl.comblk1_osc_dis`,
`rngfam.sib.ctrl.comblk2_osc_dis`), and FreeBSD's BCM2835 driver reads them as oscillator
disables (`rng.ctrl.comblk_osc_dis.effect`, source claim). On BCM2835 all 12 bits are writable
(`rng.ctrl.comblk1_osc_dis.mask`, `rng.ctrl.comblk2_osc_dis.mask` SUPPORTS). Later Broadcom RBG
entropy sources certified by NIST are 32 concatenated ring oscillators
(`rngfam.esv.ring_oscillators`).

**Evidence against:** Setting all 12 bits changed neither the word rate nor the measured word
statistics (`rng.ctrl.comblk_osc_dis.effect` REFUTES the visible effect, R6 ×2, R8). Either the
bits do something the measures used cannot see (for example, a quality change hidden by internal
processing, H2), or they are unconnected on this chip. The ESV designs are years later, on
different processes, and are a different lineage.

**Deciding experiment:** Capture several MiB with bits 27:16 all set (and with each half set)
using the R14 capture method, and compare the full `rng-stats.py` output and the word rate with
the R14 captures. A shift in bias, correlation or compression estimate would show the bits act on
the source. No change at all would favour H2 or unconnected bits. A decisive answer needs die
analysis or Broadcom's RBG100 documentation (`rngfam.sib.rbg100_design`).

### H2. Post-processing (whitening) of the delivered words

**Hypothesis:** The words at DATA are not raw samples but the output of an internal
post-processing stage (for example, XOR combining of oscillator samples or a whitening function),
so their statistics say little about the raw source.

**Evidence for:** The FreeBSD author describes RBG values as random bit sources needing
post-processing (`rngfam.sib.output_needs_postprocessing`), which suggests that the raw source is
biased. Yet the delivered words show no bias or byte-frequency defect over 9 MiB (Output
characterization), and setting the bits 27:16 that might disable oscillators changes nothing
visible (`rng.ctrl.comblk_osc_dis.effect` REFUTES). Both fit a stage that hides raw-source
defects. A "combiner block" naming also suggests combining.

**Evidence against:** The later Broadcom ESV designs deliver raw ring-oscillator output with no
conditioning and claim only 4 bits of entropy per 32-bit word (`rngfam.esv.ring_oscillators`,
`rngfam.esv.min_entropy_per_word`). If the BCM2835 were like them, its raw words would be
expected to show measurable defects. The +0.0015 word lag-1 correlation (about 2.3 SE) is the
only hint of structure, and it is not established. The statistics cannot by themselves tell a
good raw source from a processed one.

**Deciding experiment:** Starve the source and look for structure. Capture at the slowest bypass
setting (CTRL 0xFF31, 1136 words/s) and the fastest (0x31), with RBG2X, and with bits 27:16 set,
then compare MCV/compression estimates and the word lag-1 correlation across settings. Raw
sampling would show quality changing with sample time; a strong post-processing stage would keep
every setting statistically identical. A third cold capture at the default setting would test
whether the lag-1 correlation persists.

### H3. What the warm-up count measures

**Hypothesis:** WARM_CNT counts source samples (or bits) produced since enable and discarded
before the first word, as RNG200's bit-count threshold does. It is not a time counter on a fixed
clock.

**Evidence for:** On BCM2835 the count rises at ~848–852 k counts/s while RBGEN is set, the first
word comes when it saturates at 0xFFFFF, and the rate drifts by ~0.3 % with the word rate
(`rng.warmup.purpose` REFUTES the "larger waits longer" reading; R6, R11). A counter clocked by
the source would drift with it. RNG200 uses the same constant 0x40000 as a bit-count threshold
(`rngfam.rng200.warmup.value`). The counter rate (~850 k/s) is about 33 times the default word
rate (~25.8 k words/s), close to one count per output bit (32 bits per word).

**Evidence against:** The ratio is 32.9, not exactly 32, and the warm-up and word rates were
measured in different runs, so the "one count per bit" match may be coincidence. In bypass
clocking (JCLK_BYP_SEL=1) the warm-up rate was not measured, so it is not known whether the count
follows the source or a separate clock.

**Deciding experiment:** Measure the warm-up latency from 0x0 with JCLK_BYP_SEL=1 SRC=1 at
several DIV_CNT values, interleaved with default-clocking trials. If the count rate scales with
the bypass word rate (32 × words/s), the count tracks samples; if it stays at ~850 k/s, it runs
on an independent clock.

### H4. What JCLK_BYP_SEL/SRC/DIV_CNT select

**Hypothesis:** In default clocking the source is sampled by an internal free-running ("jitter")
clock whose rate drifts. JCLK_BYP_SEL=1 SRC=1 replaces that sampling clock with a divided system
clock (a fixed 3.4375 µs × (DIV_CNT+1) per word), and SRC=0 selects a clock that is not running.

**Evidence for:** The bypass rate is steady to ±1 word/s and exactly proportional to DIV_CNT+1
for DIV_CNT ≥ 1, while the default rate drifts by ~0.3 % (`rng.ctrl.jclk_byp_sel.effect`
SUPPORTS, R10). The ARM clock does not change either rate (R10.arm_clock). The sibling names
"JCLK bypass" fit a jitter-clock design (`rngfam.sib.ctrl.jclk_byp_sel`). 3.4375 µs = 859.375
cycles of 250 MHz, or 32 × 26.86 cycles, so the bypass clock may derive from the core clock.

**Evidence against:** DIV_CNT 0 gives 282352 words/s, not the 290909 the relation predicts
(`rng.ctrl.jclk_byp_div_cnt.effect` REFUTES), so the divider is not a plain 2(n+1). The core
clock was not varied (it moves the console baud), so its role is not shown. RBG2X has no effect
in bypass, which suggests the bypass path skips something RBG2X controls, not merely a different
clock.

**Deciding experiment:** Change the core clock (with the console baud re-derived, or with the
UART on a clock independent of it) and see whether the bypass rate follows it. Capture statistics
at bypass settings to see whether output quality depends on the sampling clock (H2's experiment).

### H5. What RBG2X trades

**Hypothesis:** RBG2X halves the sampling or integration time per output bit, doubling the rate
"at expense of quality" as the RPi spec says (`rng.ctrl.rbg2x.effect` source claim), so
RBG2X=1 words carry less unpredictability per bit.

**Evidence for:** The rate roughly doubles in default clocking (R8.rbg2x_increase PASS, ratio
1.9985–2.0034), consistent with half the time per word. The RPi spec states the quality cost,
and a forum statement attributes it to integrating over a shorter period (see the
`rng.ctrl.rbg2x.effect` notes).

**Evidence against:** Nothing here measured the quality of RBG2X=1 words. The ratio wanders
around 2 rather than being exactly 2 (`q.rng.rbg2x_rate`), and RBG2X has no effect in bypass
clocking, so it does not act like a plain sample-time halving there. If H2 holds, any quality cost
may be invisible at the interface.

**Deciding experiment:** Capture 9 MiB with CTRL 0x3 after a cold boot (R14 method) and compare
`rng-stats.py` against the R14 CTRL 0x1 captures, especially the compression and MCV estimates
and the lag-1 correlation. Repeat at 0xF33 vs 0xF31 to confirm there is no difference in bypass.

### H6. Relation to BCM2711's iproc-rng200

**Hypothesis:** The BCM2835 block is an RBG100-type generator (`rngfam.sib.rbg100_design`) whose
source and warm-up counter were carried into the RNG200 block of BCM2711 and iProc, with RNG200
adding health tests, soft resets and a larger FIFO (`q.rngfam.rng200_relation`).

**Evidence for:** Both drivers use the warm-up constant 0x40000 (`rngfam.rng200.warmup.value`).
The same register layout is shared by BCM2835, NSP, BCM5301x and BCM63xx
(`rngfam.sib.same_block`), and RNG200 comes from the same vendor and driver family
(`rngfam.rng200.origin`). Firmware is reported to probe for RNG200 vs the legacy block
(`rngfam.rng200.probe_reg`).

**Evidence against:** The register maps differ: RNG200 has soft-reset, bit-count, interrupt-status
and FIFO-count registers at offsets where BCM2835 reads the constant 0x00726E67 (+0x14..+0x1C,
R1/R2/R5). RNG200's restart sequence has no BCM2835 counterpart (`rngfam.rng200.restart_sequence`).
A shared constant may be a driver convention, not shared hardware.

**Deciding experiment:** Run the same tests on a BCM2711 (Pi 4): the RNG200 warm-up latency vs
threshold slope, and the output statistics under the same capture tool. Matching
counter-rate-to-bit-rate ratios and similar raw-output behavior would support a shared source.
Broadcom design documents would settle it.

### H7. The FIFO as 4 slots with a stopping read pointer

**Hypothesis:** The FIFO is a 4-slot buffer whose read position stops when the buffer is empty,
so an empty DATA read returns the oldest of the last four words; words come out first in, first
out.

**Evidence for:** In `R9-20261205-080917` the repeated empty-read value equalled the first word of
the drain just before it (see FIFO, "Empty-read value" row). The depth is 4
(`rng.fifo.depth` SUPPORTS) and an empty read repeats one value (`rng.data.empty_read.value`
SUPPORTS).

**Evidence against:** This is one observation in one run; the earlier R9 run did not print the
drain. During warm-up the repeated value (0x6C0C0212) was not compared with earlier words. The
order of words cannot be observed from random values alone.

**Deciding experiment:** Repeat fill-to-4, drain, empty-read 20 times in one program, printing
every drained word and the empty-read value; then do the same after draining only 1, 2 or 3 of
the 4 words, to see which slot an empty read returns in each case.

## How this document is checked

    python3 -I code/tools/doc-check.py --stats-log ladder/results/R14-stats-20261206-163739.log
    python3 -I code/tools/doc-check.py --self-test --stats-log ladder/results/R14-stats-20261206-163739.log
    python3 -I code/tools/doc-check.py --fields-log ladder/results/<R15 log>

`code/tools/doc-check.py` (standard library) checks (a) the headings and the register-map
columns; (b) that every table row under 'Observed at the interface' either cites fact ids with a
SUPPORTS or REFUTES observation in `facts/observations/` together with a program and mode, or is
marked unknown; (c) that every cited log, program, tool and path exists; (d) that no
source-mechanism wording appears in 'Observed at the interface' or 'Output characterization'
outside backticked register names; (e) that every hypothesis has the four labelled parts; (f)
that a field-test log has every FIELD line PASS and matches the Field test table; and (g) that
every quoted statistic in the 'Value' columns above appears in the stats log. Its self-test
breaks three copies of this document (a fact without a hardware observation, a forbidden word in
an observed row, a missing 'Deciding experiment' label) and must report FAIL on each, naming the
altered row or item. Results: `--stats-log` prints (a)–(e) and (g) PASS, `--self-test` reports FAIL on each altered copy naming the row or item and ends SELFTEST PASS, and `--fields-log ladder/results/R15-20261206-170540.log` prints (f) PASS (logs `R15-doc-check-20261206-170540.log`, `R15-doc-selftest-20261206-170540.log`, `R15-doc-fields-20261206-170540.log`). On the final document after the R16 rerun the same three commands give the same results (logs `R16-doc-check-20261206-172203.log`, `R16-doc-selftest-20261206-172203.log`, `R16-doc-fields-20261206-172203.log`).
