# VCE instruction set (learned so far)

The VCE is the codec block's own sequencer (registers at VCE base +0x40000, program memory at
+0x10000, data memory at +0x0; facts `h264.vce.regs.offset`, `h264.vce.prog_mem.offset`,
`h264.vce.data_mem.offset`). Nothing public documents its instructions. This file records what
R29 and R30 measured. Every claim cites one of these:

- **probe N**: one of our own probe programs, a line `NOTE PROBE N ...` in
  `ladder/results/R30-20261123-203059.log` (L5). That log holds all 240 probes plus the stepped
  traces. Probes 190..222 ran first in `R30-20261123-202706.log` (L4), and probes 0..189 in
  `R30-20261123-182028.log`. Each one is a 1 to 4 word program at 0x200, followed by nops and then
  the halt word everywhere else. r0..r62 are set from a table (L5 lines 3964-3970), and data
  memory is filled with `0xA5000000 | offset`. The program is launched with SET_RUN, and the
  register file, changed data words, PCs and STATUS are printed after it stops.
  `tools/vce-dis.py --probes LOG` prints, for every probe, what the model below predicts and
  whether the hardware matched. The output for L5 is in
  `ladder/results/R30-20261123-203059-vce-dis-probes.txt`: 240 probes, 230 with a prediction,
  229 matched. The 10 with no prediction and the one mismatch are listed under "Open" below.
- **trace**: dec-prog (`code/vce/dec-prog.bin`, start.elf file 0x31048, length 0x1ADC; launch
  descriptor `vcfw.dec.vce.descriptor` at file 0x33120, entry PC 0x9A4) was single-stepped with
  CONTROL = 3 through slice 0 of frames 0 and 1 of our R28 decode. Each step records STATUS, PF0,
  EX0, the changed registers and the changed codec words (BULK `r30_trace` in L5).
  `tools/vce-dis.py --trace LOG` gives 2571 and 2461 steps, 399 and 469 distinct PCs out of 1719
  words, and the model check below (`R30-20261123-203059-vce-dis-trace.txt`).
- **model check**: `vce-dis.py` runs every executed dec-prog word through its `exec1` model,
  using the traced registers and flag, and compares the result with the next trace record:
  2560 agree, 0 differ. That covers 549 branch decisions and targets, 334 compare flags,
  1015 register results and 662 words skipped by their predicate. Words with a data-memory or
  codec operand can't be checked (`...-vce-dis-trace.txt` lines 876-881).
- **+0xNNNN**: a word offset in dec-prog (or enc-a-prog when named).
- **sim4** (R31): dec-prog stepped through all four slices of frame 0 (`X-R31TRACE-20261123-204211.log`)
  and replayed by `tools/vce-sim.py`, which runs every executed word in the `exec1` model with the
  real data memory (dec-data plus the slice's in-patch blocks) and takes only codec reads (ldio),
  unit conditions (fl) and nothing else from the trace. It finds 0 register or flag mismatches in
  10,693 executed words, memory operands included.
- **simP** (R32): dec-prog stepped through every slice of the P frames 1..5 of R28's decode
  (20 slices, `X-R32PTRACE-20261123-215858.log`, BULK `r30_trace` 1515284 bytes, crc32 042b15fd)
  and replayed by `tools/vce-sim.py` as in sim4: 0 register or flag mismatches in 20 slices
  (2457..2636 words each; `ladder/results/R32-vce-sim.txt`).
- **own** (R31): our own program `code/vce/src/r31-dec.vasm`, single-stepped
  (`X-R31OWNTRACE-20261123-213704.log`) and run (`R31-*.log`; the runs before the fixes are listed in
  `ladder/LADDER.md`, R31 run notes).

## Machine

- 64 registers, r0..r63, each 32 bits, mapped at VCE +0x200 + 4n (R29 regfile). In the
  instructions, **r63 = z** reads as 0 when used as an operand (probe 43: `or r1, z, #0` gives
  r1 = 0). Writes to it are dropped (probe 44). Its register-file read gives a random value (R29;
  each `PROBE N regs:` line prints r63 with a varying value).
- **Pipeline:** 4 stages, PF0 -> IF0 -> RD0 -> EX0, with PF0 - EX0 = 12 bytes once full (R29
  single_step, `R29-20261123-174741.log`). A word executes while it is in EX0, and its register
  write is visible in the next single-step record (the trace; the model check compares against
  record k+1).
- **Flag:** one condition flag, read as STATUS bit 25 (e.g. probe 63: `st0=0x20000a1`, set after
  `cmp.eq` of equal values. Probe 64 leaves `st=0xa1`). Compares set it. It carries over from one
  program to the next (st0 differs between probes, and `probes_report` passes st0 to the model).
  In the trace, every b.t is taken exactly when bit 25 = 1 (348 taken with the bit set, 250 not
  taken with it clear), and every b.f exactly when it is 0 (2 taken, 14 not). This is part of the
  model check.
- **p (previous result):** the value produced by the last word that produced one: an ALU result
  (also when d = z, so a nop sets p = 0), a load, or a compare (see below). op 04 and stores use it.
  Evidence: probes 152 (`or r9 #0x155; st p` stores 0x155), 155-157, 159 (ld; nop; st stores 0).
  A load passes its value on as p to the very next word, at least for `ld` with no base register (R39 found
  exceptions with a base register and for ldio; see "Our own encoder program") (`ld r11, [0x17c]; stio p, [0xc20]` at
  +0xE90), but its destination register isn't ready there. dec-prog never reads a loaded register in
  the next word (a nop or another word comes between, e.g. +0x808..+0x810), and our program follows
  the same rule (`vce-as.py` refuses it).
- **Program memory:** byte addresses, one 32-bit word per instruction. Data memory is 0x2000
  bytes (R29 data_mem).

## Instruction word

```
 31      24 23    18 17    12 11          0
 [   op   ] [  d   ] [  a   ] [     b      ]
   op[7:2] = operation, op[1:0] = predicate
```

- **d** = destination register (or condition / store source, see below). **a** = first source
  register. **b** = 12-bit field.
- **b as an ALU operand:** if bit 11 is clear, b is an immediate 0..0x7FF. If bit 11 is set, the
  operand is the data-memory word at `memop(b) = (b & 0x7FC) | (b & 3) << 11`. R30's probes 36-40
  had b bits 1:0 = 0 (`or r1, z, [0x1c0]` gives 0xA50001C0, the fill pattern at +0x1C0). R34 found
  that the two low bits are address bits 12:11, as in rot(b): `asrb r1, r8, b 0x875` read the word at
  0x874, not at 0x074 (R34 probe 28), and b 0x9C1 / 0x9C2 / 0x9C3 read the words at 0x9C0 / 0x11C0 /
  0x19C0 (R34 probes 128-130). dec-prog has no such word. enc-a-prog has 101 of them, e.g.
  `8cc30875` / `d0c30879` at +0x930 / +0x938, which read the table words 0x874 and 0x878.
- **b as an address** (loads, stores, branches): `rot(b) = (b & 0xFFC) | (b & 3) << 11`, a
  13-bit word-aligned byte address whose bits 12:11 come from b's two low bits (probe 47:
  `b = 0x203` reads +0x1A00; probe 52 stores there; branch targets as in probes 58-61). Every
  dec-prog branch target decodes this way and lands on code (trace: 549 branch targets agree).
- **Predicate op[1:0]:** `00` always runs. `10` (".f") runs only if the flag is clear. `11` (".t")
  runs only if it is set. A word that doesn't run changes nothing.
  - Evidence: probes 179-183 (82/ea/b6 do nothing with the flag set, 83 runs with it set),
    199-201 (b2, d6 run with the flag clear), 171-176 (2a/2e/3a with the flag clear and set), and
    62-147 (branches 72/73 after compares). The model check also confirms 662 skipped words.
  - `01` (".c1") is a **select**, not a skip. For an ALU op it gives `a op b` when the flag is set
    and plain `a` when it is clear (probes 218, 219, 227-230). For a branch it goes to `rot(b)`
    when the flag is set and to register `a` when clear (probes 184, 185, 215-217, 231, 232).
    dec-prog has one such word (`or.c1 r49, r44, #0x20` at +0x190, not executed in the trace).

## Operations (op[7:2], shown with predicate 00)

| op | name | operation | evidence |
|----|------|-----------|----------|
| 80 | shl | d = a << (b & 31) | probes 0-3 |
| 88 | asr | d = a >> (b & 31), arithmetic | probes 28, 29 |
| 90 | shr | d = a >> (b & 31), logical | probes 4, 5 |
| 94 | shrb | d = b >> (a & 31): b is the value and a the shift count | probes 30, 31 (fitted); 190-193, 237 (predicted, matched) |
| b0 | add | d = a + b | probes 6, 7 |
| b4 | sub | d = a - b | probes 8-11 |
| c4 | and | d = a & b | probes 12-15 |
| d0 | or | d = a \| b | probes 16-19 |
| d4 | xor | d = a ^ b (seen as d6) | probes 20, 21, 201 |
| e0 | sext | d = a sign-extended from bit (b & 31) | probes 34, 35 (fitted); 194-198, 238 (predicted) |
| e8 | or / mov | d = a \| b. `e8fff000` (or z, z, #0) is the nop and the commonest dec-prog word (417 of 1719). `or rN, z, #imm` loads an immediate | probes 22-25, 43 |
| 28 | ld | d = dmem[(a \| rot(b)) & 0x1FFC]. The base register is **ORed** with rot(b), not added: r8 = 0x604 with b 4 read 0x604 (R34 probe 171). With disjoint bits the two are the same, and every dec-prog use is like that: the sim4/simP replays still give 0 mismatches in all 24 slices with OR | probes 45-47; R34 |
| 2c | ldio | d = codec register at offset rot(b) from the codec base (probe 54: +0x108 reads DEC_VERSION 0x80202). dec-prog reads +0xC10, +0xC1C, +0x110, ... | probe 54, trace |
| 38 | st | dmem[a \| rot(b)] = source(d) (OR, as ld: R34 probe 181 wrote 0x604 from r8 = 0x604, b 4) | probes 50-52, 152; R34 |
| 3c | stio | codec register rot(b) = source(d) | probe 154 (+0xC90 0 -> 0x140 from 0x155: the register keeps bits 31:6, `h264.sint.topctx_addr.offset`, ADDR from bit 6) |
| 70 | b | branch to (a + rot(b)) & 0x3FFC after one delay slot. With d != z, d = return address = PC + 8 (the word after the delay slot) | probes 58-61 (link r1 = 0x208 in probe 59) |
| f0 | cmp | flag = cond(d)(a, b); p = a - b | probes 63-135, 202, 203, 205; model check (334 flags) |
| f4 | tst | flag = cond(d)(a & b, 0); p = a & b | probes 136-147, 204, 239 |
| 04 | p-ops | sub-operation in b[11:6], second operand p: see below | |
| 00 | halt | stops at once with reason 0; EX0 stays on the halt word | R29 stop_word, probe 151 |
| 08 | signal | code = a \| b. If code < 8 and bit code of VCE +0x28 is set, the engine stops with STATUS reason = code and EX0 one word on. Otherwise it runs on | R29 (pair `or r17, #n; signal r17`), probes 149, 150, 170, 220 (signal #7 stops, reason 7), 221 (code 0x43 runs on) |
| 0c | event | doesn't stop (probes 148, 169: `0c #7` runs on with endcode 7 enabled). It sets STATUS bit 31 (the VCE interrupt; probe 148: st0 0x020000A1 -> st 0x820000A1, the first `0c` of the run, and R29's `q.h264.vce.endcode_enable_width` saw the same). The bit then stays set. Registers, data memory, +0xC90 and +0x108 don't change. dec-prog runs `event #1` at +0x1580, right before its final `or r17, z, #7; signal r17` | probes 148, 169; trace |

**Compare conditions** (d field of f0/f4; probes 63-126 test r6 = 0x100 against 0x100, 0xFF and
0x101, and r5 = -16 against 0x10):
0, 1 = eq; 2, 3 = ne; 4 = gt (signed); 5 = hi (unsigned); 6 = lt (signed); 7 = lo (unsigned);
8 = ge (s); 9 = hs (u); 10 = le (s); 11 = ls (u); 12 = ge (s); 13 = hs (u); 14 = lt (s); 15 = lo (u).
The codes 1, 3 and 12-15 repeat other conditions on these inputs. A bit that only matters for
other inputs can't be ruled out. The model check uses this table for all 334 compares in the
trace and they all agree.

**Compares write p:** cmp gives p = a - b and tst gives p = a & b (probe 202: `cmp.ne r6, #0x10;
st p` stores 0xF0. Probe 205 stores 0xFFFFFFE0 = -16 - 0x10. Probe 204 stores 0x100. Probe 175 was
the first hint).

**Store source (d field of st/stio):** d = 0 stores p (probe 152). d = 16..31 stores the
constant d - 16 (probes 213, 214, 223, 224 store 1, 7, 4 and 15). **s1 and s2** store p as it was
after the word 2 and 3 back in execution order (sim4: `or r12, r12, #0x10; b 0x123c; st s1, [0x130]`
at +0x1170 stores r12; `ld r19, [0x190]; ld r20, [0x18c]; st p, [0x190]; st s2, [0x18c]` at
+0x918 swaps the two words; the later loads of both words in the trace agree). So s<n> is the
result history, s0 = p. s3..s15 are not used on dec-prog's I-slice path (see Open). dec-prog uses `stio #0`, `#1`, `#7` (d = 16, 17, 23) for
codec control writes, e.g. `stio #1, [z + 0xc20]` at +0x88 and `stio #0, [z + 0xc48]` at +0x978.

**op 04 (p-ops)**, b[11:6] = sub-operation:

The whole b field matters, not only b[11:6]: and.p is b = 0x620 exactly. Our first program used
b = 0x600 for it and got r13 = 0xFFFFFF7F from a = r12 = 0 and p = 0x80, i.e. ~p, or NOR (own:
`X-R31OWNTRACE-20261123-213704.log`, step 163 of slice 0). `vce-dis.py` names only 0x620 and.p.

| sub | name | operation | evidence |
|-----|------|-----------|----------|
| 24 (0x18) | and.p | d = a & p, b = 0x620 | probes 42, 156; dec-prog +0x1158 (model check); own |
| 24 (0x18) | b = 0x600 | d = ~p seen (a = 0) | own (X-R31OWNTRACE step 163) |
| 26 (0x1A) | or.p | d = a \| p | probes 41, 155, 157 |
| 15 (0x0F) | jr | jump to (a + p) & 0x3FFC after one delay slot | probes 26 (p = 0: r2 & 0x3FFC = 0x25C0), 206, 233, 234 (r7 + p), 207 (delay slot runs) |
| 30 (0x1E) | fl | **ANDs** a unit condition into the flag: flag = flag & cond. With the flag clear before it, it stays clear even where dec-prog's same word reads true (own: our fl #2 with no compare before it, STATUS 0x1000A0 before and after in X-R31OWNTRACE-20261123-211444, and every MB of R31-20261123-211225; dec-prog always sets the flag with a compare first: tst at +0x112C before +0x115C, cmp.ne r19 at +0x54 before +0x6C; in sim4 all 36 fl words go 1 -> 1). The condition reads its a operand or p (both held the same value): fl #2 with r13 = p = 0xFFFFFF7F read false in every MB with the flag set before it (R31-20261123-211710; X-R31OWNTRACE-20261123-213704 step 164: STATUS 0x21000A0 -> 0x1000A0), with r13 = 0 or 1 as dec-prog computes it, true (R31-20261123-214548). It reads 0 in every probe with the units idle (209-211, 235, 236). It writes no register. b[5:0] (0 or 2 in dec-prog) presumably picks the condition | probes 209-211, 235, 236; trace; sim4; own |
| 0 | - | no visible effect | probe 27 |

## Our own program (R31)

`code/vce/src/r31-dec.vasm`, assembled by `tools/vce-as.py` (the encoding above), decodes CAVLC I
slices. It is written from what sim4 shows dec-prog doing on the I-slice path. It has our own
registers, our own parameter block at data +0x600 and no data from dec-data (constants in its own
76-byte image at +0x700). Per MB it makes the same codec writes, in the same order and with the
same values, as dec-prog (`vce-sim.py --ours`: equal sequences in all four slices, every replayed
read consumed). It uses 1519..1568 words per slice where dec-prog uses 2568..2709. On hardware frame 0
decodes byte-identical to ffmpeg (`R31-20261123-214548.log`). Our program runs fewer words between
codec accesses than dec-prog. A build padded to at least dec-prog's spacing everywhere decoded
the same (`R31-20261123-213952.log`), and so did the build without pads (`X-R31NOPAD-20261123-214338.log`),
so the codec does not need dec-prog's timing here.

What writing it found (all in the sections above): and.p needs b = 0x620; fl ANDs into the flag;
s1/s2 are the result history. With +0x28 = 0xA0 a `signal #5` runs on (only endcode 7 is enabled,
as R29 said): our first build's unsupported-case `signal #5` ran into the next word, a halt, and
the slice stopped with reason 0 (`R31-20261123-205853.log`). The program now signals 7 in every case
and leaves its end code in data +0x654 (7 = slice end, 5 = a case it doesn't handle).

## Our own program for I and P slices (R32)

`code/vce/src/r32-dec.vasm` is r31-dec.vasm plus the P-slice path, written from what simP shows
dec-prog doing (dec-prog offsets below; values from the trace replay and dec-data words named):

- **Skip run** (+0xC30..+0xC94): dec-prog keeps mb_skip_run in data +0x168 (-1 from the in-patch
  block at the slice start). At a P MB with +0x168 < 0 it reads ue(v) (command dec-data +0x49C =
  0x1000) through SINT +0xC20 into +0x168. It then decrements it; still >= 0 means this MB is
  skipped, -1 means mb_type follows. After a run ends, mb_type comes next without another skip
  read (as H.264 says). Every skipped MB also reads SINT +0xC1C (the peek word, +0xC8C) whose value it
  doesn't use; our program makes the same read, because a replay per address needs it (the first
  build without it diverged at each slice end in simP, `R32-vce-sim.txt` method).
- **End of slice with skips pending** (+0x3C): the more-data check counts +0x168 > 0 as more data
  before it looks at STRM_POS and the fl #0 condition.
- **Skipped MB** (+0xCEC..+0xE48): flags (r2) &= dec-data +0x4A8 (bit 19 cleared); the usual wait
  (SINT status & 0x812 clear, +0x740 = position, +0x110 & 0x554 = 0x554) unless it is the slice's
  first MB; +0xC80 = r2, read back (bit 5 not set in any traced MB); the +0x95C routine writes
  +0xC30 = 0, +0xC48 = 0 twice, +0xC34 = 0 (P slice: data +0x120 bit 3); +0xC28 = dec-data +0x4C0
  = 0x58400; +0xC40 = 0x20 | (+0x160 & ~bit 27) = 0x220; +0xCA4 = 0x2222. Then the neighbour words
  and +0xC94/+0xC98 as for every MB (+0xC98 = 0x182222 in simP).
- **Inter MB, mb_type 0..4** (+0x117C..+0x1238; mb_type bound data +0x15C = 30 and the intra start
  +0x154 = 5 for P): +0xC30 = mb_type << 1; +0xC9C = 0x500 only for mb_type >= 3 (+0x158 = 3:
  P_8x8, P_8x8ref0; 10 MBs in simP); +0xC9C = 0x100, 0x101, 0x400; +0xC28 = dec-data +0x528 =
  0x18400; +0xC38 read (0 in every traced MB); +0xC40 = 0x200; +0xCA4 = 0x2222. No motion vector,
  ref_idx, sub_mb_type or residual syntax passes through the VCE: the codec parses them itself.
- **Intra MB in a P slice** (mb_type 5..30): mb_type - 5 (+0xF5C), then the I-slice path unchanged.

Paths simP never took end the slice with end code 5 in our program: flags bit 4 clear (+0xC30),
flags bits 7:6 = 3 on a skipped MB (+0xCF0), +0xC80 bit 5 set after a skipped MB's write (+0xE00),
+0xC38 non-zero (+0x11E4) or flags bit 5 set (+0x11F8) on an inter MB.

Check: `vce-sim.py --ours objs/vce/r32-dec.bin` gives dec-prog's codec-write sequence exactly in
all 24 slices (sim4's 4 I slices and simP's 20 P slices), with every replayed read consumed
(`ladder/results/R32-vce-sim.txt`). On hardware (1820-byte program, crc32 c8d9a4ca; 88-byte data
image, crc32 083c57eb) all 6 frames decode byte-identical to ffmpeg (`R32-20261123-222330.log`,
`-laptop.txt`).

## Our own encoder program for the IDR slice (R39)

`code/vce/src/r39-enc.vasm` (1620 bytes, crc32 6fc04797; 528-byte data image at +0x1000, crc32
31326509) replaces enc-a-prog for frame 0 of R17's encode. In the model it gives enc-a-prog's
851 codec writes and DMA operations exactly, with all 767 replayed reads consumed
(`ladder/results/R39-20261124-162213-vce-sim-ours.txt`). On hardware its stream is bit-identical
to enc-a-prog's: 341 bytes, crc32 d4a15464, in the same log (`R39-20261124-162213.log`).

The first builds passed the model check but failed on hardware. Four rules the model does not
capture came out of that. Each is now refused or applied by `vce-as.py`:

- **Codec address form.** In an ldio/stio, b values with the same vce-dis.py name
  ((b & 0xFFC) + (b & 3) << 11) can be different registers. b = 0x00E for "+0x100C" never saw bit
  8 (`R39-20261124-141837`, `-155527`), and enc-a-prog's b = 0x80D did (`-155849`). b = 0x75D for
  "+0xF5C" read 0x68323634, where enc-a-prog's b = 0xF5C reads 0xC0400080
  (`X-R39STEP-20261124-160758`). The assembler now uses the firmware's forms: +0x1000.. as
  addr - 0x800 | 1, +0xC00.. as addr & 0x7FC | 1, and +0xF00.. as addr. It refuses other ranges
  in 0x800..0xFFF. The rule itself is open: `q.h264.vce.io_addr_form`.
- **A memory operand in the word after an `ld` reads the load's word.** In
  `ld r34, [r39 + 0x1400]; and r16, r16, [0x11C0]`, r16 was ANDed with the type word just loaded.
  Every one of the 32 MBs in the trace fits that and nothing else
  (`X-R39STEP-20261124-160509`, the replay's address search). enc-a-prog and dec-prog never have
  this pair.
- **An `ldio` in the word after an `st` doesn't write its register.** In
  `st p, [r43 + 0x1500]; ldio r55, [0x1114]`, r55 kept its old value until the next ldio
  (`X-R39STEP-20261124-161126`, trace records 262-267). enc-a-prog never has this pair.
- **p in the word after a load.** `ldio r55, [0xF5C]; stio p, [0x104]` and
  `ld r55, [r43 + A_13FC]; stio p, [0x734]` gave a stream that differed from enc-a-prog's at the
  first MB of each row, although every register in the trace agreed with the model
  (`X-R39STEP-20261124-161434`). With `nop; setp r55` between, as enc-a-prog does with its
  `or z, r49; stio s1`, the stream matches (`R39-20261124-162213`). Which of the three changed
  loads mattered was not isolated. All three loads have a base register or are ldio; dec-prog's
  `ld r11, [0x17C]; stio p` at +0xE90 (no base) is the earlier evidence that p can follow a load.

The single-step trace of our program (`tests/x-r39-step.c`, R38's chain) agrees with the model
in every register and flag at every step. The one exception is the word our dma.rd brings in,
which the model doesn't have. So the model's ALU, branch, flag and load semantics hold for this
program. What the trace cannot show is the value of p that a stio writes.

enc-a-prog run with our data image, or a fill pattern, over data +0x1000..+0x1FEF gives the same
stream (`X-R39DMEM-20261124-162036`, three runs, 341 bytes crc32 d4a15464 each). The codec does
not read that half of data memory, so our image there is safe.

## Our own encoder program for I and P slices (R40)

`code/vce/src/r40-enc.vasm` (2232 bytes, crc32 1cb0a0e4; 544-byte data image at +0x200, crc32
282e1468) replaces enc-a-prog for all six frames of R17's encode: the IDR slice and five P slices.
It is R39's I-slice program plus the P path, written from the R38 replay of enc-a-prog's frames 1..5:

- Per P MB it waits for +0x1028 bit 31 to clear and reads +0x1030. It picks intra when
  +0x101C + +0x1030 >= +0x1018 + (r4 >> 21 & 0x7FF), using enc-a-prog's own compare form
  `fl #0, r9, rA` (cond 9 = hs against p) as at +0x079C. An inter MB takes its partition from
  +0x1028 bits 1:0 and is a skip candidate when +0x1028 bit 4 is set.
- A coded MB that is not a skip candidate writes +0x1068 = 0x10000000 | skip run. An inter one
  writes +0x11C8 = partition and +0x11D0 = 0x1000, then copies +0x11F4..+0x1210 to +0x1214..+0x1230.
- A skip candidate with cbp 0 that is not the slice's last MB is skipped: +0x12A0 = 1, and the
  skip run grows. Otherwise it is coded: +0x12C8 = 0x10000000 | skip run, +0x12D0 = 0x80001, then
  +0x12D4/+0x12D8 are copied to +0x12DC/+0x12E0.
- Every coded P MB writes +0x12EC = inter | last << 1. Any coded cbp carries mb_qp_delta.
- An intra MB in a P slice writes +0x10E4 = 5.
- `vce-sim.py --enc R38-log --ours r40-enc.bin --ours-data r40-enc-data.bin --ours-pool 0x200
  --ours-entry 0xc --frames 0,1,2,3,4,5` gives enc-a-prog's codec writes and DMA operations in all
  six frames, with every replayed read consumed.
- On hardware the stream is bit-identical to enc-a-prog's: 2232 bytes, crc32 bfff0fef, frames of
  2728/3800/3048/2816/2216/3248 bits, every frame stopping with reason 0 (`R40-20261124-173508`).

Two things came out of the hardware runs:

- **No codec access right after a data-memory store.** With `st p, [S_SKIP]; stio #1, [0x12A0]`
  (the skip), frame 1's stream was a bit-exact prefix of enc-a-prog's up to the hang.
  - The codec never set +0x100C bit 8 for MB 21, after four skipped MBs; MB 20's +0x1250 read
    0xF where enc-a-prog's reads 0.
  - The single-stepped trace (`X-R40STEP-20261124-165221`) agreed with the model in every
    register for 30000 steps. Every codec read and write up to MB 20 equalled enc-a-prog's.
  - With the branch word between the store and the stio (the skip now in the branch's delay
    slot, as enc-a-prog +0x0FC0), all six frames are bit-identical (`R40-20261124-173038`,
    `-173508`).
  - R39 found the same for ldio. `vce-as.py` now refuses an ldio or stio in the word after an st.
  - Not the cause, each tried on hardware with no change to the 646-byte failing stream:
    - our arrays above or below +0x1000 (`R40-20261124-170148`);
    - r1 bit 24 / r5 kept as enc-a-prog keeps them (`-170501`);
    - the skip run at enc-a-prog's +0x128 (`-170714`);
    - fl in place of cmp (`-171004`);
    - an extra +0x106C read (`-171458`);
    - an end-of-MB fl (`-171732`);
    - 12 nops after every stio (`X-R40PAD-20261124-172517`);
    - enc-a-prog for frame 0 (`X-R40MIX-20261124-171252`).
  - Moving enc-a-prog's own per-column arrays (+0x29C, +0x49C, +0x59C, +0x61C, +0x69C) by 0x40
    leaves its stream unchanged, so the codec reads none of them (`X-R40PATCH-20261124-172103`).
  - Never skipping completes all six frames (`X-R40NOSKIP-20261124-172843`, a different stream
    by design).
- **Codec addresses through data memory (hypothesis, `q.h264.vce.io_addr_form`).**
  - Every ldio/stio of enc-a-prog with b bit 0 set has, at data word b & 0xFFC of enc-a-data, a
    value shaped like a codec address. These are the 0x005xxxxx / 0x0060xxxx words at
    +0x75C..+0xC38, which no enc-a-prog word reads as data.
  - Examples: b 0x801 "+0x1000" → 0x00508000; 0x835 "+0x1034" and 0xBE9 "+0x13E8" → 0x00500100;
    0xBA9 "+0x13A8" and 0x8E5 "+0x10E4" → 0x00500E34; 0xBB1 "+0x13B0" → 0x00500E30 (each of these
    is a value then a 0x1000/0x1100 write: SYMBOL/PUTSYM-like); 0xAA1 "+0x12A0" and 0xAED "+0x12EC"
    → 0x00601000.
  - With zeros instead of enc-a-data below +0x1000 our program hung in the first MB
    (`R40-20261124-164321`, BITS_WRITTEN stayed at the 228 header bits). With enc-a-data loaded
    (and no part of enc-a-prog), frame 0 is bit-identical (`R40-20261124-170148`).
  - The table word is not the whole rule. R39's b = 0x75D (slot 0x75C = 0x00500100) read
    0x68323634, while b = 0x835 (slot 0x834, the same 0x00500100) reads the 0xC0400080 status.
  - So enc-a-data is still loaded under our program, as the address table. Our program reads
    none of its constants.

## Stop and branch behaviour (summary)

- `00FFF000` (halt) stops with reason 0 at once (R29). `signal` stops only for an enabled
  endcode (VCE +0x28 bits 7:0, 8 bits wide, R29). dec-prog ends with `event #1; or r17, z, #7;
  signal r17` at +0x1580..+0x1588, and the decoder's check expects reason 7 (both traces stop
  there: STATUS 0x820700A0, EX0 0x158C).
- Every branch (b, b.t, b.f, jr) has exactly one delay slot (probes 58-61, 207). The link
  register gets PC + 8.
- Conditional branching is the predicate on op 70 (72 = b.f, 73 = b.t) after a cmp/tst/fl.

## Coverage of dec-prog

- `vce-dis.py --trace` names every word dec-prog executes in the trace: 535 distinct words,
  opcodes 04 08 0a 0c 28 2a 2c 2e 38 3a 3c 3e 70 72 73 80 82 90 b0 b4 b6 c4 c6 d0 d2 d6 e8 ea f0
  f2 f4 f6. **Words it cannot name: 0** (`...-vce-dis-trace.txt` line 883).
- With simP (R32) dec-prog executes 599 distinct words across the I and P traces (139 of them only
  in P slices); still no unnamed word among them, and none of the unnamed words below executes.
- dec-prog words it can't name are all outside the traced path: op 04 with sub 21/22/23 (8 words,
  first at +0x17C), op 20 (2, +0x488), 22 (2, +0x32C), 24 (8, +0x1E0), 40 (3, +0x9D0), 44 (1, +0xB2C),
  48 (3, +0x9DC), 4c (1, +0xB38), be (1, +0x10D4). That is 29 of 1719 words
  (`vce-dis.py --dis vce/dec-prog.bin`). enc-a-prog adds op 06, 30, 32, 34, 8c, a8, aa, bc and
  c0 (96 unnamed words).

### dec-prog in the firmware's own decode (R36, baseline for R37)

- Method (`tests/r36-fw-dec-step.c`, `R36-20261124-130805.log`): an entry trap. The halt word
  `00FFF000` goes over dec-prog's entry word (+0x9A4), both in VCE program memory and in the
  firmware's in-RAM reload source (VC 0x0EC316A8). The firmware reloads dec-prog during a decode;
  a trap only in VCE memory was lost (`vcfw.vce.loadprogram_copy` notes).
- Every launch stops at the entry with reason 0, and the firmware keeps waiting. The ARM puts the
  entry word back, sets PC_PF0 = 0x9A4 and +0x24 = 0xFF / +0x28 = 0xA0, and steps the slice.
  - The start-sequence writes are needed: after the halt, STATUS keeps bit 0 (0x...A1) and
    CONTROL = 3 does not step (`R36-20261124-124915.log`, L0: 1 step, PCs unmoved).
  - Stepping ends on a second halt word over the `event #1` at +0x1580. The halt stops the VCE as
    soon as it reaches EX0: the last record has EX0 0x1580, the record before has 0x1564.
  - The last three words (+0x1580..+0x1588) then run free: CONTROL = 0, PC_PF0 = 0x1580,
    CONTROL = 1. Every one of the 24 slices stopped with reason 7 at EX0 0x158C. Both decodes'
    frames are byte-identical to ffmpeg's (`R36-20261124-130805-check-decode.txt`).
- Coverage of the R26 constrained-baseline stream (`R36-20261124-130805-vce-dis-r36.txt`):

  | slices                 | distinct words | of the 29 words named by R34's ops |
  |------------------------|----------------|------------------------------------|
  | I (frame 0, 4 slices)  | 485            | 0                                  |
  | P (frames 1..5, 20)    | 624            | 0                                  |

  - 139 words run only in P slices; none runs only in I slices.
  - The per-slice step counts are 2438..2692.
- Against our own decode of the same slices (R30's `r30_trace`): the executed PC sequences of
  frame 0 slice 0 and frame 1 slice 0 are equal for the first 2399 and 2289 words. Both first
  differ after `cmp.gt z, [0x14c]` (+0x844) at `b.t 0x860` (+0x848). The firmware takes that
  branch (next word +0x860) and our R28 decode falls through to +0x850. That is the per-MB
  countdown in data +0x14C on the slice's last MB, so the two decodes' +0x14C launch values (or
  countdowns) differ. Firmware 2549 / 2439 words, ours 2568 / 2458.

### Which features reach dec-prog's 29 words (R37)

- Method: R36's entry trap and stepping, run by `tests/r37-fw-feature-trace.c` in
  `R37-20261124-132026.log`. The program decodes 7 streams, each on a fresh `ril.video_decode`
  component: the R26 stream first (the control), then one stream per feature. The feature streams
  come from `tools/make-feature-streams.sh` (files, commands, ffprobe reports and libx264 logs under
  `code/streams/r37-*`). Each is 128x64, 6 frames with 4 slices each, R26's settings with every
  optional tool off and one turned on.
- For every stream, VCE program memory after the priming decode matched dec-prog.bin's per-KiB
  CRCs, so **all six features run dec-prog**; none loads another VCE program.
- All 7 × 24 launches stopped at the trap with the firmware waiting. Every slice stepped to the event
  word and its tail stopped with reason 7. No launch escaped.
- The coverage is `vce-dis.py --r37` (`R37-20261124-132026-vce-dis-r37.txt`). The decode match is
  the Pi's per-frame CRC-32s plus `check-decode.py --r36` per stream
  (`R37-20261124-132026-check-decode.txt`).
- The control matches R36: 485 distinct words in I slices and 624 in P.

| stream (feature) | field that shows it (`h264-slices.py --features`) | distinct words (I / P / B) | words the control did not run | firmware decode = ffmpeg |
|---|---|---|---|---|
| r26 (control, constrained baseline) | - | 485 / 624 / - | - | 12 of 12 frames byte-identical |
| r37-cabac (CABAC, Main) | entropy_coding_mode_flag 1 | 464 / 554 / - | 12 | 12 of 12 |
| r37-t8x8 (8x8 transform, High) | transform_8x8_mode_flag 1 | 485 / 586 / - | 0 | 12 of 12 |
| r37-bframe (B frames, Main) | 12 B slices (IPBBPB decode order) | 485 / 624 / 709 | 132 | 12 of 12 |
| r37-wpred (weighted P, Main) | weighted_pred_flag 1, 20 slices with a coded luma weight (117/128) | 485 / 582 / - | 0 | 12 of 12 |
| r37-ref3 (3 refs, Baseline) | num_ref_idx_active 2..3, 10 P slices whose first coded MB has ref_idx_l0 1 | 485 / 516 / - | 0 | 12 of 12 |
| r37-mbaff (MBAFF, Main) | frame_mbs_only_flag 0, mb_adaptive_frame_field_flag 1 | 519 / 662 / - | 124 | 12 of 12 |

"12 of 12" counts the 6 frames of the priming decode plus the 6 of the stepped decode.

The 29 words (named since R34/R35; unnamed before R34). Counts are execution counts summed over a
stream's 24 slices.

| word | value | disassembly | executed by |
|---|---|---|---|
| +0x17C | 04cac580 | add.p r50, r44, p | B frames only: 68 (B slices only, 3..7 per slice) |
| +0x32C | 2267f07c | ldb.f r25, [z \| 0x7c] | B frames only: 265 (B slices only). In 10 of the 12 B slices it runs exactly 4 × the +0x17C count; in frame 3 launch 1 it runs 17 for 5, and in frame 5 launch 3 it runs 20 for 6. That is 7 fewer than 4 × 68 = 272 (per-slice lines in `-vce-dis-r37.txt`) |
| +0xB80 | 40052000 | dma.rdaddr #1, r18 | B frames only: 96 (B slices only, 8 per slice = once per MB) |
| +0xB8C | 48052000 | dma.rd #1, len r17, dmem r18 | B frames only: 96 (B slices only, once per MB) |
| +0x1E0, +0x1EC, +0x1F4, +0x20C, +0x234, +0x260 | 24bb2000 / 24b72000 ×5 | ldh r46/r45, [r50 \| 0] | unreached |
| +0x44C | 227bf07c | ldb.f r30, [z \| 0x7c] | unreached |
| +0x474, +0x478, +0x484, +0x488 | 04796580, 2479e000, 04797580, 2065e000 | add.p / ldh / add.p / ldb (r30) | unreached |
| +0x550 | 206dc000 | ldb r27, [r28 \| 0] | unreached |
| +0x5F8, +0x600, +0x614, +0x628, +0x62C | 24965000, 0495e540, 04960540, 048e15a0, 0491f5e2 | ldh / mul.p / mul.p / sub.p / rsub.p | unreached |
| +0x878 | 044d3580 | add.p r19, r19, p | unreached |
| +0x9D0, +0x9DC | 40092000, 48052000 | dma.rdaddr #2 / dma.rd #1 | unreached |
| +0xB2C, +0xB38 | 44092000, 4c052000 | dma.wraddr #2 / dma.wr #1 | unreached |
| +0xB58, +0xB64 | 40092000, 48052000 | dma.rdaddr #2 / dma.rd #1 | unreached |
| +0x10D4 | be34c008 | rsub.f r13, r12, #0x8 | unreached |

- **25 words are unreached** by every feature tried: CABAC, the 8x8 transform, B frames, explicit
  weighted P prediction, 3 reference frames with ref_idx 1 coded, and MBAFF. Each was tried at
  128x64 with one slice per 8 MBs. Not tried: PAFF field pictures (libx264 cannot code them),
  implicit or explicit weighted bi-prediction (weightb was off), B-pyramid, temporal direct, long-term
  references, and pictures wider than 128 pixels.
- Interpretation (a hypothesis, not tested): the B-only words fit direct-mode or list-1 work. A
  per-MB DMA read (+0xB80/+0xB8C) fits the co-located MB's motion data. A word that usually runs 4 times
  per +0x17C (+0x32C: 4 × in 10 of 12 B slices, fewer in the other 2) fits a per-8x8 step that
  some 8x8 blocks skip.
- Features that add no word to the control's set (8x8 transform, weighted P, 3 refs) change no VCE
  path beyond the control's. They take fewer distinct P-slice words, because their P slices use
  fewer MB types. Whatever these features change happens outside the VCE's program, or through
  data the VCE passes on.

## Coverage of enc-a-prog (R33)

- **Log**: `ladder/results/R33-20261124-112939.log` (L33). R17's 6-frame encode runs unstepped first.
  Then it runs again with frame 0 (the IDR / I slice) and frame 1 (the first P slice) each
  single-stepped with CONTROL = 3 from its launch (PC 0xC) to its stop. Each step records STATUS,
  PF0, EX0 and the changed registers r0..r63; no codec words were recorded. The traces are in BULK
  `r33_trace` (771232 bytes, crc32 77575638, R30's `VTR1` format). The stepped stream is
  bit-identical to the unstepped one and to R17's accepted stream: 2232 bytes, crc32 bfff0fef
  (`R33.same_bits`). `check-encode.py` decodes 6 frames typed I P P P P P, worst PSNR Y 67.77 dB
  and Cb 63.46 dB (`R33-20261124-112939-laptop.txt`). Stepping doesn't change what the encoder
  writes.
- **Tool**: `tools/vce-dis.py --trace L33 --bulk r33_trace --prog vce/enc-a-prog.bin --coverage 0=I,1=P`,
  saved as `ladder/results/R33-20261124-112939-vce-dis-trace.txt` (T33).
- **I slice** (frame 0): 13140 steps, stop reason 0 (STATUS 0x80000001) at EX0 0x8. 13137
  instructions executed, **736 distinct words of 1560** (T33 lines 2-4).
- **P slice** (frame 1): 13491 steps, stop reason 0 at EX0 0x8. 13488 instructions,
  **881 distinct words of 1560** (T33 lines 741-743).
- The Pi's own counts in L33 are 737 and 882. They also count the stale EX0 of records 1-2
  (see "Pipeline records").
- Over both slices: 889 distinct words (T33 line 1731). The model check over both traces gives 13458
  agree and 0 differ: 2642 branches, 2411 compare flags, 236 `fl` flags, 4814 register results
  and 3591 predicate skips. 12929 words can't be checked (memory or codec operands, or an
  unnamed word) (T33 lines 1625-1631).
- **Stall handshake**: both stepped frames end up in the wait loop at +0x141C..+0x1484. The loop
  reads codec +0x13C8 / +0x13CC with `ldio` and leaves through `fl #0` or the data word at
  [0x25C]. It makes no progress until ENCSN MARK = 0 is written. That happened once per frame,
  at step 1536, with BITS_WRITTEN 264 in frame 0 (L33 `stall handshake 1` notes).
  - Unstepped, frame 0 likewise stalls at BITS_WRITTEN 264 in the first wait and finishes after
    MARK = 0 (L33 `encode f0`), as in R17.
  - Earlier attempts' detectors:
    - `R33-20261124-110418.log` looked for "no register change". This loop reloads r48 on every
      pass, so no handshake was ever given, and frame 0 looped up to the step limit.
    - `R33-20261124-112206.log` used one 256-step chunk with a repeated register state. That
      fired in the counted loop at +0x428..+0x450, whose counter is in data memory, so frame 0's
      MARK = 0 came early. The stream was still identical, and the coverage counts there were
      731 / 881 with the same 29 / 33 unnamed words.
  - The observations of both attempts were deleted. The detector now needs the repeated state in
    4 chunks in a row.
- **Pipeline records**: records 0..2 hold stale EX0s. Record 2's EX0 is the word before the entry
  (+0x8, the halt word, in enc-a-prog), and the entry word is in EX0 at record 3 (L33 note
  `first executed EX0 0xc`). `vce-dis.py --trace` now starts counting at record 3. Before R33 it
  counted record 2 as well, which put dec-prog's +0x9A0 into R30's frame 0 count. Re-run on the
  R30 log, frame 0 has 398 distinct words (not 399); the union over both slices is still 535.
- **Unnamed words**: `vce-dis.py --dis vce/enc-a-prog.bin` can't name 96 words.
  - 33 of them executed: 29 in both slices and 4 only in the
    P slice. None ran only in the I slice.
  - The other 63 did not execute in either slice (T33 lines 1632-1730).
  - The executed ones use ops 04, 20, 22, 24, 30, 32, 34, 40, 48, aa, bc, be, c0.
  - Ops 06, 26, 44, 4c, 8c, a8 never ran.
  - The vce-opcodes rung probes these ops.

| word | value | op | executed (L33, T33) |
|---|---|---|---|
| +0x0108 | 3443f086 | 34 | I and P |
| +0x0138 | bcc30004 | bc | I and P |
| +0x017C | 40075000 | 40 | I and P |
| +0x0188 | 48075000 | 48 | I and P |
| +0x01AC | 3043f084 | 30 | I and P |
| +0x01D0 | c0aeb000 | c0 | I and P |
| +0x01E0 | c0b6d000 | c0 | I and P |
| +0x01EC | c0bef000 | c0 | I and P |
| +0x0244 | 06c21540 | 06 | not executed |
| +0x0254 | 04c0e583 | 04 | not executed |
| +0x0258 | 04c305a1 | 04 | not executed |
| +0x0260 | 04c06583 | 04 | not executed |
| +0x0288 | 40075000 | 40 | not executed |
| +0x0294 | 48075000 | 48 | not executed |
| +0x02AC | 205b0000 | 20 | not executed |
| +0x04EC | 3243f284 | 32 | I and P |
| +0x0534 | 04c28540 | 04 | not executed |
| +0x0544 | 40035000 | 40 | not executed |
| +0x0554 | 48075000 | 48 | not executed |
| +0x0574 | 20c30000 | 20 | not executed |
| +0x0580 | 3247f084 | 32 | not executed |
| +0x058C | 3043f084 | 30 | not executed |
| +0x05A4 | 06c21540 | 06 | not executed |
| +0x05B4 | 04c0e583 | 04 | not executed |
| +0x05B8 | 04c305a1 | 04 | not executed |
| +0x05C0 | 04c06583 | 04 | not executed |
| +0x05E8 | 40075000 | 40 | not executed |
| +0x05F4 | 48075000 | 48 | not executed |
| +0x060C | 208f0000 | 20 | I and P |
| +0x069C | 04c27580 | 04 | not executed |
| +0x06A0 | 205b0000 | 20 | not executed |
| +0x077C | 22c3f084 | 22 | P only |
| +0x0790 | 04b2c581 | 04 | P only |
| +0x0798 | 04c17580 | 04 | P only |
| +0x07EC | 04c17580 | 04 | I and P |
| +0x0850 | 3247f284 | 32 | P only |
| +0x0860 | 30030000 | 30 | I and P |
| +0x0868 | 04c17580 | 04 | I and P |
| +0x0880 | 04c30581 | 04 | I and P |
| +0x0898 | 04c30581 | 04 | I and P |
| +0x08C0 | 3003f280 | 30 | not executed |
| +0x0930 | 8cc30875 | 8c | not executed |
| +0x0950 | bec15006 | be | not executed |
| +0x0980 | 34070000 | 34 | not executed |
| +0x09B8 | 34070000 | 34 | not executed |
| +0x0A64 | bec15006 | be | I and P |
| +0x0A94 | 34070000 | 34 | not executed |
| +0x0ACC | 34070000 | 34 | I and P |
| +0x0B80 | 3003f288 | 30 | not executed |
| +0x0BBC | 8cc3095d | 8c | not executed |
| +0x0DF4 | 3403f270 | 34 | not executed |
| +0x0E00 | 3403f278 | 34 | not executed |
| +0x0E10 | 3403f272 | 34 | not executed |
| +0x0E20 | 3403f27a | 34 | not executed |
| +0x0E30 | 3403f274 | 34 | not executed |
| +0x0E40 | 3403f27c | 34 | not executed |
| +0x0E50 | 3403f276 | 34 | not executed |
| +0x0E60 | 3403f27e | 34 | not executed |
| +0x0E80 | 26c3f086 | 26 | not executed |
| +0x0EA4 | 3447f086 | 34 | not executed |
| +0x0EA8 | 3443f086 | 34 | not executed |
| +0x0ECC | 20c30000 | 20 | not executed |
| +0x0EE8 | 24c30000 | 24 | I and P |
| +0x0FC8 | 3243f284 | 32 | not executed |
| +0x107C | 3403f270 | 34 | not executed |
| +0x1088 | 3403f278 | 34 | not executed |
| +0x10DC | 046255a0 | 04 | I and P |
| +0x1104 | aa618af5 | aa | I and P |
| +0x1110 | be618af9 | be | not executed |
| +0x1134 | 04c30580 | 04 | not executed |
| +0x115C | 04c30580 | 04 | not executed |
| +0x1344 | 04c30580 | 04 | not executed |
| +0x1350 | 04c30580 | 04 | not executed |
| +0x13AC | 04c30580 | 04 | I and P |
| +0x13B4 | 20c30000 | 20 | I and P |
| +0x1434 | bcc30a5c | bc | I and P |
| +0x144C | 04c09580 | 04 | I and P |
| +0x14CC | 04c06580 | 04 | I and P |
| +0x1528 | 20c30000 | 20 | I and P |
| +0x1540 | 30030000 | 30 | I and P |
| +0x156C | 20c30000 | 20 | I and P |
| +0x1580 | 30070000 | 30 | I and P |
| +0x15B0 | 3243f298 | 32 | not executed |
| +0x15BC | 3047f298 | 30 | not executed |
| +0x15E0 | 04c06540 | 04 | not executed |
| +0x15E8 | 04c14581 | 04 | not executed |
| +0x15EC | a8c3002c | a8 | not executed |
| +0x15F4 | 04d4f581 | 04 | not executed |
| +0x15FC | 44035000 | 44 | not executed |
| +0x1608 | 4c075000 | 4c | not executed |
| +0x162C | 04c06540 | 04 | not executed |
| +0x1634 | 04c14581 | 04 | not executed |
| +0x1638 | a8c3002c | a8 | not executed |
| +0x1640 | 04d4f581 | 04 | not executed |
| +0x1648 | 40035000 | 40 | not executed |
| +0x1654 | 48075000 | 48 | not executed |

## R34 opcodes (one-instruction probes, each against a nop control)

- **Log**: `ladder/results/R34-20261124-115935.log` (L34). "R34 probe N" is a pair of
  line groups there: `NOTE PCTL N ...` (the control: the probe's subject word replaced by the nop
  e8fff000) and then `NOTE PROBE N ...` (as written). Each run prints the changed registers, the
  changed data words, the changed words of three SDRAM buffers (S filled with 0x3C000000 | offset,
  A and B zeroed), PCs, STATUS and VCE +0x00..+0x3C. The harness is R30's: words at 0x200, then two
  nops, then halt words. r0..r62 come from R30's table plus the probe's overrides. Data memory is
  0xA5000000 | offset plus overrides: 0x600 = 0x44332211, 0x604 = 0x88776655, 0x84 = 0xDDCCBBAA,
  0x1084 = 0x87654321, 0x270 = 0x0F0E0D0C and 0x1270 = 0x1B1A1918 where the table says so.
- **Probe table**: `tools/vce-dis.py --emit-probes34` (184 probes, `include/gen/r34-probes.h`). There
  were four rounds. Round 1 (probes 0-108) used the field layouts the two programs use. Each later
  round had fresh inputs, and its predictions were made by the model fitted to the earlier rounds,
  before the run:
  - round 2 (109-154): 29 of 42 matched (`R34-20261124-115227.log`);
  - round 3 (155-171): 8 of 15 matched (`R34-20261124-115628.log`);
  - round 4 (172-183): 9 of 11 matched (L34).
  The misses were refitted, and they are the findings below.
- **Report**: `tools/vce-dis.py --probes L34` is saved as `R34-20261124-115935-vce-dis-probes.txt` (P34).
  With the final model, 177 of 178 predicted probe runs match and 178 of 179 controls match. Every
  one of the 18 opcodes (and 26) has at least one probe that differs from its control.
  - Probes that stay outside the model: 149, 150, 151 (the runaway transfers below), 153, 161 and
    179 (the p history after a multiply).
  - The probe the model gets wrong: 183.
  - Per opcode, the counts are in P34's last lines.
- **Trace check** (R34.trace_fit): `vce-dis.py --trace` on R33's log with this model is saved as
  `R34-20261124-115935-vce-dis-trace-R33.txt` (T34).
  - The executed words the new ops name that have no data-memory, SDRAM or codec operand:
    **526 agree, 0 differ**, 0 not checkable. That is 15 distinct words: 3 `nor`, 2 `rsub`
    (+0x138 run, +0xA64 skipped 50 times), 9 `add.p` (3 of them with s1, whose value is the
    `ldio` two words before, taken from the trace) and 1 `sub.p`.
  - The model check over both traces as a whole: 13934 agree, 0 differ.
  - On R30's dec-prog trace it is unchanged: 2560 agree, 0 differ.
- **Listings**: `R34-20261124-115935-dis-enc-a-prog.txt` and `-dis-dec-prog.txt`
  (`vce-dis.py --dis`). The words the disassembler cannot name are now 0 of 1560 and 0 of 1719. The
  words named by R34's ops are 96 and 29, which are exactly R33's unnamed lists.

| op | name (vce-dis.py) | operation | evidence (R34 probes; L34) |
|----|------|-----------|----------|
| c0 | nor | d = ~(a \| b) | 0-5, 136, 137 (r6 = 0x100, #0x100 gives 0xFFFFFEFF, so not xnor); T34 +0x1D0/+0x1E0/+0x1EC |
| bc | rsub | d = b - a | 6-12, 134, 135; T34 +0x138 (`rsub r48, r48, #4`: 0 -> 4) |
| be | rsub.f | bc with predicate .f (runs only with the flag clear) | 13 (runs), 14 (flag set: same as the control); T34 +0xA64 (50 skips) |
| a8 | mul | d = sx16(a) * sx16(b), the low 32 bits of a signed 16 x 16 product. a bits 31:16 are ignored (0x12345 * 3 = 0x69CF, probe 109). The register is written **one word late**: the next word still reads the old d (21, 112). The next word's p is the old p (111: `mul; st p` stores the p from before). The mul's slot in the result history holds the product two words on (161, 179: `st s1` stores 0x134) | 15-21, 109-112, 161, 162, 179 |
| aa | mul.f | a8 with predicate .f | 22, 23 |
| 8c | asrb | d = b >> (a & 31), arithmetic: b is the value and a the count, as 94 shrb is to 90 shr | 24-30, 131-133 (r8 = 31 on 0xA50001C0 gives 0xFFFFFFFF) |
| 04 b 0x540 (sub 21) | mul.p | d = sx16(a) * sx16(q), with q chosen by b & 7 (below). One word late, as a8 | 31-41, 113, 114, 158, 177 |
| 04 b 0x560 | mulh.p | d = (sx16(a) * sx16(q)) >> 16, arithmetic (0x7FFF * 0x7FFF gives 0x3FFF, -0x8000 * 0x155 gives 0xFFFFFF55). Not used by either program | 40, 115-118, 159, 160, 180 |
| 06 | mul.p.f | 04 with predicate .f; enc-a-prog +0x244 / +0x5A4 `06c21540` | 31 (runs), 32 (skipped), 33 |
| 04 b 0x580 (sub 22) | add.p | d = a + q | 42, 44, 45, 47-49, 119-122, 155, 172-175 |
| 04 b 0x5A0 (sub 22) | sub.p | d = a - q | 43, 50, 51, 123, 156, 157, 176 |
| 04 b 0x5C0 (sub 23) | subc.p | d = a + ~q (= a - q - 1). The same with the flag set or clear (124, 125, 126), so not a borrow from the flag. Not used by either program | 52, 56, 57, 124-126 |
| 04 b 0x5E0 (sub 23) | rsub.p | d = q - a | 53-55, 58, 127, 178 |
| 20 | ldb | d = zero-extended byte at (a \| off) | 59-67, 138-140, 163 |
| 22 | ldb.f | | 68, 69 |
| 24 | ldh | d = zero-extended halfword at (a \| off) & ~1 (r8 = 0x601 reads the halfword at 0x600) | 70-77, 141, 142, 164 |
| 26 | ldh.f | | 78, 79 |
| 30 | stb | byte at (a \| off) = low byte of the store source (d as for st: 0 = p, 1..2 = s1..s2, 16..31 = #d-16) | 80-86, 143, 144, 166 |
| 32 | stb.f | | 87 (runs), 88 (skipped), 89 |
| 34 | sth | halfword at (a \| off) & ~1 = low half of the source; the s1/s2 sources as for st (98, 145) | 90-98, 145, 146, 165 |
| 40 | dma.rdaddr | latches r[a] as the SDRAM **read** address. d = 0, 1, 2 gave the same result (99, 101, 102), and r[a-1] is not used (104: r52 = 0x10) | 99, 101, 102, 104 |
| 48 | dma.rd | copies r[a - d] bytes from the read address to data memory r[a], then advances the read address by that count. A control without its 40 goes on from where the last transfer ended (controls of 101, 102, 104). d = 1 in both programs (length r[a-1]); d = 2 used r[a-2] (168); d = 0 used r[a] (150, 167) | 100, 103, 147, 148, 167, 168 |
| 44 | dma.wraddr | latches r[a] as the SDRAM **write** address. It is a separate register from 40's: in probe 170 a 48 after a 44 went on from the last read address | 106, 107, 154, 170 |
| 4c | dma.wr | copies r[a - d] bytes from data memory r[a] to the write address, then advances it. The control of 106 (no 44) wrote at B+8, after probe 105's B+0..7 | 105, 108, 152, 169 |

- **op 04, b & 7** (the second operand q of mul.p / mulh.p / add.p / sub.p / subc.p / rsub.p):
  - 0 = p, 1..3 = s1..s3, the result history. With `or r9..r12 #0x11..#0x44` before it, s1..s3
    are 0x33, 0x22, 0x11 (probes 37-39, 47-50, 58, 127).
  - 4..7 are made from the flag (STATUS bit 25), not from the history: 4 = flag, 6 = !flag,
    7 = -!flag, 5 = -flag. Round 2 (119-122, flag clear) and round 3 (155-158, flag set) gave the
    fit. Round 4 (172-178) then predicted every value with the flag the other way, and all of them
    matched, e.g. 5 with the flag set: 0x100 + (-1) = 0xFF (probe 172).
  - b bits 4:3 made no difference (44, 45, 57, 122).
- **Narrow load/store address** (20, 24, 30, 34):
  - The address is **r[a] | off**, not r[a] + off: r8 = 0x1082 with b 2 read the halfword at
    0x1082 (141), and r8 = 0x1272 with b 0x10 wrote 0x1272 (146).
  - off = b if b bit 11 is clear: a plain byte offset (b 0x86 reads byte 0x86, probes 65, 76, 83;
    not rot(b)).
  - If b bit 11 is set, off = memop(b), a word address. b 0x887 writes byte 0 of word 0x1884 (144),
    and b 0x885 reads byte 0 of word 0x884 (138).
  - Addresses wrap at 0x2000: r8 = 0x2000 read the halfword at 0 (142).
- **The programs' DMA idiom.** Every 40/44 in enc-a-prog and dec-prog is followed by one 48/4c
  with d = 1, and then `or rX, z, #8; signal rX` (signal #8; e.g. enc-a-prog +0x17C..+0x190,
  dec-prog +0x9D0..+0x9E4). The probes in that form (99-108, 147, 152) moved exactly r[a-1] bytes,
  and the signal #8 ran on.
  - Two cases stopped at the signal #8 with **reason 8**, STATUS 0x20801A0 (bit 8 set, EX0 one
    word after the signal):
    - a second 48 issued right after the first, with no signal #8 between (149);
    - a 48 with d = 0 whose length r[a] was 0x650 (150).
  - In both, far more than the requested bytes arrived (402 and 404 words). So signal #8 is where
    the programs check a transfer, and STATUS bit 8 is a transfer error. Endcode 8 is not in
    +0x28's 8-bit enable, so this stop is not an endcode.
  - Probe 151's zeros came from 150's read running on past S into A (the read address was S+0x810).
- **Not explained**:
  - 153: a 4c with d = 2 and r[a-2] = 0x0E333333 moved nothing and raised no error.
  - 183: a 40 and a 44 back to back, then `48 #2` with r51 = 8. It wrote 0x6E0 bytes (= r[a]) from
    data memory 0x6E0 *to* SDRAM at the 44's address, with STATUS bits 9 and 10 set (0x20006A1),
    and the following `4c` added nothing visible. Its control (no 48) moved nothing.
  - Neither program issues these sequences.
- **VCE +0x30** (`h264.vce.bad_addr.offset`) read 0 until probe 138 (`ldb r1, [z | b 0x885]`) and
  0xA5000884 (the data word at 0x884) from then on. What it latches is not understood.
- **Codec side**: none of these ops is a codec access. 40-4c move data between VCE data memory
  and SDRAM (the encoder's `dma.rd` at +0x188 fetches 8 bytes from r10, our {3, pointer} area,
  into data +0x150). R35 (below) looked for codec-side effects of the words whose VCE-visible
  effect is only partly explained (the d = 2 / d = 0 transfer forms, STATUS bits 8-10).

## R35: codec-side effects and the final listing of the 18 opcodes

- **Log**: `ladder/results/R35-20261124-121839.log` (L35), program `code/tests/r35-vce-codec-probes.c`.
  40 of R34's probes (one per ALU and narrow load/store form, and every DMA form, including the
  ones R34 left unexplained: 149, 150, 153, 183) were run again inside two codec set-ups, each probe
  as R34's pair: first its nop control (subject word = e8fff000), then the probe, each in a fresh
  set-up:
  - **ENC**: R17's encode set-up for an IDR slice (gates, ENCSN open with BUFADDR loaded on our
    zeroed 8 KiB output buffer, frame registers, slice set-up, pre-VCE writes, VCE r0..r15), then
    the probe program instead of enc-a-prog, then an ENCSN flush. All runs in one power-up.
  - **DEC**: R28's decode set-up for frame 0 (`r27-dec-seq.h` dec_frame: frame reset, picture
    table, MCI submit of the IDR access unit, SINT stream set-up with the slice header skipped,
    entropy-stage writes, launch values), then the probe program instead of dec-prog at the launch
    point, then dec_frame's completion. Each run in its own power-up (see "MCI" below).
  - Before every run the output buffer, a 4 KiB guard after it and (DEC) the reference picture are
    zeroed and read back (`... zero:` lines, all 164 confirmed zero). After every run the VCE block,
    r0..r63, 165 codec words (+0x100..+0x1FC, SINT +0xC00..+0xCB0, DECSD stripe and table, VCCACHE
    +0x4408C0..+0x4408E4, ENCSN BUFADDR/START/END/MARK/BITS_WRITTEN/STATUS, GCKENAA/B), VCE data
    memory, the SDRAM buffers S/A/B and the output/guard/ref buffers are kept. Each probe's
    `vce:`, `codec:`, `dmem:`, `ext:` and `buf:` lines print what differs from its own control, and
    its `sum:` line counts it ("codec side: none differ" when nothing does).
  - Codec words that differ between two controls of the same set-up are noisy (marked `~`). The
    lists are L35 lines 1098 (ENC: +0x4408C4, +0x4408E0, +0x4408E4) and 3028 (DEC: +0x4408C4,
    +0x4408E0). +0x4408C4 bits 31:30 and 12 change from run to run on their own (baseline lines
    129, 1254). For +0x4408E0/E4 see probe 149 below.
- **Result** (L35 lines 3030-3032): 82 + 82 runs, all stopped inside the limit, 0 hangs; the 42 + 42
  runs ending on the halt word all stopped with reason 0.
  - **No probe changed any output, guard or reference buffer word**, in either set-up: no VCE
    op writes the bitstream or a picture.
  - **No probe changed a codec register** apart from VCCACHE +0x4408E0/E4 after the two runaway
    transfers (below). In particular ENCSN BITS_WRITTEN and BUFADDR, SINT STRM_POS/STRM_STAT and
    +0x110 STATUS read the same as in the control after every probe. So none of the ALU, narrow
    load/store or DMA ops is a codec access; codec accesses are only `ldio`/`stio` (2c/3c) and the
    `fl` condition (04 sub 30).
  - **The VCE-visible effects match R34 in both set-ups**: e.g. 183 again copied 0x6E0 bytes from
    data memory 0x6E0 to B+0x40 with STATUS bits 9-10 set (ENC 1071-1097, DEC 2981-3027), 153 again
    moved nothing (ENC 928-950, DEC 2717-2759), 149/150 again stopped at the signal #8 with reason 8
    after filling ~400 data words.
  - **Runaway transfers and VCCACHE**: probes 149 (two 48s back to back) and 150 (48 with d = 0,
    length 0x650) set VCCACHE +0x4408E0 and +0x4408E4 to 0x10101010 (every byte 0x10). In DEC,
    where every run has its own power-up, both probes show it against controls reading
    0x11111110/0x11111111 (DEC 2578-2624, 2625-2671). In ENC, 149 shows it against a control
    reading 0x10 / 0 (ENC 849-875). +0x4408E0 already varied between earlier ENC controls (it is
    marked ~ on that line), and +0x4408E4 joined the noisy list only at probe 150's control. Probe
    150 shows no difference in ENC (ENC 876-902). That fits the words staying 0x10101010 through
    the next control in the same power-up, but the controls' values are not printed, so this is
    inferred. No other DMA probe (99-108, 147, 152-154, 167-170, 183) changed them.
    These are the words the drain polls with mask 0xC0C0C0C0, which 0x10 does not touch. So the
    VCE's SDRAM transfers seem to go through the VCCACHE: a transfer that goes wrong leaves bit 4
    set in each byte. What each byte means is not known.
- **MCI**: the first R35 run kept one power-up for the decode set-up too. From the 20th MCI submit
  on, the ring stayed empty (`R35-20261124-121544.log`, its observations deleted), because the MCI
  write pointer runs on across submits in one power-up (as `r27-dec-seq.h` notes). Each decode run
  now has its own power-up.

**The 18 opcodes** (operands and result from R34, cited as "R34 probe N" in L34, each against its
`PCTL N` control; side effects from R35 as "E a-b" / "D a-b" = the L35 lines of that probe's control
and probe in the ENC / DEC set-up). "Codec side: none" means that no codec word, output, guard or
reference buffer word differed from the control.

| op | name | operands | result | side effects | evidence |
|----|------|----------|--------|--------------|----------|
| 06 | mul.p.f | as 04 b 0x540, predicate .f | d = sx16(a) * sx16(q) if the flag is clear, else nothing | register written one word late; codec side: none | R34 31-33; E 275-298, D 1521-1564 (probe 31) |
| 20 | ldb | d, a, b (off = b, or memop(b) if b bit 11) | d = byte at (r[a] \| off), zero-extended | codec side: none | R34 59-67, 138-140, 163; E 442-465, D 1828-1871 (59) |
| 22 | ldb.f | as 20 | as 20 if the flag is clear | codec side: none | R34 68, 69; E 466-489, D 1872-1915 (68) |
| 24 | ldh | as 20 | d = halfword at (r[a] \| off) & ~1, zero-extended | codec side: none | R34 70-77, 141, 142, 164; E 490-513, D 1916-1959 (70) |
| 30 | stb | source d (0 = p, 1..2 = s1..s2, 16..31 = #d-16), a, b | byte at (r[a] \| off) = low byte of the source | codec side: none | R34 80-86, 143, 144, 166; E 538-561, D 2004-2046 (85) |
| 32 | stb.f | as 30 | as 30 if the flag is clear | codec side: none | R34 87-89; E 562-585, D 2047-2090 (89) |
| 34 | sth | as 30 | halfword at (r[a] \| off) & ~1 = low half of the source | codec side: none | R34 90-98, 145, 146, 165; E 586-608, D 2091-2134 (97) |
| 8c | asrb | d, a (count), b (value: imm or memop) | d = b >> (r[a] & 31), arithmetic | codec side: none | R34 24-30, 131-133; E 251-274, D 1478-1520 (24) |
| a8 | mul | d, a, b | d = sx16(r[a]) * sx16(b), low 32 bits | d written one word late; next p is the old p; codec side: none | R34 15-21, 109-112, 161, 162, 179; E 204-227, D 1390-1433 (15) |
| aa | mul.f | as a8 | as a8 if the flag is clear | codec side: none | R34 22, 23; E 228-250, D 1434-1477 (22) |
| bc | rsub | d, a, b | d = b - r[a] | codec side: none | R34 6-12, 134, 135; E 157-180, D 1302-1345 (6) |
| be | rsub.f | as bc | as bc if the flag is clear | codec side: none | R34 13, 14; E 181-203, D 1346-1389 (13) |
| c0 | nor | d, a, b | d = ~(r[a] \| b) | codec side: none | R34 0-5, 136, 137; E 51-156, D 1100-1301 (0) |
| 04 sub 21 | mul.p / mulh.p | d, a, b = 0x540 / 0x560 \| q-select (b & 7) | d = sx16(r[a]) * sx16(q), or that >> 16 | one word late; codec side: none | R34 31-41, 113-118, 158-160, 177, 180; E 299-346, D 1565-1652 (34, 40) |
| 04 sub 22 | add.p / sub.p | b = 0x580 / 0x5A0 \| q-select | d = r[a] + q / r[a] - q | codec side: none | R34 42-51, 119-123, 155-157, 172-176; E 347-393, D 1653-1740 (42, 43) |
| 04 sub 23 | subc.p / rsub.p | b = 0x5C0 / 0x5E0 \| q-select | d = r[a] + ~q / q - r[a] | codec side: none | R34 52-58, 124-127, 178; E 394-441, D 1741-1827 (52, 53) |
| 40 | dma.rdaddr | a | latches r[a] as the SDRAM read address (d ignored) | none visible alone (probe 100's control is 40 without its 48: no change); codec side: none | R34 99, 101, 102, 104; E 609-632, 657-727, D 2135-2177, 2222-2353 (99, 101, 102, 104) |
| 44 | dma.wraddr | a | latches r[a] as the SDRAM write address (separate from 40's) | none visible alone; codec side: none | R34 106, 107, 154, 170; E 728-798, 951-974, D 2354-2487, 2760-2804 (105-107, 154) |
| 48 | dma.rd | d, a | copies r[a-d] bytes from the read address to data memory r[a]; the address advances | a wrong transfer (back to back, or d = 0 with a large length) runs on ~1.6 KiB, stops at the next signal #8 with reason 8, and sets VCCACHE +0x4408E0/E4 to 0x10101010; otherwise codec side: none | R34 100, 103, 147-150, 167, 168, 183; E 633-656, 825-902, 975-1022, 1071-1097, D 2178-2221, 2534-2671, 2805-2893, 2981-3027 |
| 4c | dma.wr | d, a | copies r[a-d] bytes from data memory r[a] to the write address; the address advances | codec side: none, also for the d = 2 form that moves nothing (153) | R34 105, 108, 152, 153, 169; E 799-824, 903-950, 1023-1046, D 2488-2533, 2672-2759, 2894-2937 |

The rung's list names 18 opcodes: 06, 30, 32, 34, 8c, a8, aa, bc, c0, 04 sub 21/22/23, 20, 22, 24, 40,
44, 48, 4c and be. The table has 20 rows because 40/44 and 48/4c are listed separately. 26 (ldh.f, R34
78-79) behaves as 24 with predicate .f, with codec side none (E 514-537, D 1960-2003). **None of the 18
is unresolved.** Still open are only the details listed under "Open" (183's mixed sequence, 153's
no-op with a huge length, and what the VCCACHE bytes mean).

**Listings** (R35.isa_doc): `vce-dis.py --dis` on `vce/enc-a-prog.bin` and `vce/dec-prog.bin` is
saved as `ladder/results/R35-20261124-121839-dis-enc-a-prog.txt` and `-dis-dec-prog.txt`. Every word
is printed with its name. The last lines read "words the disassembler cannot name: 0" for both
(1560 and 1719 words), and "words named by R34's ops: 96" and "29".

## Open

- **Store sources s3..s15:** s1 and s2 are the result history (above). In the isolated probes
  s1, s2 and s4 read 0 (no earlier results; probes 50-53, 187, 188), s3 read 0x155 in probe 212 and 0
  in probe 225, s5 read 0xFFFFFFFF (probe 226). Probe 212 isn't explained by the history rule.
  `vce-dis.py`'s probe model still makes no prediction for d = 1..15.
- **fl condition** (`q.h264.vce.fl_condition`): what exactly it tests in its a operand.
- **Probe 208** (`jr r2` right after probe 207, which ran `jr r7; or r9, #0x77`) ends with
  r9 = 0x77 even though r9 was rewritten from the table before the launch. This happened in both
  L4 and L5. Not understood: possibly a word left from probe 207 that executes, or a write-back
  left pending across the halt.
- **op 0c (event)**: whether b selects anything (only #1 and #7 were tried; both set STATUS bit 31,
  which was already set before probe 169). **op 04 sub 30 (fl)**: which condition it reads.
- Ops not yet probed: none of the ones the two programs use (R34). R35 found no codec-side effect
  for any of them apart from VCCACHE +0x4408E0/E4 after a runaway transfer. Still open: probe 183
  (40, 44, then `48 #2` writing *to* SDRAM, STATUS bits 9-10), probe 153 (4c d = 2 with r[a-2] =
  0x0E333333 moves nothing), the meaning of the VCCACHE bytes, and whether ldio/stio/branches also
  OR their base register (only ld and st were probed).
- d0 and e8 both compute a | b in every probe; any difference between them (for example a flag
  side effect) hasn't been seen.
