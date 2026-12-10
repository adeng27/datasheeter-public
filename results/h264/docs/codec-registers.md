# BCM2835 H.264 codec: register map learned so far

Every entry cites its evidence: a hardware log under `ladder/results/`, or a source
(`facts/sources.*.toml` id and line) through its fact in `facts/codec.toml` /
`facts/power-clock.toml`. "hw" means read or written on this Pi; "src" means sources only.

## Region and access

| What | Value | Evidence |
|---|---|---|
| Codec register region | VPU bus **0x7F000000** (APB block 'h264') | src: codec-brcm-h264-h L2 (`h264.base.bus_addr`); hw: R3-20261119-064308.log, R3-20261119-064346.log |
| Who can reach it | the VPU only (EXECUTE_CODE `ld`/`st` stubs); ARM 0x21000000 is an SDRAM alias, not the codec | hw: R3-20261119-064308.log (ARM reads equal ARM RAM 0x01000000, unchanged with the block down) |
| Block down (H264RSTN clear, CM_H264 off, ASB stopped) | every read gives 0xDEADBEEF, writes are lost, no VPU hang | hw: R3-20261119-064308.log; R4-20261119-064818.log, R4-20261119-064849.log ("down:" lines) |
| VCE (vector engine) sub-region | bus 0x7F100000 (data +0x0, prog +0x10000, regs +0x20000, status +0x40000) | src: plat-brcm-hardware-vc4-h L559-566 (`h264.vce.*`); hw: control words +0x40000..+0x40030 read through the VPU route, R5-20261119-065448.log, R5-20261119-065515.log (see the VCE section) |

## Power, clock, reset (outside the block)

| Register | Bus address | Use | Evidence |
|---|---|---|---|
| PM_IMAGE | 0x7E100108 | bit 7 H264RSTN (1 = out of reset); parent domain IMAGE must be up (POWUP, ISFUNC) | src: linux-bcm2835-power L86, L615; hw: R1-20261119-063229.log (0x107F at entry), R2-20261119-063714.log (0x10FF up) |
| CM_H264CTL / CM_H264DIV | 0x7E101028 / 0x7E10102C | codec clock; up = 0x2D4 (SRC 4, ENAB, BUSY), off = 0x244; DIV 0x4000 | src: linux-clk-bcm2835 L55-56; hw: R2-20261119-063714.log |
| ASB_H264_S_CTRL / ASB_H264_M_CTRL | 0x7E00A018 / 0x7E00A01C | bridges: 0x7 stopped, 0x4 open; open M then S, stop S then M | src: linux-bcm2835-power L121-126, L277-330; hw: R2-20261119-063714.log, R4-20261119-064818.log |
| Power-on sequence | clk on, 1 us, clk off, H264RSTN, clk on, ASB M, ASB S | makes the block read and write (R4.write_readback) | src: linux-bcm2835-power L277-330 (`soc.h264.power_on_sequence`); hw: R4-20261119-064818.log, R4-20261119-064849.log |

## Registers inside the block (offsets from 0x7F000000)

### Read or written on the hardware

| Offset | Name | Observed | Evidence |
|---|---|---|---|
| +0x000 | H264_RC / APB ID | 0x68323634 ('h264'), stable; also read at every word of +0x000-0x0FC, 0x200-0x2FC, 0x360-0x3FC, 0x460-0x4FC, 0x580-0x6FC, 0x760-0x7FC, 0x820-0x9FC, 0xA20-0xA3C, 0xA58-0xAFC, 0xF04-0xFFC (577 of 1024 words; likely undecoded addresses returning the ID), identical in two runs | src: codec-brcm-h264-h L3-6 (`h264.apb_id.value`, `h264.rc.offset`); hw: R3-20261119-064308.log, R4-20261119-064818.log, R4-20261119-064849.log |
| +0x100 | MAINCTL | 0 | src: codec-kona-hawaii-rdb-h264 L31; hw: R3-20261119-064308.log (read only) |
| +0x104 | FRAMESIZE | 0 | src: codec-kona-hawaii-rdb-h264 L53-59; hw: R3-20261119-064308.log (read only) |
| +0x108 | DEC_VERSION | **0x00080202**, stable across runs, 0xDEADBEEF with the block down | src: codec-kona-hawaii-rdb-h264 L61; hw: R3-20261119-064308.log, R4-20261119-064818.log, R4-20261119-064849.log |
| +0x110 | STATUS (DEC_STATUS) | 0x3FFC (bits 0xA00 set, as the firmware asserts idle) | src: codec-kona-hawaii-rdb-h264 L71, codec-fw-start-db-elf L52943; hw: R3-20261119-064308.log, R4 scan |
| +0x130 | (unnamed) | 0x1 | hw: R4-20261119-064818.log scan only |
| +0x300-0x30C, +0x400-0x45C, +0x500-0x57C, +0x704-0x71C, +0xCB4-0xDFC | (unnamed, memory-like) | random-looking words whose bits differ slightly between runs: likely uninitialised RAM/buffers | hw: R4-20261119-064818.log vs R4-20261119-064849.log |
| +0x740 | (unnamed) | 0x6DB0 | hw: R4 scan only |
| +0x700-0x708, +0x710-0x7FC | (IXFM/DBLK/MB group, Kona) | **reads have side effects while a decode runs**: a live DMA read of either range stalls the decoder VCE (MBs 3, PC 0xF20..0xF48, ~2.5 ms) and corrupts the frame; reads before or after the decode are harmless | hw: X-R23M5/M8/M9/M10/M11-20261123 (stall, frame differs) vs X-R23M3/M4/M6/M7 and R23-20261123-131620 (other regions, frame byte-identical) |
| +0x814, +0x81C | (unnamed) | 0xFFFF | hw: R4 scan only |
| +0xA10 | (unnamed) | 0x3F | hw: R4 scan only |
| +0xA50 | (unnamed) | 0x6 | hw: R4 scan only |
| +0xC14 | SINT_STRM_STAT | 0x1 (bit 0 SVAL) | src: codec-brcm-vcodec-h L461-465; hw: R4 scan only |
| +0xE04..+0xEF0 | (repeating group, stride 0x20) | +4 = 0x3000000, +0xC = 0x3000000, +0x10 = 0x3FFFFFF, 8 times | hw: R4 scan only |
| +0x400300 | CME_CURY (CME base) | entry 0; wrote 0x12345670 -> read 0x12345670; restored 0 -> 0; down: write lost (0xDEADBEEF); 0 again after a reset cycle | src: codec-kona-hawaii-rdb-h264 L2445 (`h264.cme.base_offset`); hw: R4-20261119-064818.log, R4-20261119-064849.log |
| +0x4003BC | CME_VERSION | **0x0000CE2B**, stable | src: codec-kona-hawaii-rdb-h264 L2827-2831; hw: R3-20261119-064308.log, R4-20261119-064818.log, R4-20261119-064849.log |
| +0x500E80 | GCKENAA (sub-block clock enables A) | entry 0x1FFFFFFF; 0x15555555 and 0x0AAAAAAA read back as written; 0xFFFFFFFF reads 0x1FFFFFFF (bits 31:29 reserved, read 0); restored 0x1FFFFFFF; down: writes lost; 0x1FFFFFFF after a reset cycle | src: codec-kona-hawaii-rdb-h264 L3369-3371 (`h264.gckenaa.offset`, `.valid_mask`); hw: R4-20261119-064818.log, R4-20261119-064849.log |
| +0x600444 | FME_VERSION | **0x0000FE24**, stable | src: codec-kona-hawaii-rdb-h264 L3845-3849; hw: R3-20261119-064308.log, R4-20261119-064818.log, R4-20261119-064849.log |

### Symbol generator ENCSN (R10)

Set up as start.elf does (VPU 0x0EE0ECF4, read with `code/tools/vc4-dis.py`), posting as the Kona
`h264_enc.c` writenbits/entropy_flush. Logs: R10-20261119-100706.log, R10-20261119-100804.log
(identical); experiments X-SG-20261119-081716.log, X-SGL-20261119-100335.log.

| Offset | Name | Observed | Evidence |
|---|---|---|---|
| +0x500E00 | (unnamed in the RDB) | reads the last PUTSYM value written (0x7000, 8, 0x8000) | hw: X-SGL-20261119-100335.log; the firmware writes 0x9000 here before saving SG state (VPU 0x0EC63656) |
| +0x500E04 | (unnamed) | reads the last SYMBOL value written | hw: X-SGL-20261119-100335.log |
| +0x500E08 | ENCSE2BINBUFADDR | write alone does not take (reads 0); after PUTSYM = 0x7000 it reads the written address (1 read); advances by 0x80 per flushed 128-byte block (0x40059000 -> 0x40059100 after two flushes) | src: RDB L3241, start.elf VPU 0x0ED16066 (`h264.encsn.buf_addr.offset`, `h264.encsn.putsym.load_addr`); hw: R10 logs (sg_regs, sg_bits) |
| +0x500E0C | ENCSE2BINBUFSTARTADDR | takes the written address and is restored to 0; the firmware sets bit 0 (reads back as written) | src: RDB L3247, start.elf VPU 0x0EE0ED00; hw: R10 logs |
| +0x500E10 | ENCSE2BINBUFENDADDR | takes the written address, restored to 0 | src: RDB L3253; hw: R10 logs |
| +0x500E14 | ENCSE2BINBUFMARKADDR | takes the written address; **must be non-zero**: with MARK = 0 STATUS keeps BUFF_NOT_READY (0x22) and the 0x7000 load never completes; MARK = END gives STATUS 0x20 | src: RDB L3259, start.elf VPU 0x0EE0ED0E (`h264.encsn.buf_mark.offset`); hw: X-SGL-20261119-100335.log variant B, R10 logs |
| +0x500E20 | ENCSE2BINBUFBITSWRITTEN | 0 after power-on; +8 per PUTSYM 8; 88 after the 11 posted bytes and the flush, 89 after entropy_flush's extra bit | src: RDB L3265; hw: R10 logs |
| +0x500E30 | POSTEDPUTSYM | n = post n bits of SYMBOL; 0x7000 = load BUFADDR; 0x8000 = flush (writes a 128-byte block) | src: Kona h264_enc.c L66-94, start.elf VPU 0x0EE0ECFC (`h264.encsn.putsym.*`); hw: R10 logs |
| +0x500E34 | POSTEDSYMBOL | the bits to post | src: RDB L3289, Kona h264_enc.c L66-80; hw: R10 logs |
| +0x500E44 | ENCSE2BINSTATUS | 0x22 after power-on; 0x20 once MARK is set; only bit 5 (BUFF_ENABLE) takes a write; bit 0 clear on the first read after a flush | src: RDB L3335-3349; hw: X-SG-20261119-081716.log (write test), R10 logs |
| +0x500E4C / 50 / 54 | DBUFFHEADHI / HEADLO / BITSVALID | while bits are pending: HEADLO = pending bits (0x1A5 after 00 00 00 01 A5), BITSVALID = their count (0x28); 0 after a flush | hw: X-SGL-20261119-100335.log |

Memory layout: the bytes land in posting order (posted 00 00 00 01 67 42 ...; word 0 reads
0x01000000 on the little-endian ARM). The ARM's direct read, a read after 100 ms and a 256 KiB
memset, and a DMA copy through the 0x4 alias all agree; words past BITS_WRITTEN/32 stay zero.
Without the 0x7000 load (X-SGL variant D) BUFADDR stays 0 and the flush writes its block at
bus address 0.

### Encoder groups: read-only survey (R9)

Every `*_OFFSET` of the Kona RDB groups CME, MPEG4AXI, ENCICL, ENCSN, VCODEC, ENCRN, ENCSP,
ENCMRS, ENCMX, FME, CMB, ENCFMP and MINIMODE (204 offsets, +0x400300..+0x60109C, extracted at
build time by `code/tools/rdb-enc-regs.py` from codec-kona-hawaii-rdb-h264 L2445-4557) read
once by our VPU script program (`code/src/vpu/r9-codec-script.s`) after the Linux power-on, again
after a power cycle, in two boots: hw R9-20261119-080727.log, R9-20261119-080810.log, compared
by `code/tools/survey-compare.py` in R9-survey-compare-20261119-080810.txt. With the block down
all 204 read 0xDEADBEEF. The VCCNTL..VCCACHESETUP group (+0x4408B0..) was not read.
Names are Kona's; that a name fits the BCM2835 register is shown only where a test says so.

- **Read 0 in all four reads (131 offsets):** every other offset in the list.
- **APB ID 0x68323634 (likely undecoded on read, write-only posting registers):**
  ENCSN_ENCSE2BINPOSTEDFASTPUTSYM +0x500E2C, POSTEDPUTSYM +0x500E30, POSTEDSYMBOL +0x500E34,
  POSTEDDORESID +0x500E38, POSTEDTOPCTX +0x500E3C. ENCSN_ENCSE2BINTOPCTXFIFO +0x500E40 reads 0.
- **Same non-zero value in every read (both boots):**

| Offset | RDB name | Value |
|---|---|---|
| +0x400318 | CME_PITCH | 0x80 |
| +0x400324 | CME_BIAS | 0x101 |
| +0x40033C | CME_AUTOLIMIT | 0x100 |
| +0x4003BC | CME_VERSION | 0xCE2B |
| +0x500E44 | ENCSN_ENCSE2BINSTATUS | 0x22 |
| +0x500E80 | VCODEC_GCKENAA | 0x1FFFFFFF |
| +0x500E84 | VCODEC_GCKENAB | 0xFFF |
| +0x504000 | ENCSP_ENCSPSTART | 0x13 |
| +0x504004 | ENCSP_ENCSPMBADDR | 0x80000 |
| +0x508004 | ENCMX_ENCMBMUXMBMODE | 0x100 |
| +0x600424 | FME_SEARCHSIZE | 0x7777 |
| +0x600428 | FME_STATUS | 0xA0000003 |
| +0x600440 | FME_AUTOAUX | 0xFE24 (same as FME_VERSION) |
| +0x600444 | FME_VERSION | 0xFE24 |
| +0x60044C..+0x60045C | FME_CURBASE, FME_REFBASE0..3 | 0x1000 each |
| +0x600460 | FME_CURBASE_UV | 0x30010000 |
| +0x600468 | CMB_SETTINGS | 0x10 |
| +0x60046C | FME_AUTOROWADDR | 0xFE24 (same as FME_VERSION) |
| +0x600564 | ENCFMP_ENCFMEMVPCOST | 0x66FE0000 |
| +0x601008 | MINIMODE_MODEMASK | 0xF |
| +0x60102C | MINIMODE_MODE | 0x80000000 |
| +0x601040 / +0x601044 | MINIMODE_CAVLCX0 / CAVLCY0 | 0x12000000 |
| +0x601080 / +0x601084 | MINIMODE_CABACX0 / CABACY0 | 0x4A000000 |

- **Same within a boot (across the in-program power cycle) but different between boots, by a
  few bits (memory-like, as R4's ranges):** CME_RESULTS_0..15 (+0x400340..+0x40037C; _1 and _12
  happened to match), CME_YXRESULTS_0..15 (+0x4003C0..+0x4003FC, some matched), and
  FME_VECTORS_16X16/16X8/8X16/8X8/8X4/4X8/4X4 (+0x600800..+0x6008A0), which all read one word
  (0xFEC90080 in one boot, 0x00D90084 in the other). Don't use them in "stable" checks.

R9 also drove these through the script program (R9-20261119-080727.log, -080810.log):
DEC_VERSION read 0x80202; CME_CURY took 0x12345670, a read-modify-write of bits 31:16 to
0xABCD gave 0xABCD5670, and 0 was restored; STATUS (+0x110) read 0x3FFC, so a poll for
0xA00 ended on its first read, and a poll for bit 0 ran to its 1000-read limit. All of them read
0xDEADBEEF with the block down, and the CME_CURY write did not stick.

### VCE control (offsets from the VCE base 0x7F100000; read only so far)

Read through the VPU ld stub after the Linux power-on, twice per run, in two runs
(R5-20261119-065448.log, R5-20261119-065515.log): every value below is the same on both reads
and in both runs, and every word reads 0xDEADBEEF with the block down (H264RSTN clear, clock
off, bridges stopped). Names from plat-brcm-hardware-vc4-h L566-594 and codec-pimu-vce-ctrl-md
L6-33 (facts `h264.vce.*`). Nothing has been written to the VCE yet.

| Offset | Name | Observed | Evidence |
|---|---|---|---|
| +0x40000 | VCE_STATUS | **0x001200FF**: RUNNING (bit 24) = 0, reason (20:16) = 0x12 (RESET in the header's codes), INTERRUPT (31) = 0, low byte 0xFF | src: hardware_vc4.h L566-582 (`h264.vce.status.*`); hw: R5 logs |
| +0x40004 | VCE_VERSION | **0x0F000010** | src: hardware_vc4.h L583 (`h264.vce.version.offset`); hw: R5 logs |
| +0x40008 / +0x4000C / +0x40010 / +0x40014 | PC_PF0 / PC_IF0 / PC_RD0 / PC_EX0 | 0 / **0x3FFC** / 0 / 0 | src: hardware_vc4.h L584-587 (`h264.vce.pc_pf0.offset`); hw: R5 logs |
| +0x40018, +0x4001C, +0x4002C | (no name in sources) | 0x68323634, the APB ID that undecoded codec addresses return (R4): probably no register | hw: R5 logs |
| +0x40020 | VCE_CONTROL (RUN) | 0 | src: hardware_vc4.h L588 (`h264.vce.control.offset`); hw: R5 logs |
| +0x40024 | SEMA_CLEAR / INTCLR | 0 | src: hardware_vc4.h L593, pimu L31 (`h264.vce.reg24.offset`); hw: R5 logs |
| +0x40028 | SEMA_SET / ENDCODE_ENABLE | 0 | src: hardware_vc4.h L594, pimu L32 (`h264.vce.reg28.offset`); hw: R5 logs |
| +0x40030 | VCE_BAD_ADDR | 0 | src: hardware_vc4.h L592 (`h264.vce.bad_addr.offset`); hw: R5 logs |
| +0x40034 | (no name) | 0 (note only) | hw: R5 logs |
| +0x40038..+0x4005C | (no name) | 0x68323634 (APB ID, undecoded) | hw: R5 logs |
| +0x0 (data memory) | VCE data word 0 | changes between runs (0xCE684A7A, 0xCE284A58): memory | hw: R5 logs |

### From sources only (not yet touched on the hardware)

| Offset | Name | Evidence (fact) |
|---|---|---|
| +0x100 bits | MAINCTL.RST bit 0, PROFILE 6:4, STANDARD 9:7 | codec-kona-hawaii-rdb-h264 L46-51 (`h264.mainctl.*`) |
| +0xC00 | SINT group base | codec-brcm-vcodec-h L461 (`h264.sint.base_offset`) |
| +0xC10 | SINT_STRM_POS | codec-brcm-vcodec-h L458 |
| +0xC14 bits | SINT_STRM_STAT: SVAL 0, SERR 8, DERR 9, RST 16, FLUSHCTX 17, FLUSHINPUT 18 | codec-brcm-vcodec-h L468-470; codec-kona-hawaii-rdb-h264 L1011-1044 |
| +0xC20 | SINT_GET_SYMB | codec-brcm-vcodec-h L461-467 |
| +0xC28 | SINT_DO_RESID | codec-brcm-vcodec-h L461-471 |
| +0xC2C | SINT_XNZERO | codec-brcm-vcodec-h L618 |
| +0xC80 | SINT_CTL | codec-brcm-vcodec-h L461-495 |
| +0xC8C | SINT_QP | codec-brcm-vcodec-h L461-497 |
| +0xE0C | RVC_BASE | codec-brcm-vcodec-h L596 |
| +0x1000 | MCODEIN_CONTROL | codec-kona-hawaii-rdb-h264 L1819-1843 |
| +0x1008 | MCODEIN_STATUS | codec-kona-hawaii-rdb-h264 L1855-1873 |
| +0x2710 | CABAC cmd buffer address | codec-kona-hawaii-rdb-h264 L2293 |
| +0x2714 | CABAC cmd buffer count (doorbell) | codec-kona-hawaii-rdb-h264 L2299-2303 |
| +0x272C | CABAC_CTL (RESET bit 0, BUSY bit 10, INT bit 11) | codec-kona-hawaii-rdb-h264 L2311-2339 |
| +0x400334 | CME_AUTOCTRL | codec-kona-hawaii-rdb-h264 L2597-2617 |
| +0x400338 | CME_AUTOSTATUS | codec-kona-hawaii-rdb-h264 L2619-2623 |
| +0x4408B0 | VCCNTL | codec-kona-hawaii-rdb-h264 L2961-2967 |
| +0x4408B4 / B8 | VCSIGNAL0 / VCINTMASK0 | plat-brcm-hardware-vc4-h L548-549 |
| +0x4408BC / C0 | VCSIGNAL1 / VCINTMASK1 | plat-brcm-hardware-vc4-h L550-551 |
| +0x4408CC | VCCACHECTL | codec-kona-hawaii-rdb-h264 L3095-3101 |
| +0x500E84 | GCKENAB (valid 0xFFE) | codec-kona-hawaii-rdb-h264 L3417-3430 |
| +0x500E80 bits | GCKENAA: CME 3, CABAC 4, DBLK 7, RVC 9, OL 11, STR 25:18, MCIN 28 | codec-kona-hawaii-rdb-h264 L3372-3408 |
| +0x504000 | ENCSPSTART | codec-kona-hawaii-rdb-h264 L3457-3465 |
| +0x140004 | VCE_VERSION | plat-brcm-hardware-vc4-h L583 |
| +0x140020 | VCE_CONTROL | plat-brcm-hardware-vc4-h L588-591 |
| +0x140030 | VCE_BAD_ADDR | plat-brcm-hardware-vc4-h L592 |

Interrupts: CODEC0/1/2 are VPU interrupts 68/69/70 (plat-brcm-hardware-vc4-h L274-284).

### What the firmware encoder leaves in the registers (R11, reference only)

Read with ARM system-DMA control-block chains while `ril.video_encode` encoded one 64x64
baseline IDR frame. Evidence: `ladder/results/R11-20261119-111721.log` and
`R11-20261119-111819.log` (the same CHANGED lines in both), program
`code/tests/r11-fw-ref-encode.c`. Earlier attempt logs (R11-...-110103/110202) compared gated
reads with live ones and are not used for this table.

- **Gated reads.** Between frames, with the component created and enabled, the firmware leaves
  +0x500E80 GCKENAA at 0x11 and +0x500E84 GCKENAB at 0x1, and 266 of the 268 snapshot words read
  the ID word 0x68323634. This differs from the block powered down (0xDEADBEEF, R3/R7). The
  values are hidden, not lost: a DMA chain that writes GCKENAA/B = 0x1FFFFFFF / 0xFFF (the R9
  power-on values), reads, and writes the saved 0x11 / 0x1 back ("ungated snapshot") reads real
  values in 263 of 268 words (the 5 ENCSN POSTED* words read the ID word as in R9). The
  read-back after the restore gives 0x11 / 0x1 every time, and the streams stay bit-identical to
  encodes with no DMA at all (crc32 0x1F0B4633 / 0x7B2CB4E4, X-R11S6; check R11.undisturbed).
- **Changed by the encode** (ungated snapshot right after the buffer returned vs ungated
  snapshot with the component enabled and no frame sent; two pre-encode snapshots 100 ms apart
  differ in 0 words), 25 registers:

| Offset | Kona RDB name | Before | After encode A (R12 frame) |
|---|---|---|---|
| +0x104 | FRAMESIZE | 0 | 0x400040 |
| +0x110 | STATUS | 0x3FFC | 0x33FC |
| +0x500100 | (ENCICL group) | 0 | 0xC0400040 |
| +0x500E08 | ENCSE2BINBUFADDR | 0x48240200 | 0x48240400 |
| +0x500E14 | ENCSE2BINBUFMARKADDR | 0x48240000 | 0x48240100 |
| +0x500E20 | ENCSE2BINBUFBITSWRITTEN | 0xBF | 0x952 |
| +0x500E40 | ENCSE2BINTOPCTXFIFO | 0 | 0x9820 |
| +0x503000 / +0x503004 | (ENCRN group) | 0 / 0 | 0x3 / 0x1 |
| +0x504004 | ENCSPMBADDR | 0x80000 | 0x180003 |
| +0x504064..+0x504070 | (ENCSP group) | 0 | 0xA4A, 0xFE, 0xD34, 0x1F92 |
| +0x508000 / 04 / 08 | (ENCMX group) | 0 / 0x100 / 0 | 0x4A / 0x101 / 0x4703 |
| +0x60041C / +0x600420 | (FME group) | 0 / 0 | 0xFF / 0x400040 |
| +0x600424 | FME_SEARCHSIZE | 0x7777 | 0xFFFF |
| +0x600448 | (FME) | 0 | 0xB002C1 |
| +0x60044C | FME_CURBASE | 0x1000 | 0xCEBF0000 (luma input) |
| +0x600460 | FME_CURBASE_UV | 0x30010000 | 0xCEBF3000 (CbCr input) |
| +0x600464 / +0x600468 | (FME) / CMB_SETTINGS | 0 / 0x10 | 0x303 / 0x15 |

  The signature-frame encode B changes the same set plus +0x504074 and +0x5040C0, with
  different bit counts and ENCSP values (DIFF lines in the logs). Its pre-encode values equal
  encode A's pre-encode values, so the encoder's registers go back to the same state between
  component instances. The ungated words also show what the firmware's live values look like
  mid-encode (A-live-last differs from the final state in 71 words); the SNAP lines list all.
- +0x500E80 GCKENAA: 0x11 between frames, 0x0C04DDD1 during the encode (last live chain).
- **Input layout** (signature frame, every 16-byte run names its plane and position): +0x60044C =
  0xCEBF0000 holds the frame's luma and +0x600460 = 0xCEBF3000 (= +0x60044C + 0x3000) its
  interleaved CbCr (Cb first), both with a 128-byte row step and row 1 at copy +64. The firmware
  feeds the codec its own NV12-style copy of the I420 input. Control: none of 494 SDRAM-range
  values in B's gated and ungated pre-encode snapshots points at the frame.
- +0x504004 reads the constant 0x80000 before every encode. In one run that matched our own Cb
  plane at ARM 0x80000 by coincidence. R11 doesn't count values inside its own frame buffers.
- **VCE** (+0x100000) during the encode: VERSION 0x0F000010, RUNNING (bit 24) seen in 2-3 of 48
  samples, stop-reason mask 0x70001 (codes 0x00, 0x10, 0x11, 0x12). PCs other than the reset
  values lie between 0x4 and 0xEE8 (PC_PF0..EX0, both runs), inside the part that matches start.elf. The full
  16 KiB of program memory (+0x10000) copied in encode A's ungated post snapshot (no ID words, no
  fill left): KiB blocks 0..5 (+0x0000..+0x17FF) have the CRC32s of start.elf file offsets
  0x243BC, 0x247BC, ..., 0x257BC (contiguous, as-is), identical in R11-111551, -111721 and
  -111819. Blocks 6..15 are found nowhere in start.elf and differ between boots (uninitialised
  memory). Whether the loaded image runs on past +0x1800 inside block 6 is not resolved at 1 KiB
  granularity. Live 512-byte chunks captured in throwaway encodes with the VCE stopped (24-25 of
  32 per run) equal the ungated copy in every captured chunk. Reading program memory while the
  VCE runs changes the encoder's output (X-R11S4).

### Our intra encoder (R12): what the registers do when we drive them

Program `code/tests/r12-encode-intra.c` with the driver `code/src/h264-enc.c` (our VPU script
program does every codec access; the ARM DMA-loads VCE program A / data A from the firmware
image's RAM copy after their CRC32 matched `code/vce/enc-a-*.bin`). Logs:
`ladder/results/R12-20261119-122731.log` (rung run), `X-R12VAR-20261119-122354.log` (variants),
`X-R12W80/W96/W112/W128-*.log` (widths), `X-R12CAP1-20261119-115757.log` and
`X-R12CAP2-20261119-120012.log` / `-120120` / `-120516` (firmware reference, reads only).

| Offset | Name | What we write / see | Evidence |
|---|---|---|---|
| +0x500E84 / +0x500E80 | GCKENAB / GCKENAA | 0xB7B then 0x0C04DDD1 (firmware encoder masks); read back as written; CME (bit 3) stays gated, CME reads the ID word | vcfw.enc.gcke_masks; R12-20261119-122731.log |
| +0x500E0C/10/08/14, +0x500E30 | ENCSN START/END/ADDR/MARK, PUTSYM | open as R10 (MARK = END), 0x7000 load, headers as SYMBOL/PUTSYM <= 16 bits; program A stalls at ~1060-1250 bits until MARK is written 0 (the firmware's stall callback), then finishes | vcfw.enc.vce_a.stall_callback; R12 logs (stall lines) |
| +0x4408B0/C4/D8, +0x40804, +0x500100/104, +0x104, +0x100, +0x601034, +0x60041C, +0x600470/474, +0x504010 | frame reset | values of vcfw.enc.frame_reset; +0x504010 = 0xE88 (the firmware's value, X-R12CAP2 U-FW) | X-R12CAP2-20261119-120012.log |
| +0x40900, +0x40C00/04, +0x60044C, +0x600460, +0x600448 | picture bases (index 0 only) | stripe (0xB0 << 16) \| (0xB0 << 2) \| 1, luma, CbCr = luma + 0x3000 (0x4 alias). The +0x40C00 table reads 0 afterwards in the firmware's run too. The codec writes its reconstruction over this picture in place (rows of MBs it encoded change; rows encoded from wrong input became 0) | R12-20261119-121632.log, -122731.log; X-R12CAP2-20261119-120516.log |
| +0x600420 | FME_IMGSIZE | (hMB << 20) + wMB, later (hMB << 20) \| (wMB << 4) = 0x400040 | vcfw.enc.fme_frame_regs |
| +0x600464 | CMB_CTL | (MBs - 1) << 16 \| y << 8 \| x, written after +0x600420; ends at the last MB position (0x303). Written before +0x600420 the walk did not wrap (end 0xF) | h264.cmb.ctl.offset notes; R12-20261119-121811 vs X-R12VAR variant 3 |
| +0x600468 | CMB_SETTINGS | 5 written, reads 0x15 after the run (as the firmware) | R12 logs |
| +0x6010C0, +0x8064, +0x80C0, +0x724 | slice set-up | 0x10000, pulse bit 0, 0 then 0x100, 0 (values the firmware left, X-R12CAP2 U-FW) | vcfw.enc.slice_setup |
| +0x600424, +0x104 | pre-VCE | 0xFFFF; 0xC0400040 (reads 0x400040) | vcfw.enc.pre_vce_intra; FRAMESIZE SUPPORTS in R12 |
| VCE +0x20000.. | VCE r0..r15 | 0, 0, 0x100, QP, qscale(QP), wMB*rows, wMB, 0, 0x10000, 0x200000, our {3, ptr} area, 0... | vcfw.enc.vce_a.regs notes |
| VCE +0x40020/08/24 | CONTROL, PC_PF0, +0x24 | 0, 0xC, 0xFF, CONTROL = 1; poll STATUS until RUNNING and reason clear: 0x80000001 at the end | vcfw.vce.start_sequence |
| +0x4408E0/E4/C4 | VCCACHE drain | all idle on the first read after the run | vcfw.enc.post_vce_drain |

Result at QP 10: for 64x64 the stream after our header is bit-identical to the firmware's own
encode of the same frame (2132 bits), including the firmware's defect: the last MB fails to
decode in ffmpeg ("Invalid level prefix"). 64 and 80 pixels wide fail this way; 96, 112 and 128
wide decode with `ffmpeg -xerror` at Y 70-71 dB, chroma lossless (q.h264.enc_narrow_width).

### Our decoder, P slices (R27): what makes inter prediction read the reference

Program `code/tests/r27-decode-ip.c` with the sequence `code/tests/r27-dec-seq.h` (R24's I sequence
plus the P launch values from R26). Logs: `ladder/results/R27-20261123-171332.log` (+ `-laptop.txt`),
`X-R27VAR-20261123-170508.log`, attempt 1's `R27-20261123-163726`..`-164918`.

| Offset | Name | What we write / see | Evidence |
|---|---|---|---|
| +0xC64 | SINT_VEC_REFPIC (bit 0 RAMSEL, 1 USERREV, 2 HWIMPIWT) | per P slice: bit 0 set, map written, bit 0 cleared, map written again (the firmware's order) | codec-kona-hawaii-rdb-h264 L1465-1473; VPU 0x0ED11E66-0x0ED11EAA; `h264.sint.vec_refpic.offset` |
| +0xCC0..+0xCFC | SINT_OPIC_MEM (vcodec.h REG_VEC_OUTPIC_MAP): 64 one-byte OUTPIC entries, 4 per word | 8 words 0, then 8 words 0xFFFFFFFF (what the firmware leaves after every P frame, R26 p0.after-f1..f5). Without it every P MB predicts from stale data (frame 1 noise, the same for every picture table, R27 attempt 1); with it frame 1 is byte-identical to ffmpeg and only table entry 0 works as the reference | codec-kona-hawaii-rdb-h264 L1757-1769; codec-brcm-vcodec-h L671; R27-20261123-171332.log ref_slot configs 0..17 |
| +0x40C00/04 (entry 0) | DECSD picture base, reference | A's luma / CbCr: frame 1 reads its reference through entry 0 (map value 0); A in any of entries 1..15 alone, or none, leaves frame 1 wrong in every byte | R27-20261123-171332.log |
| +0x40C80/84 (entry 16) | DECSD picture base, output | B: the decoded picture is written there (DBLK_OUT +0x724 = 16) | R27-20261123-164138, -171332 (config 18) |
| +0x40900 | DECSD stripe word, group 0 | (0xB0 << 16) \| (0xB0 << 2) \| 1; writing 0 changed nothing at 128 px width (one 128-byte column, so the stripe height never enters an address): untested | R27-20261123-171332.log configs 19, 20 |
| +0x4408CC | VCCACHECTL TOPBITS | 0x40000000 (ours) and 0xC0000000 (firmware) gave the same frame 1 | X-R27VAR-20261123-170508.log |
| +0x500E80 / +0x500E84 | GCKENAA / GCKENAB | 0x0C1CDDF1 / 1 (R21) and 0x1FFFFFFF / 0xFFF gave the same frame 1 | X-R27VAR-20261123-170508.log |
| +0x4408D0 / +0x4408D4 | VCCACHEHIT / VCCACHEMISS | after frame 1: 0x3EA / 0x1B0, equal to the firmware's frame 1 (R26); counting on across frames in one power-up | R27-20261123-171332.log |
