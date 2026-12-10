# R20: start.elf (17 Nov 2017) H.264 decoder register-write trace, one single-slice IDR

This comes from static analysis only. Codec offsets are relative to 0x7F000000. "ctx" is the decoder context. gp is 0x0EE80F80.
Method: I tracked every literal 0x7Fxxxxxx base held in a register through dis.txt and listed every store made through it.
Stores whose address is computed (indexed slot tables, the VCE driver's own base) are not tracked. Those are the facts already known: 0x0EDFE2C0 and the VCE launch.
Tags: [C] = confirmed by the code and matches the observed post-decode value. [U] = uncertain.

## 0. Stage drivers (where the writes live)
- H.264 op table at 0x0EE72124: 0x0ED0DD28, -, -, 0x0ED0DE06, 0x0ED0DEE6, **0x0ED0E974 (picture start)**, 0x0ED0DCBC, 0x0ED0DC56, 0x0ED0DD16, ...
- MCI ("vd3_input_mci_submit_start", string at 0x0EDFCE3C) vtable at 0x0EEAFFB8: init 0x0EDFC640, ..., **submit 0x0EDFCC60**, stop/flush 0x0EDFC8D0, ...
- Frame-level slice loop: 0x0ED17C6C. Per-slice decode: 0x0ED11AF0. VCE builder and launch: 0x0ED0EF3C. Post-VCE: 0x0ED0EEC8.
  Optional VPU back-end row loop: 0x0ED0EBAE. Frame completion: 0x0EDFD86C.

## 1. Stream input: MCI DMA, MCODEIN +0x1000.. (0x0EDFCC60, the MCI submit)
The MCI copies the caller's input bytes into the 1 MiB ring buffer.
- Writes 0x0EDFCCFA..0x0EDFCD22: +0x1028,+0x102C,+0x1030,+0x1034,+0x1038,+0x103C,+0x1040 = seven words from mci-struct[16..40].
  [U] The observed values (4, 0x80, 0xD70, 0xD60, 0, 0, 0) may be updated by hardware, for example start-code or NAL positions.
- 0x0EDFCD26: +0x100C = arg r3 (r9).
- 0x0EDFCD68: **+0x101C = ring bus base** (0x0ED65942 resolves the handle to a bus address; observed 0x4EA4FA00) [C].
- 0x0EDFCD6E: **+0x1020 = ring size** (0x100000) [C].
- 0x0EDFCD84: **+0x1024 = (size & ~0xFFF) - 0x1000** (0xFF000) [C].
- 0x0EDFCDDA: +0x1000 = cfg word (struct+60). It is ANDed with 0xFF00FFFF when stack arg 5 is set. Observed 0x3FF014A.
- 0x0EDFCDE4: +0x1004 = ctx word | 1<<12, with bit0 cleared or set by mode. Observed 0xB4.
- 0x0EDFCDE8: **+0x1014 = source bus address** (arg r1; observed 0xCEBB77C0, the ARM input buffer).
- 0x0EDFCE04: **+0x1018 = length** (arg r2). This is written last and is the "go".
- IRQ/ack routine 0x0EDFC620: +0x1008 = 8.
- Stop routine 0x0EDFC8D0: polls (+0x1008 & 0xEF) == 0, toggles +0x1000 bit4 (set, poll again, clear), then waits for VCCACHE idle (0x0EDFC1DE).

## 2. Header parse bit reader: DEC +0xCC00 (0x0EDFEFC6, called from 0x0EDFA422)
- 0x0EDFEC12: +0xCC14 = 1<<16, then poll +0xCC14 bit16 until clear (reset).
- 0x0EDFEFDE: +0xCC08 = ring start. 0x0EDFEFE6: +0xCC0C = ring end (start+size-1). 0x0EDFEFEE: **+0xCC00 = read pointer** (observed ring+0x400). 0x0EDFEFF6: +0xCC04 = bit offset.
- Reading: peek = ld +0xCC1C >> (32-n). Skip n bits = st n to +0xCC20 (chunks of 32), then read +0xCC20 back.
  Commands 0x1000 and 0x1100 to +0xCC20 (0x0EDFF072, 0x0EDFF062) are probably ue(v)/se(v) [U]. +0xCC10 = bit position.
  All the +0xCC20 stores in 0x0ED19xxx..0x0ED1Bxxx are SPS/PPS/slice-header parsing.
- The SINT reader at +0xC00 works the same way: reset 0x0EDFC21E writes +0xC14 = 0x10300 and polls bit16 clear. Init is 0x0EDFEC48: reset x2, **+0xC08 = start, +0xC0C = end**, reset, **+0xC00 = current pointer**, +0xC04 = bit offset.
  Accessors: 0x0EDFECCC (peek +0xC1C), 0x0EDFECDC (skip via +0xC20), 0x0EDFECEA (0x1100), 0x0EDFECFA (0x1000).

## 3. Sequence/picture-size activation (0x0ED1D086 function, writes at 0x0ED1D128..)
- 0x0ED1D142: **+0x104 = (heightMBs<<20) | (widthMBs<<4)** (ctx+3376 and ctx+3372 halfwords; 4,8 gives 0x400080) [C].
- 0x0ED1D164: +0x100 = (v&0x1F)<<16, plus bit31 | ((prev&0x1F)<<24) if the value changed [U: semantics].
- 0x0ED1D166: **+0xC64 = 6** [C].
- If pps flag bit6 is set (scaling matrices): 0x0ED1D180 copies 0x60 bytes to +0x400..+0x45F and 0x0ED1D192 copies 0x80 bytes to +0x500..+0x57F. 0x0EDFEA40 is a word copy.
- Then a VCE-driver call, vtable +20 with r1=1.
- Also once at open: 0x0ED1D1EC allocates the **"h264_top_context" buffer, 0x36B0 bytes (14000), 64-byte aligned, flags 0x2C**, handle in gp+5316. Its bus address goes to +0xC90 (section 7).

## 4. Per-frame reset and slot (0x0EDFE6EC -> 0x0EDFE67C, then 0x0EDFE2C0) - known facts
- 0x0EDFE68A..: VCCACHE +0x4408B0=0, +0x4408C4=0x700, +0x4408CC=0xC0000000, +0x4408D8=18.
- 0x0EDFE6A4: +0x40804 |= 1<<28.
- 0x0EDFE6B0: +0x100 = ctx[64], then 0x0EDFE6BA: |= 1.
- 0x0EDFE6D6: **+0xC80 = 0x2000** (0x80002000 if ctx[64]==0x80).
- +0xC30=0, +0xC94=0, +0xC14=0x100, +0xC74=0, +0xC64=0.
- 0x0EDFE74C: slot setup 0x0EDFE2C0 (ctx[374]+16).

## 5. Picture start op 0x0ED0E974
- 0x0ED0E9DE: poll (+0x110 & 0xFFC) == 0xFFC (back end idle), up to 500000 tries; on timeout it asserts.
- Calls ctx[5476].
- 0x0ED0EA52: **+0x104 = (height_px&0xFFF)<<16 | (width_px&0xFFF)** (ctx[148], ctx[144]; same 0x400080).
- 0x0ED0EA56: +0x72C=0. 0x0ED0EA58: **+0x724=16**. 0x0ED0EA5A: +0x730=0. 0x0ED0EA5C: **+0xC80=0**.
- 0x0ED0EA60/64/68: **+0xC24 = 0, then 0x1000, then 0x2000**.
- Another op (0x0ED0E94A, reached from 0x0ED0DD60): +0x100 = 0x201, poll +0x100 bit0 clear.

## 6. Frame start 0x0ED0D100 (called from ops 0x0ED0DC8A/DCE4/DD20)
- Computes widthMBs/heightMBs into ctx+3456/3460. Picks the current slot at 0x0ED0D18A and calls 0x0EDFE2C0 (n) at 0x0ED0D1D6/0x0ED0D1F4.
- 0x0ED0D222: SINT init (section 2) with start = ring bus base (handle nal[20]), end = base + nal[24] (ring size) - 1, current = base + nal[12] (byte offset of the NAL), bit offset = nal[16].
- 0x0ED0D234/0x0ED0D246: skip nal[80] bits through +0xC20. Then the header parse 0x0EDFAB48 runs and the op is dispatched.

## 7. Slice decode, frame loop 0x0ED17C6C -> 0x0ED11AF0 per slice
- 0x0ED17C7C: +0xC14 = 0x10300, poll bit16 clear.
- If ctx[18812] != 0 it takes the **VPU software slice path** 0x0EC523B4 -> 0x0EC52854 (large; writes +0xC00/+0xC58/+0xCB4/+0xC98/+0xC90 itself) [U: when this path is chosen].
  Otherwise it loops 0x0ED11AF0 per slice.
- In 0x0ED11AF0:
  - 0x0ED11D7A or 0x0ED11D9E: SINT re-init to the slice data.
    - When flags bit4 is set: start = base, end = base+size-1, current = base + ((off + (bitpos>>5)*4) mod size), then skip bitpos&31 through +0xC20 (0x0ED11D84).
    - Otherwise: current = base + slice[32], bit = slice[36], then poll **+0xC14 bit0 set** (0x0ED11DAA).
  - 0x0ED11E3C: 0x0EC5282C polls (+0x110&0xFFC)==0xFFC.
  - 0x0ED11E48: **+0x724 = 16**. 0x0ED11E5E: **+0x730 = ((a<<1)&0xFF)<<8 | ((b<<1)&0xFF)**. a and b are the return values of 0x0EC5282C and are also saved to slice+68/69 [U: likely QP-related].
  - If flags bit2 is clear (scaling lists): +0xC64 |= 1 (0x0ED11E88), copy 0x40 bytes to +0xCC0, +0xC64 &= ~1 (0x0ED11EA4), copy 0x40 bytes to +0xCC0 again.
    - R27 correction: these are not scaling lists. +0xC64 is SINT_VEC_REFPIC (bit 0 RAMSEL) and +0xCC0..+0xCFC is SINT_OPIC_MEM, the reference-picture (OUTPIC) map (Kona RDB L1465, L1757; vcodec.h REG_VEC_OUTPIC_MAP). Only P slices write it. Without it the P MBs predict from stale data; with it frame 1 decodes byte-exact (R27-20261123-171332).
  - If (flags & 0x300000) == 0x300000 (first slice only, ctx+18837 latch): copy 0x100 bytes from table 0x0EE72310 to **+0x3000**, then 0x80 bytes from ctx[5892]+base to +0x3100.
    The value r7 = (x<<16) | 0x5512.
  - If (flags & 0x300000) == 0x100000: copy 0x200 bytes from slice+slice[176] to +0x3000. r7 = (f[12]&7)<<8 | (f[16]&7)<<12 | 1. [U: CABAC/CAVLC table load]
  - 0x0ED11F5E: **+0x340 = r7**.
  - Then the VCE builder.

## 8. VCE entropy stage: builder 0x0ED0EF3C
It fills parameter blocks gp+0x4626B8, gp+0x4626F8, gp+0x462738 and gp+0x462740 (the in-patches).
- 0x0ED0F02C: +0xC8C = first-MB / row count (ctx+18776 <<3, else saved) [U].
- 0x0ED0F0A2: **+0xC14 = 0x300**.
- 0x0ED0F196: **+0xC90 = bus address of h264_top_context** (cached in gp+5308, released by 0x0EDCF156) [C, observed 0x4EA441C0].
- 0x0ED0F1BC: +0xCB0 = (mby<<8 | mbx) | (field ? ((W-1)*2+1)<<16 | 1<<24 : (W-1)<<16).
- 0x0ED0F2A4: **+0xC80 = sliceflags(&~0xF, bit6 on some modes) | 1<<13**.
- 0x0ED0F2AC: poll **+0xC14 bit11 clear** (<=100000 tries).
- VCE: reg1 = 0x7F000000 (0x0ED0F2F2), reg2 = flags r10 (0x0ED0F302), run descriptor 0x0EC33780, flags 0xC0000007, callback 0x0EDFE93A (0x0ED0F308..0x0ED0F326).
- The VCE program itself has codec base 0x7F000000. I conclude it does the MB-row command issue: VCE r8=0x554 equals the VPU loop's +0x110 mask.
  The final +0xC40=0x210, +0xC48/4C/58, +0xC60, +0xC98=+0xCB4=0x1150000, +0xCBC=0xE, +0xC94 and +0x124/+0x128 have no matching VPU store, so I attribute them to the VCE [U].
- 0x0ED0EEC8 (post-run): **+0xC14 = 1<<17, poll +0xC14 bit11 clear**. Copies gp+0x462740 fields back to ctx. If !(ctx[160]&1) it releases top_context.

## 9. Back end
- If ctx[160]&1 is set, the VPU drives the back end itself: 0x0ED166AE waits for the VCE, then calls 0x0ED0EBAE(ctx, heightMBs). ctx[160] comes from config byte (r7+4093) at 0x0ED10C54.
- Each row in 0x0ED0EBAE:
  - **+0xC14 = 1<<17**, poll bit11 clear.
  - **+0xC14 = 0x300**. **+0xC90 = top_ctx**. **+0xCB0 = (y<<8|x) | W-field**. **+0xC80 = flags|1<<13**. Poll +0xC14 bit11 clear.
  - Then per row: +0xC80 = mode bits.
  - Intra-only branch (bit0): +0x700 = r17 | 1<<30, +0x710 = 0, **+0xCA4 = 0x2222**, +0xC30 = 0 or 7, +0xC48 = 0 or 0xFFFFFFFF (x2), **+0xC40 = 0 or 16**, +0x738 = +0x73C = 0.
    Then +0x324 = 1 and +0x320 = 0x10102, or +0x324 = 0 and +0x320 = 0x20104/0x20106.
  - Alternative branch: +0x700 = r17|0xC0000000, +0x70C = 0x80808080 x96, +0xCA4, +0xC30, +0xC48, +0xC40, +0x738/+0x73C, +0x300 = 0x200.
  - Common: +0x720 = 0/16, +0x72C = +0x734 = 0, **+0xC94 = per-row MB-info pointer** (struct+4, advanced by struct+12 per row; base = ctx[18772] + ((y*W)+x)*2*0x50).
    **+0xC98 = 0x2222 / 0x2002222 (|1<<24 field)**. **+0x740 = (y<<8)|f**.
  - Poll **(+0x110 & 0x554) == 0x554** (0x0ED0EE98) between rows.
  - Writes at 0x0ED0ED28..0x0ED0EE2C.
- No register names the slot n in the back end. The slot is selected only through DECSD +0x40900/+0x40C00 (0x0EDFE2C0) and VCCACHE +0x4408CC.
  The VPU paths contain no per-slot store.
- The 0x0ED0D28E/0x0ED0D478 per-MB path (+0x700 bit31, +0xC28 0x2800, poll +0xC14 bit1 clear, +0x740) is a VPU single-MB decode, probably I_PCM or concealment. It is not the normal path [U].

## 10. Completion 0x0EDFD86C
- Driver callback +40.
- 0x0EDFE94C polls +0x110:
  - If +0x110 & 0x3F0000 (error), it logs, sets +0x100 bit0 and polls until it clears.
  - Otherwise it waits for **(+0x110 & 0xA00) == 0xA00**, up to 200 iterations of 0x0EDFC1DE(1).
  - 0x0EDFC1DE reports VCCACHE busy if +0x4408E0 or +0x4408E4 & 0xC0C0C0C0 is non-zero, else if +0x4408C4 >>19 &0x7F is non-zero or bit13 is clear.
- 0x0EDFD890: **+0x4408CC |= 1**. 0x0EDFD892: **+0xC14 = 1<<17**, poll bit11 clear.
- Hands off the output picture (slot ctx[374]+16).
- 0x0EDFD8FC: **+0x100 = ctx[64] | 1**, poll bit0 clear.

## 11. CABAC service block +0x2700 / +0xBBC..: not the H.264 VCE path
0x0EC8D460 is "cabac_setup" (the string "cabac_setup p=%d" is at 0x0EC8D44C; this is the standalone cabac_decode service at 0x0EC8xxxx). Its writes:
- **+0xBBC = 0x1CB** [C], **+0xBD0 = s[20]** (0x4F348500), **+0xBD4 = s[24]** (0x4F328000), **+0x2710 = s[28]** (0x4F348000), +0x2700 = s[44], +0x2718 = 10, +0x272C = 1.
- Run/kick: +0x272C = 0x800 and test bit11 (0x0EC8D13E). +0x2714 is written at 0x0ED4E232/0x0ED4E36A.
- The H.264 decoder does not call this service: there is no bl to 0x0EC8D460 from 0x0ED0C000..0x0ED1E000 or 0x0EC52xxx. Its only reference into 0x0EC8xxxx is 0x0EC8CDBA at 0x0ED0F536 (a VCE client open; struct magic 0x264CABAC).
  So 0x4F328000..0x4F348500 belong to that service. The buffer sizes are not visible statically: ~0x20000 between BD4 and 2710, and 0x500 between 2710 and BD0 [U].

## Buffer sizes
- top_context (+0xC90): 0x36B0 bytes, align 64 (0x0ED1D208).
- +0xC94: per-MB info, 2*0x50 = 160 bytes per MB in frame mode (0x28*2 if flag bit11). Base ctx[18772] comes from slot buffer ctx+5568+4i (+40 bus, +48 size), set at 0x0ED11DEC/0x0ED11E24.
  [U] For 8x4 MBs that is at least 5120 bytes. The observed 0xCEB8F5F8 is a VCE-advanced pointer.
- Ring 1 MiB. The MCI high-water mark is size-0x1000.
