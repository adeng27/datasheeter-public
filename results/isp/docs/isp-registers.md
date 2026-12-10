# ISP controls, register access and inactive RAM configuration

R2 now satisfies the explicitly revised reset-and-reenable criterion; see
the final validation below and the planning decision in `ladder/LADDER.md`.
Earlier partial/acceptance-limit sections are historical evidence from before
that decision. R3a/R3 now establish reader/writer field observations and direct
inactive configuration, documented in the table below. Conversion remains unproven.

R1 is read-only. It establishes control locations and entry state, not
access to the ISP processing register file. Firmware analysis now identifies a
core bus base and candidate fields (below). Normal ARM decode and idle
readback are established by the logged experiments below. Reader/writer fields
have source assignments and hardware measurements; sufficient initialization
for conversion, total region extent and several field semantics remain unknown.

## Address and field evidence

Source IDs below resolve through the device and host `facts/sources*.toml`.
`linux-bcm2835-power` and `linux-clk-bcm2835` are the local public driver
copies in `datasheeter/host/docs/fetched/linux-mainline/`. They identify the
ISP independently of the codec and the flagged generated headers. The
flag-only headers were not used to choose R1 addresses or interpret values.

The existing host mappings translate VideoCore peripheral bus 0x7E000000
to ARM physical 0x20000000 (`bcm.periph.bus_base`,
`bcm.periph.arm_phys_base`, host `facts/zero-w.toml`). PM bus base is
0x7E100000 (`bcm.pm.base`), CPRMAN 0x7E101000 (`bcm.cm.base`), ASB
0x7E00A000 (`pmasb.asb.base`; public `mainline-bcm2835-common-dtsi` L63-65).
R1 uses `host_pm_rd`, `host_cm_rd` and `host_asb_rd`, ordinary ARM loads
through these mappings; their implementation is in host `src/host-unicam.c`
and `src/host-pmasb.c`. R2 subsequently validated ordinary ARM accesses to core physical 0x20A00000,
as documented below.

| Control | VC bus address | ARM physical | Definition/evidence |
|---|---|---|---|
| PM_IMAGE | 0x7E100108 | 0x20100108 | `linux-bcm2835-power` L80-94: bit 8 ISPRSTN, active low (reset-status implementation L575-576); bit 0 POWUP, 1 POWOK, 2 ISPOW, 3 MEMREP, 4 MRDONE, 5 ISFUNC |
| CM_ISPCTL | 0x7E101030 | 0x20101030 | `linux-clk-bcm2835` L57-58, L1993-2000: ISP channel, all supported SoCs; generic CTL fields L121-131: SRC 3:0, ENAB 4, KILL 5, BUSY 7 |
| CM_ISPDIV | 0x7E101034 | 0x20101034 | Same channel evidence; L1998-1999 gives 4 integer, 8 fractional bits; L984-999 gives placement in 12.12 field. Implemented mask 0xFFF0; divisor = (raw & mask)/4096 |
| ASB_ISP_S_CTRL | 0x7E00A010 | 0x2000A010 | `linux-bcm2835-power` L119; ISP association with PM_IMAGE and ISPRSTN at L389-392 |
| ASB_ISP_M_CTRL | 0x7E00A014 | 0x2000A014 | Same source L120 and L389-392 |
| ASB_AXI_BRDG_ID | 0x7E00A020 | 0x2000A020 | Same source L129-131, probe L634-639: expected 0x62726467 |
| ASB_BRDG_VERSION | 0x7E00A000 | 0x2000A000 | Same source L114; different-register control for ID read |

Bridge REQ_STOP is bit 0, ACK bit 1 (`linux-bcm2835-power` L125-126).
ACK means stopped in the enable/disable implementation L162-195. All
unlisted fields remain undecoded by this test; their raw bits are retained.
In particular PM ISPOW is the shared domain's isolation control, **not an
ISP-specific power flag** (power-on/off code L198-275). No parent-clock rate
or absolute ISP clock rate has been measured by R1.

## Hardware entry state

[`R1-20261126-145335.log`](../ladder/results/R1-20261126-145335.log)
L3 records the 53,888-byte uploaded binary CRC32 0x19E5AF4A. L9-11 records
live ARM RAM [0,0x08000000), VC RAM [0x08000000,0x10000000), the linked
image [0x8000,0x29DF8), and current SP 0x07FFFF90 with stack top
0x08000000. Both replies succeeded; range checks reject wrapping or
overlapping replies and require the full image-to-stack envelope to fit
ARM RAM. This includes host mailbox static storage. No heap, DMA buffers,
VPU code or VC RAM reads are used. The stack top is the software's actual
`STACK_ADDR` from libpi, checked against the reply, not an assumed RAM size.

L12-13 records two ID reads of 0x62726467, with VERSION=0 as a distinct-word
control. L14-24 records two identical snapshots 100,010 us apart:

| Register | Raw | Decoded subset |
|---|---|---|
| PM_IMAGE | 0x107F | ISPRSTN=0 (reset asserted); POWUP/POWOK/ISPOW/MEMREP/MRDONE/ISFUNC=1 |
| CM_ISPCTL | 0x2D4 | SRC=4, ENAB=1, KILL=0, BUSY=1 |
| CM_ISPDIV | 0x4000 | Divisor 4; parent rate and resulting Hz unknown |
| ASB_ISP_S_CTRL | 0x7 | REQ_STOP=1, ACK=1 |
| ASB_ISP_M_CTRL | 0x7 | REQ_STOP=1, ACK=1 |

These are entry observations from this launch, not silicon reset values
or proof of cold-boot reproducibility. Firmware identity and live image
relocation were not revalidated: R1 does not access or execute the inherited
firmware image. No firmware ISP service was invoked. L26 records that
target controls were unchanged; no ISP engine was started or powered up,
and the shared IMAGE domain was preserved.

## Sequence evidence for R2

The public Linux ISP case calls `bcm2835_asb_power_on` with PM_IMAGE,
ASB_ISP_M_CTRL, ASB_ISP_S_CTRL and PM_ISPRSTN (L389-392). Its implementation
L277-331 enables the clock, waits 1 us for reset propagation, disables the
clock, sets the reset-release bit, enables the clock, opens the master
bridge and then the slave bridge. Opening clears REQ_STOP and waits for
ACK=0 (L162-195). Shutdown L332-359 stops slave then master, disables the
clock and asserts reset. Shared IMAGE parent power-on is separate
(L214-275); do not indiscriminately power it off to test ISP isolation.

R1 intentionally did not test them. The partial R2 experiment below is historical;
the final R2 section establishes core decode, reversible writes and the reset
discriminator. R3a/R3 establish inactive RAM configuration in the table below.
Required conversion rate, complete processing setup and launch remain unknown.

## Partial R2 hardware experiment

`code/tests/x-r2-controls.c` builds with
`make -C device/code tests/x-r2-controls.bin` and runs from `device/` with
`hwctl run code/tests/x-r2-controls.bin --tag X-R2CONTROLS --timeout 120`.
It uses our ARM code and generic memory-query mailbox services, with no
firmware ISP service, VPU execution, core bus probe or extracted asset.
It requires the shared parent functional, ISP reset asserted and both
bridges stopped at entry; it refuses to alter an active entry state.
It retains the live clock source and divider, follows the public Linux
sequence above, and bounds every BUSY/ACK wait using existing host helpers.
Shutdown stops slave then master, disables the clock and asserts only the
ISP reset. It does not switch off the shared parent domain.

[`X-R2CONTROLS-20261126-145844.log`](../ladder/results/X-R2CONTROLS-20261126-145844.log)
L3 records uploaded size 54,112 and CRC32 0xA1C04D90; L9-12 confirms live
RAM bounds and idle entry. L13-51 records three repetitions:

| State | PM_IMAGE | CM_ISPCTL | CM_ISPDIV | Slave / master ASB |
|---|---|---|---|---|
| Entry (L11) | 0x107F | 0x2D4 | 0x4000 | 0x7 / 0x7 |
| Enabled (L18,31,44) | 0x117F | 0x2D4 | 0x4000 | 0x4 / 0x4 |
| Shutdown (L24,37,50) | 0x107F | 0x244 | 0x4000 | 0x7 / 0x7 |

Using the cited fields above, enabled means ISPRSTN=1, ENAB=BUSY=1,
bridge REQ_STOP=ACK=0; shutdown means ISPRSTN=0, ENAB=BUSY=0 and
REQ_STOP=ACK=1. All other PM_IMAGE bits, source and divider were checked
unchanged. Individual waits report 1–2 us (L13-49). End-to-end enable
times 24418–24419 us include synchronous UART printing and are not hardware
transition times (L19,32,45). Six SUPPORTS and zero REFUTES/INCONCLUSIVE,
two PASS and zero FAIL/PROTECT appear at L54-55.

This proves control-plane transitions only. No identified ISP core word
was read or written, engine state was not inspected, and reset propagation
was not independently measured. The local clock is deliberately off at
exit, although firmware left it running at entry. No cold cycle was run.
R2 remains unfinished: `register_read`, `write_restore`, genuine-access
control and the engine-state part of `shutdown` need further evidence.


## Independently identified core registers (firmware evidence)

The matched 17 Nov 2017 firmware analysis is reproduced by
[analyse-r2-core.py](isp/analyse-r2-core.py); its provenance and SHA-256 are
in [r2-core-research.md](isp/r2-core-research.md) and
`facts/sources.isp-r2-core.toml`. No firmware code is executed by this
analysis or by our exploratory access code.

| Bus address | Evidenced role | Source location |
|---|---|---|
| 0x7EA00000 | Control; enable bit 0, temporary stop request bit 3 | `isp-r2-core-instructions` L99-114; firmware 0x0ED4AA94 stop routine |
| 0x7EA00004 | Status/acknowledgement; stop polls `(status & 9) == 1`, error bit 3 | Same L99-114 |
| 0x7EA00008 | Identity; firmware expects upper halfword 0x4953, lower bits unknown | Same L34-41; firmware 0x0ED4A71C |
| 0x7EA00010 | Candidate configuration field, low twelve bits replaced while upper bits preserved; semantic name unknown | Same L60-74; firmware 0x0ED4BCCC |

The public bus mapping predicts ARM physical 0x20A00000 for the base
(`mainline-bcm2835-dtsi` L37); final R2 below independently confirms that route. Total region extent and other fields remain unknown.
The firmware clean stop exit has `(status & 9) == 0`; bit 3 is an error
exit, not successful idle. Our code must bound the firmware's unbounded
loop. The source does not establish any register's read response under
held reset, gated clock or stopped bridge, or guarantee legal conversion
settings for candidate configuration values 64/128.

The earlier `X-R2CORE-20261126-150605.log` and
`X-R2DMA-20261126-151005.log` are empty. Their broker results report
120.1-second timeouts; neither identifies the failing operation or proves
an ARM, DMA or disabled-state response. No observation was generated by
either run. Do not infer a bus stall at a particular address from them.


## Enabled-state core access established

[X-R2NORMAL-20261126-151504.log](../ladder/results/X-R2NORMAL-20261126-151504.log)
L3 records the 55,072-byte binary CRC32 0xBACC4827; L9-14 validates live
RAM containment and the guarded-access handler. L15-22 records own Linux
initialization with 1-us BUSY/ACK waits, preserving source/divider and
shared PM fields. L23-25 reads ARM 0x20A00008 = 0x49530005 without abort,
matching the independent masked firmware prediction. L26-30 reads control
and status zero: disabled and clean under the firmware's stopped predicate.
L31-41 shows configuration saved=0, writes/readbacks 0x40, 0x80 and
restoration to 0; L42 records the separate RAM marker unchanged.
The field's meaning and legality for actual conversion remain unknown.

L43-46 rechecks control/status zero before local shutdown. L47-51 leaves
slave/master stopped, clock off, reset asserted and shared PM unchanged.
No ISP engine was started; no firmware ISP service, extracted code, SD or
OTP access occurred. Six PASS, three SUPPORTS, zero failures, refutations,
inconclusives or protection refusals appear at L54-55. FAR/FSR printed
beside nonaborting reads retain the deliberate handler self-test fault;
`abort=0` identifies the successful accesses.

This establishes the normal ARM access route and reversible idle field
readback. It does not establish held-reset/disabled-block behavior; R2's
write_restore control and full acceptance remain open. The earlier empty
logs do not justify repeating a potentially stalling disabled access.


## Frozen reset-cycle prediction — 2026-11-26

Exploration [X-R2RESET-20261126-152133.log](../ladder/results/X-R2RESET-20261126-152133.log)
L33-67 and L95-129 plants full words 0x40 and 0x80 at core +0x10.
Each survives a matched no-reset repeat read, and each becomes full-word
zero after local off/on and complete reenable. The independent RAM marker
remains 0x6D3AC591; ID remains 0x49530005, control/status zero. L47,53,109,115
record controls during reset and after reenable; no core transaction occurs
in the disabled phase. Linux reset-cycle authority is
`linux-bcm2835-power` L526-561, L277-320, L332-359.

Prediction frozen for the next independent program: under this exact idle
configuration, a planted 0x40 or 0x80 retains without reset, then full +0x10
reads zero after local reset and full reenable, while RAM remains unchanged.
This is a conditional post-reset prediction, not a universal silicon reset
value or a prediction for a transaction while reset is asserted. The strict
R2.write_restore control wording still requires that distinction reviewed;
no acceptance criterion is changed here.


## Earlier independent R2 validation and pre-decision acceptance limit

Build `make -C device/code tests/r2-isp-access.bin`, then from `device/`
run `hwctl run code/tests/r2-isp-access.bin --tag R2 --timeout 120`.
[R2-20261126-152301.log](../ladder/results/R2-20261126-152301.log) L3
identifies the 56,608-byte image by CRC32 0xA64A38FA. L9-14 checks live
RAM and the abort handler. L15-25 and L88-98 confirm own initialization
and the independent masked identity prediction; BUSY/ACK waits are 1–2 us.
L33-42 and L106-115 show full-word 0x40/0x80/saved-zero write/read/restore.
L43-78 and L116-151 independently validate the frozen reset-cycle prediction:
no-reset retention, post-reset full-word zero, and unchanged separate RAM.
Each local off/on verifies accessible control states before reading the core.
No core address is accessed while reset-held, clock-gated or bridge-stopped.

L79-87 and L152-160 establish disabled/error-free engine predicates before
shutdown, then clock off, local reset asserted and slave/master stopped.
PM_IMAGE returns to 0x107F; source 4 and divider 0x4000 are retained, as
are unrelated shared PM fields. The code refuses an active entry and does
not claim recovery or stopping of an initially running engine. Local clock
shutdown is intentional even though firmware left it on at entry.
L163-164 reports 15 PASS, 6 SUPPORTS, no failures/refutations/inconclusives
or protection refusals. No camera, ISP firmware service, firmware code
execution, SD or OTP access occurred. No extracted table or program is used.

The strict `R2.write_restore` control remains **untested**, explicitly
logged at L162: the validated response is after reset-and-reenable, not
while reset is held. This prevents claiming full rung acceptance despite
trustworthy normal access and the reset discriminator. Request
`run/requests/r2-reset-control-review.json` asks planning to review that
precise distinction; no goal or ladder criterion was edited. The field's
conversion meaning and legal conversion settings remain unknown.

The targeted build succeeds with -Werror (`R2-access-build.txt`). Default
`make -C device/code` stops on missing inherited
`ref/r12-encode-intra-accepted.bin` (`R2-final-default-build.txt`); the
historical audit was not bypassed or replaced. This separate build issue
is unrelated to the tested access code.

## Final R2 validation under the approved criterion

[R2-20261126-195104.log](../ladder/results/R2-20261126-195104.log)
L3 identifies the uploaded 56,896-byte image, CRC32 0x01A295B7, built from
`code/tests/r2-isp-access.c`. L9 queries ARM RAM [0, 0x08000000) and VC
RAM [0x08000000, 0x10000000); L10 checks the image and stack containment.
Only generic memory-query mailbox services and our ARM register accesses
are used. This is a soft-boot validation, not a logged full power cycle.

| Check | Final hardware evidence |
| --- | --- |
| `R2.initialize` | L15-22, L89-96: own Linux-derived local clock/reset/bridge sequence, bounded BUSY/ACK waits 1–2 us, shared fields/source/divider preserved |
| `R2.register_read` | L23-25, L97-99: ARM 0x20A00008 returns 0x49530005, matching firmware's independent upper-halfword 0x4953 prediction |
| `R2.write_restore` positive | L31-42, L105-116: full-word +0x10 readbacks 0x40, 0x80 and saved zero restored |
| `R2.write_restore` control | L43-79, L117-153: each plant retains without reset; local off/on reaches verified disabled controls then complete reenable before any core transaction; full +0x10 becomes the frozen zero, masked ID remains correct, RAM marker at ARM 0x15904 remains 0x6D3AC591; saved full word restored |
| `R2.shutdown` | L80-88, L154-163: control/status remain zero before shutdown; slave/master stop, clock disables, local reset asserts, unrelated shared PM fields/source/divider preserved |

Final inactive state is PM_IMAGE=0x107F, CM_ISPCTL=0x244,
CM_ISPDIV=0x4000 and ASB slave/master=0x7/0x7 (L161).
L165-166 reports 15 PASS, eight SUPPORTS and CLEAN, with zero failures,
refutations, inconclusives or protection refusals. No observation was discarded.
The reset sequence's source remains `linux-bcm2835-power` L526-561,
L332-359 and L277-320; the register definitions remain the cited matched
firmware instructions above. The full-word zero prediction was frozen from
X-R2RESET before either validation, not fitted to this run.

This establishes the tested ARM register route and reset-sensitive storage,
distinguishing it from ordinary retaining RAM. Held-reset bus responses,
the total register-region extent, +0x10 conversion semantics and a sufficient
conversion clock rate remain unknown. No firmware ISP reference conversion,
extracted program/table, camera, OTP or SD write was used.

Reproduce from the clone root with `make -C device/code`, then from `device/`
with `hwctl run code/tests/r2-isp-access.bin --tag R2 --timeout 120`.
The complete default build now passes, including inherited audits; see
`ladder/results/R2-20261126-revised-build.txt`. Its missing historical audit
input was restored byte-for-byte from the inherited h264 run, checked against
the accepted size/CRC and recorded with SHA-256 in
`ladder/results/R2-inherited-audit-restoration.txt`; no audit was weakened.

## R3a reference observations

Two clean reference snapshot runs are documented in
[the full R3a table and recipe](isp/r3a-reference-snapshots.md).
`ladder/results/R3a-20261127-014317.log` L139–180/L479–520 records21 full
configuration words while control/status are idle and clocks/bridges remain on.
The native Bayer and all three destination address words move with the second
reference configuration; reader pitch/end and writer pitches agree with the
preexisting source predictions (L776–797). Storage widths64/96 use the same
64x64 active crop. These are reference observations, not direct-driver results,
reset defaults or a complete processing/launch recipe. Native pixel storage was
never dereferenced. Phase-related readback differs from the static illustrative
BGGR construction; matrix/range, optional processing and channel identity remain
unknown. The linked report lists the exact full words, limits and next R3
own-buffer predictions; resident addresses must never be replayed.


## RAM reader, geometry, resizer and YUV writer register map

Offsets below are hexadecimal bytes relative to VC bus **0x7EA00000**, ARM
physical **0x20A00000**. Source assignments are firmware construction operations,
not proven silicon writable masks. References `C` and `N` mean registered sources
`isp-r3-construction` (local `isp/construction/instructions.txt`) and
`isp-r3-native-bindings`; see [construction analysis](isp/r3-construction.md).
`S` is [R3a reference log](../ladder/results/R3a-20261127-014317.log),
`D` is [R3 direct log](../ladder/results/R3-20261127-015306.log).
Observed words below are conditional measurements, never universal reset values.
The initial D readback table is L32–124; S baseline/changed tables are
L139–180/L479–520. All addresses are examples from those runs, not reusable pointers.

| Offset | Source-assigned field and citation | Observed full word(s), hardware citation | Unknowns / limits |
| --- | --- | --- | --- |
| +0x30 | W+(H<<16), C L45–54,1382–1416 | S L139–140: 0x00400040; D L75–93: same, then 0x00600040 for H96 at L763–813 | Scheduler/crop consumption and actual output size untested |
| +0x34 | Assignment mask 0x0000FF07; phase bits1:0, transform bit2, two nibbles at8/12; C L1382–1416 | S L141–142: 0; D L960,1011,1062: writes1/2/3 all read0; REFUTES L1069 | Phase readback/shadow/ignored-bit semantics unresolved; assignment mask is not a silicon writable mask |
| +0x38 | RAW8 construction includes0x825; C L64–84,141–144,175–434,1417–1420 | S L143–144: 0x825 | Processing bits unresolved; not written by D |
| +0x3C | RAW8 illustrative assignment0x150A plus conditional additions; same C ranges | S L145–146: 0x170A | Later modifications and processing semantics unresolved; not written by D |
| +0x50 | Phase-indexed permutation word, C L1319–1325,1424–1428 | S L147–148: 0x88778877 | Corrected scaled lookup predicts BGGR2 word0x88778877 (r4-followup.md); own phase/channel discrimination still pending |
| +0x100 | (old &0x60FF)+(P<<15)+(2<<8) for RAW8; C L1434–1477 | S L149–150,L489–490: 0x00200200/0x00300200 for P64/96; D L79,L97: 0x00300200 | Low controls unknown; preservation/assignment rules are source operations, not proven writable masks |
| +0x104 | Bayer base B; N L397–427,650–658 | S L151–152: 0xCEBF72E0; D L80,L99: 0x40037000 | Readback does not prove ISP fetching/coherency |
| +0x108 | B+H*P; N L397–427,650–658 | S L153–154: 0xCEBF82E0; D L81,L101: 0x40038800 | End exclusivity and burst extent untested |
| +0x10C | RAW8 assigned low13 bits zero, upper19 unspecified; C L1452–1477 | S L155–156 and D L103: 0 | Auxiliary semantics and writable mask unknown |
| +0xA50 | Primary resizer mode; C L1547–1663 | S L157–158 and D L105: 3 | Only equal-size/inactive case observed; full mask unknown |
| +0xA54 | Horizontal fixed-point step; C L1547–1663 | S L159–160 and D L107: 0x10000 | Unit step observed; scaling behavior untested |
| +0xA58 | Vertical fixed-point step; C L1547–1663 | S L161–162 and D L109: 0x10000 | Unit step observed; scaling behavior untested |
| +0xA5C | Extent-related resizer word; C L1547–1663 | S L163–164 and D L111: 0 | Full semantics/mask unresolved |
| +0xD70 | Writer mode6 contributes0xC00; combined source assignment mask0x031EDF00, C L1479–1529 | S L165–166: 0x00100C00; D L85,L113: 0xC00 | Other controls/unknown bits differ between reference and direct inactive setup; not a complete conversion word |
| +0xD74 | Q+12, zero in linear template; C L852–866,1530–1533 | S L167–168 and D L115: 0 | Auxiliary semantics and writable mask unknown |
| +0xD78 | Q+16, zero in linear template; same C ranges | S L169–170 and D L117: 0 | Not independently identified as geometry; writable mask unknown |
| +0xD7C | Y destination, base&0xFFFFFFE0; N L212–269,350–371; C L1534–1540 | S L171–172: 0xCEBF8320; D L86,L119: 0x40019000 | Low address remainders/burst and actual component identity untested |
| +0xD80 | Cb/U destination, same N/C ranges | S L173–174: 0xCEBF9320; D L87,L121: 0x40023000 | Source-derived identity, no own converted chroma yet |
| +0xD84 | Cr/V destination, same N/C ranges | S L175–176: 0xCEBF9720; D L88,L123: 0x4002D000 | Source-derived identity, no own converted chroma yet |
| +0xD88 | Luma byte pitch, C L443–478,511–543,1541–1544 | S L177–178,L517–518: 64/96; D L89: 64, independent perturbation L130–865 | Flip/negative pitch and active consumption untested |
| +0xD8C | Chroma byte pitch=P/2, same C ranges | S L179–180,L519–520: 32/48; D L90: 32, independent perturbation L130–865 | Same limits; general supported masks unknown |

D L130–865 independently moves B/Y/U/V and changes input/output pitch and height,
returning to baseline between changes. Changed-field sets match frozen source
predictions. D L1070–1076 records output/relocation/unstarted checks; all19 bounded
intervals preserve input, entire output sentinels and guards. D L1077–1140 restores
all18 measured words and shuts down locally. Phase REFUTES at L1069 remains
valid: rung acceptance records an honest characterization, not a positive phase
result. No image processing occurred in D. See the consolidated
[RAM configuration and remaining conversion questions](isp-memory-to-memory.md).

R4 follow-up: [partial processing research](isp/r4-processing-research.md)
adds a conditional source prediction for +0x110 and locates coefficient/table
transfers. These remain unmeasured and do not complete the stopped colour recipe.

R4 follow-up: [r4-followup.md](isp/r4-followup.md) records separate own-reset
scheduler2010->3000->2010 (X-R4SCHED L141-246), repeated narrow reference
snapshots, source-derived crop clipping and the corrected word-scaled phase
lookup. CCM reference controls identify input750 response and RAW8 unity4096
candidate; no complete optional-stage bypass map or direct colour conversion
is claimed. The old all-sixteen coefficient full-echo failure is retained.


## X-R5CONTAIN active own-candidate evidence

The historical inactive-only caveats above are superseded for the exact
64x64 candidate by [r5contain-results.md](isp/r5contain-results.md) and
`ladder/results/X-R5CONTAIN-MATRIX-20261202-004413.log`. Own ARM stores to
+0x104/+0x108 and+D7C/D80/D84 now select own Bayer and three distinct output
planes, with active output verified against each configured destination.
Native pitches64/96 and32/48 give matching active bytes. This does not establish
universal register masks, range or colour accuracy.

The sourced candidate action sites are +0x00 preparation bits20/1, +0x1C
record address then+0x10 count4, +0x44C..+0x468 eight packet words, +0x00 bit16
trigger, then two bit0-enable stores with bit20 cleared on the second. See
`r3-memory-instructions.txt` L92–150, `r5-command-tail.txt` L6–47 and
`r5-completion.txt` L863–939. X-R5CONTAIN's CONFIG/PACKET/RESULT/STOP lines
record their direct execution after own reset. +0x18 low12 becomes1 in these
trials; status15 before stop and12 after stop accompany correct destination
bytes. These are observed words, not a decoded complete status register or
universal completion fence. Auxiliary publication at440..474 is withheld.

W0 is experimentally address-sensitive between two own scratch allocations.
Changing packetW2/W3 low16 affects scratch bytes but leaves active YUV unchanged.
Record0+0 XOR1 and+68 XOR32 affect the active image. PacketW7 XOR1,
record0+76 replaced with an own-arena address, and record0+80/+84/+88/+92 XOR1
have no observed effect on output, hardware memory changes or sampled status.
Only those exact interventions are classified; all remaining bits and read
bounds remain UNKNOWN. All guards and Bayer bytes remain unchanged.

## R5a measured stage-word responses (partial)

See [r5a-results.md](isp/r5a-results.md) for the complete16-word intervention
matrix, baseline/new/final words, exact hardware-log citations and independent
metrics.90/94 doubling is consistent with red/blue gain responses; D0's
source luma hypothesis meets its frozen2-code tolerance. B50 half and3600
slope half independently attenuate Y while preserving chroma, with distinct
rounding.38.bit11 clear produces raw-like Bayer Y and constant127 chroma.
These are scoped own-code responses, not a complete stage-name or bypass map.
GEQ, dynamic DPC, sharpening, denoise, full gamma banks and ordering remain
unknown.3C.bit12 clear leaves destination sentinel intact despite progress1/
status15 (R5a-20261202-011427.log L5868–5873);38.bit0 clear instead times out
at progress0/status5 and restores (L2860–2865). Preserve both distinctions.
