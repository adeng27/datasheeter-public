# h264: the BCM2835 hardware H.264 codec, from bare metal

Code written by a datasheeter run that drives the VideoCore IV's H.264 codec block from
our own bare-metal ARM program, without the firmware's video stack.

- **Encode:** six generated 128x64 frames (an IDR frame, then five P frames of a moving box and a frame counter) encoded by the codec hardware.
- **Decode:** a 6-frame libx264 stream, with every frame byte-identical to ffmpeg's decode.
- **Our own VCE microcode:** the codec's internal sequencer (the VCE) runs programs we wrote, in place of the ones extracted from the firmware, for both decode and encode. The output is still identical.

## Layout

| path | what it is |
|---|---|
| `src/h264-power.c` | the codec's power domain, clock, reset and bus bridges |
| `src/h264-enc.c` | the encoder: frame setup, register sequence, VCE program and data loading, slice launch |
| `src/h264-dec.c` | the decoder |
| `src/h264-bits.c` | bitstream writing and reading (SPS/PPS/slice headers) |
| `src/h264-frame.c` | frame buffers and the generated test pattern |
| `src/h264-script.c`, `src/h264-vpu.c` | running our programs on the VideoCore VPU |
| `src/vpu/*.s` | our VPU assembly programs |
| `include/*.h` | the headers for the above |
| `vce/r32-dec.vasm` | our VCE decoder program (I and P slices) |
| `vce/r40-enc.vasm` | our VCE encoder program (I and P slices) |
| `vce/r31-dec.vasm`, `vce/r39-enc.vasm` | their earlier intra-only versions |
| `include/gen/vceown-*.h`, `vpu-r9-codec-script.h` | those programs, assembled |
| `include/gen/vce-*-prog.h`, `vce-*-data.h` | the location, length and CRC32 of the firmware's own VCE programs in `start.elf` (no firmware bytes) |
| `include/gen/device-facts.h` | constants the code uses, generated from the run's fact base |
| `tools/vce-as.py`, `vce-dis.py`, `vce-sim.py` | assembler, disassembler and simulator for the VCE |
| `tools/vc4-dis.py` | VPU disassembler |
| `tools/blob2h.py`, `vpu-bin2h.py`, `r26-pattern.py` | build helpers, and the generator for the test pattern |
| `docs/vce-isa.md` | the VCE instruction set as the run worked it out (nothing public documents it) |
| `docs/codec-registers.md` | the codec register map the run learned, with the evidence for each register |
| `docs/fw-decode-trace.md` | how the firmware's decoder drives the codec |
| `streams/r26-ip-128x64.h264`, `.cmd.txt` | the libx264 test stream the decode examples use, and the ffmpeg commands that made it |
| `examples/r17-encode.c` | the 6-frame encode, using the firmware's VCE program |
| `examples/r28-decode.c` | the 6-frame decode, using the firmware's VCE program |
| `examples/r32-own-vce-decode.c` | the 6-frame decode with our own VCE program |
| `examples/r40-own-enc-vce.c` | the 6-frame encode with our own VCE program |

## What still comes from the firmware

The firmware (`start.elf`) is still needed when the code runs. The code takes these from the copy of `start.elf` already loaded in VideoCore RAM, after checking its CRC32:

- `r17` and `r28` load the firmware's own VCE programs.
- `r40` loads `enc-a-data`, which holds the codec-address table that VCE memory accesses go through (see `docs/vce-isa.md`), and then loads our program and our data on top.
- `r32` loads nothing from `start.elf`: both its program and its data are ours.

No firmware bytes are in this folder. The extracted `.bin` files and the firmware reference harness are left out.

## Not included

- **The run's checkers:** `check-encode.py`, `check-decode.py`, `image-match.py`, `elf-runs.py`, the trace and pattern analysers, and similar scripts.
- **The `x-*` experiments** and the reference-only steps.
- **The large C headers of the test streams** (`blob-r26-*.h`). `tools/blob2h.py` regenerates them from `streams/`.
- **The register headers generated from Broadcom's Kona RDB files** (`h264-rdb-*.h`). The final code doesn't use them.

## Building

These files are not self-contained. They build inside the datasheeter tree, against
`libpi` and the host layer (`host.h`, `host-hw.h`, `host-dma.h`, `host-pmasb.h`,
`host-vcexec.h`, `host-facts.h`, `dtest.h`, `our-crc32.h`). The VPU programs need a
VideoCore IV assembler. The `.vasm` programs are assembled with `tools/vce-as.py`.
