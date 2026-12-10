# isp: the BCM2835 image signal processor, memory to memory

A small bare-metal driver, written by a datasheeter run, that uses the VideoCore IV's ISP
to convert Bayer frames in RAM to YUV. Our program generates synthetic BGGR8 frames,
programs the ISP to read one buffer, demosaic it and convert it, and reads planar I420
back from separate buffers. It handles 64x64 and 128x64. It ran five different frames in a
row through the same driver, and repeated from a cold start.

## Layout

| path | what it is |
|---|---|
| `src/isp-driver.c`, `include/isp-driver.h` | the driver: prepare (fresh local reset and full configuration), start, wait (with a deadline; a timeout stops and resets the ISP) |
| `include/gen/r7-geometry.h` | the ISP configuration the driver writes, for each image size |
| `include/gen/device-facts.h` | constants the driver uses, generated from the run's fact base |
| `examples/r7-isp-driver.c` | the driver called at two image sizes |
| `examples/r8-isp-sequence.c` | five distinct frames (a moving coloured box) through the driver, in sequence |
| `docs/isp-memory-to-memory.md` | how the memory-to-memory path works, as the run worked it out |
| `docs/isp-registers.md` | the ISP register map the run learned |
| `output/r8-*-colour.png` | previews of the YUV frames the hardware produced in the final sequence run |

## Where the configuration came from

The driver code is ours, but its configuration values are not worked out from first
principles. `r7-geometry.h` holds register and record values the run captured from RAM and
registers while the firmware's own ISP did reference conversions. The driver replays them
with its own buffers moved in. No firmware code is copied or run. The driver supports only
the sizes it captured: BGGR8 to I420, widths 64 and 128, height 64.

## Not included

- **The run's checkers and analysers:** the `audit-*`, `*-analyse`, `*-validate` and `test-*` scripts.
- **The `*-frozen.h` hash headers** and the capture data behind `r7-geometry.h`.
- **The `x-*` experiments.**

Both examples still include a `*-frozen.h` header, which they only use to print a hash.

## Building

These files are not self-contained. They build inside the datasheeter tree, against
`libpi` and the host layer (`host.h`, `host-pmasb.h`, `host-vcram.h`, `host-dma.h`,
`memmap.h`, `dtest.h`, `our-crc32.h`).
