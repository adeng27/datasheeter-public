# sdram: the BCM2835 SDRAM controller and LPDDR2, read and measured

A datasheeter run on a Raspberry Pi Zero W that reads how the boot firmware configured the
SDRAM controller, identifies the memory part, and measures the DRAM address mapping by
timing. It is not a driver. It never writes an SDRAM-controller register, and only reads
DRAM. The main result is `docs/sdram-organization.md`.

## Results

- **Memory part:** Nanya LPDDR2-S4, 4 Gb, x32 (mode registers MR5 = 0x05, MR8 = 0x18), read from the chip itself. The community wiki names an Elpida part for the Zero W, so boards evidently ship with more than one vendor.
- **Geometry:** 8 banks, 14 row bits, 10 column bits, 4 KiB page.
- **Address map** (ARM physical address):
  ```
  [ ........ row ........ | bank | ...... column ...... ]
   31                  15  14  12 11                   0
  ```
- **Prediction test:** the fitted model predicted conflict or no conflict for 400 held-out random address pairs with 400/400 correct. A fresh 400 after a full power cycle were also 400/400.
- **Controller configuration:** the controller registers decoded into fields, timings in ns compared with the JEDEC minimums, and how SD_SB's BANKLOW and REORDER relate to the measured map.

## Layout

| path | what it is |
|---|---|
| `docs/sdram-organization.md` | the write-up: read route, raw configuration, decode, clock, timings, part identity, geometry, mapping method, the address-bit table, prediction results, and the evidence for each claim |
| `vpu/r1-sdc-interval.s` | VPU program that reads the SDC registers (the ARM route did not work) |
| `vpu/r4-sdc-mrr.s` | VPU program that reads LPDDR2 mode registers through SD_MR |
| `vpu/r6-dram-latency.s` | VPU timing loop: the latency of loads that miss the L2 cache and reach DRAM |
| `include/gen/vpu-*.h` | those programs, assembled |
| `include/gen/device-facts.h` | constants the programs use, generated from the run's fact base |
| `programs/r1-sdc-route.c` | finds a controlled read route to the SDC registers |
| `programs/r2-sdc-config.c` | the configuration snapshot, firmware size and SDRAM clock |
| `programs/r4-sdc-mrr.c` | reads MR5 to MR8 |
| `programs/r6-dram-latency.c` | the DRAM-reach control and the single-bit-flip latency sweep |
| `programs/r7-amap-pairs.c` | the bit-pair sweep the mapping is fitted from |
| `programs/r8-amap-predict.c`, `r9-amap-cold.c` | the held-out prediction runs (R9 after a power cycle) |
| `tools/amap-sweep.py`, `amap-fit.py` | turn the timing sweeps into the address-map model |
| `tools/amap-model.json` | the fitted model |
| `tools/amap-predict.py` | the prediction rule, and scoring of the held-out runs |
| `tools/r5-sdc-decode.py` | decodes the controller registers, the mode registers and the clock |
| `tools/vpu-bin2h.py` | turns an assembled VPU program into a C header |

## Not included

- **`r3-sdmr-gate.c` and its scanner `r3-sdmr-scan.py`.** These are the safety gate the run passed before `r4-sdc-mrr.c` read the mode registers: they check the port is idle and that the firmware does the same reads. Run the gate, or an equivalent check, before using `r4-sdc-mrr.c`.
- **The run's checkers:** `r1-compare-boots.py`, `r2-compare-boots.py` and `amap-cold.py`.
- **The hardware logs and the firmware files.** `r5-sdc-decode.py`'s firmware-scan step reads `bootcode.bin` and calls `vc4-dis.py` and `r3-sdmr-scan.py`, none of which are here.
- **The h264 and isp code this run inherited.** That is in `results/h264` and `results/isp`.

## Building

These files are not self-contained. The programs build inside the datasheeter tree,
against `libpi` and the host layer (`host.h`, `host-hw.h`, `host-cyc.h`, `host-dma.h`,
`host-dma-chain.h`, `host-vcexec.h`, `host-vcram.h`, `host-facts.h`, `memmap.h`,
`dtest.h`). The VPU programs need a VideoCore IV assembler.
