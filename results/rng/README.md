# rng: the BCM2835 hardware random-number generator

A datasheeter run on a Raspberry Pi Zero W. It mapped every register of the BCM2835's
hardware RNG, measured its FIFO, output rate and startup timing, captured 9 MiB of its
output, and wrote the result up as a register-level datasheet.

## Start here

- **`docs/rng-datasheet.md`:** the datasheet. It covers the address and register map, a bit-field table for each register, the start state, the enable sequence, FIFO behaviour, the output rate at every rate setting, startup timing, the interrupt, quirks, output statistics, and labelled hypotheses about the entropy source.
- **`r4-reader.c`:** the minimal reader. It sets CTRL to 1, polls STATUS until a word is available, reads DATA, and sets CTRL back to 0 at the end. Its only include is libpi's `rpi.h` (`GET32`/`PUT32`, `printk`), so it is the easiest file here to reuse on its own.

## Layout

| path | what it is |
|---|---|
| `r4-reader.c` | the minimal bare-metal reader |
| `src/fields.c`, `include/fields.h` | the field-mapping engine: writable masks, start values, CTRL/STATUS effects, the FF_THRES/INT_MASK interrupt tests |
| `src/timing.c`, `include/timing.h` | timing helpers using the ARM1176 cycle counter, calibrated against the 1 MHz system timer |
| `include/gen/device-facts.h` | constants the programs use, generated from the run's fact base |
| `programs/r8-fields-all.c` | every field test in one program |
| `programs/r9-fifo.c` | FIFO depth, empty-FIFO reads, and what disable, re-enable and STATUS writes do to queued words |
| `programs/r10-rate.c` | steady-state output rate and inter-word intervals at every rate setting |
| `programs/r11-startup.c` | startup latency against the written warm-up count |
| `programs/r12-cold-w00000.c`, `r13-cold-w40000.c`, `startup-cold.inc` | startup latency after a full power cycle, at warm-up 0x0 and 0x40000 (the Linux default) |
| `programs/r14-capture.c` | captures 1179648 words and sends them to the host as CRC-checked blocks |
| `tools/rng-capture.py` | decodes a capture log into a binary file |
| `tools/rng-stats.py` | statistics of a capture |
| `tools/fit-startup.py` | the fit of startup latency against the warm-up count |
| `tools/r10-rate-table.py` | the rate table from `r10-rate.c` logs |

The datasheet refers to files by their paths in the run (`code/tests/r4-reader.c` and so
on). Here they sit at the paths above.

## Not included

- **The checkers:** `doc-check.py` and `doc-fields-check.py`, which check the datasheet against the logs, and `cold-receipt.py`, which verifies each logged power cycle. `rng-capture.py` and `fit-startup.py` look for that tool's receipt logs and for the datasheeter `rx-bulk.py` decoder, so they need adapting to run on their own.
- **The hardware logs.**
- **The 9 MiB capture.** It is `ladder/results/R14-capture/rng-cold.bin` in the run, sha256 `73b5aa9455f4a08cab01d31faa9c08a30ad230b844bfde106216593293017c36`.
- **The `x-*` experiments,** and the shared host tests.

## Building

Apart from `r4-reader.c`, these files build inside the datasheeter tree, against `libpi`
and the host layer (`host.h`, `host-hw.h`, `host-ccnt.h`, `host-intc.h`, `host-fwclk.h`,
`dtest.h`, `our-crc32.h`).
