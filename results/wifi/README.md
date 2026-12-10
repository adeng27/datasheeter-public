# wifi: CYW43438 WiFi on the Raspberry Pi Zero W, with our own code on the chip

Bare-metal code written by a datasheeter run for the WLAN half of the Zero W's on-board
CYW43438. The host (BCM2835) brings up SDIO and reaches the chip's backplane. It loads
programs we wrote onto the chip's Cortex-M3 and onto the radio's own microcontroller
(the D11 "PSM"). With those it runs a passive scan of 2.4 GHz channels 1-13 and leaves a
table of the beacons it heard in RAM. Nothing is transmitted.

## Layout

| path | what it is |
|---|---|
| `src/wl-sdio.c`, `include/wl-sdio.h` | the core driver: chip power, SDIO card identification, CMD52 and CIS reads, the backplane window, 32-bit and bulk backplane access, core reset, bring-up. Backplane writes to ChipCommon (where the OTP/SROM registers are) are refused |
| `src/wl-regs.c`, `include/wl-regs.h` | fast backplane access for register dumps: a cached window, 16-bit writes, burst and read-only bulk reads |
| `src/wl-psm.c`, `include/wl-psm.h` | writing the radio microcontroller's ucode and shared memory, for our own PSM programs |
| `src/wl-fw.c`, `include/wl-fw.h` | talking to the vendor firmware: NVRAM image, F2 frames, the SDPCM/BCDC control channel (used only by the run's reference steps) |
| `src/wl-ctl.c`, `include/wl-ctl.h` | booting the vendor firmware and GET/SET control requests to it (used only by the run's reference steps) |
| `chip/hello-cm3.c`, `chip/cm3.ld`, `include/hello-cm3.h` | our first Cortex-M3 program: writes "hello world" and a counter the host reads back |
| `chip/scan-cm3.c`, `chip/scan-cm3.ld`, `include/scan-cm3.h` | our scanner on the Cortex-M3: tunes the radio, runs the receive program, checks each frame's FCS and tables the beacons |
| `psm/rxonly.psm` | our receive-only program for the radio's microcontroller |
| `psm/heartbeat.psm` | a minimal program for it: a heartbeat in shared memory and a self-suspend handshake |
| `tools/psm-asm.py` | our assembler for the `.psm` programs |
| `include/gen/device-facts.h` | constants the code uses, generated from the run's fact base |
| `include/gen/r9-tables.h`, `include/gen/r14-phytbl.h` | radio/PHY register values the run read from the chip, which the scanner replays to tune the radio |
| `include/gen/r11-refuse.h` | PHY registers the scanner never writes (found from the run's experiments) |
| `examples/r4-memmap.c` | host program for the `enumerate` goal: chip id and memory map |
| `examples/r6-hello.c` | host program for the `hello` goal |
| `examples/r15-scan.c` | host program for the `scan` goal |

## Not included

- **Data taken from the vendor firmware image.** The run's `vendor-data/` holds radio calibration sequences and receive-engine constants read from Cypress's `cyfmac43430-sdio.bin`. It is left out because the data comes from Cypress's firmware. Two files here need it and won't build without it:
  - `chip/scan-cm3.c`, which includes `vd-radio-ops.h`.
  - `psm/rxonly.psm`, which `.include`s `../vendor-data/rxe-ucode.inc`.
- **The access points the run saw.** `r9-tables.h` had a reference table of the nearby access points (BSSID, SSID) from the run's vendor-firmware scan. It is replaced with an empty stub, so the comparison in `examples/r15-scan.c` finds no matches.
- **The run's checkers and generators,** including `check-provenance.py`, `cmp-vendor.py` and the `gen-*.py` scripts. `examples/r15-scan.c` still includes headers they generate (`r11-cmp.h`, `vd-manifest.h`, `r15-prov.h`), so it won't compile as is.

## Building

These files are not self-contained. They build inside the datasheeter tree, against
`libpi` and the host layer (`host.h`, `host-hw.h`, `host-sdio.h`, `dtest.h`). The chip
programs are built with the ARM toolchain using their `.ld` scripts and turned into C
arrays (`hello-cm3-image.h`, `scan-cm3-image.h`), and `psm-asm.py` assembles the `.psm`
programs into `psm-*.h`.
