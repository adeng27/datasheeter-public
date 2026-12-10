# bt: CYW43438 Bluetooth LE passive scanner (Raspberry Pi Zero W)

Bare-metal code written by a datasheeter run for the Bluetooth half of the Zero W's
on-board CYW43438. The host (BCM2835) powers the Bluetooth side and talks HCI over H4 on
the PL011 UART. It writes our own program into the Bluetooth CPU's RAM with the vendor
`Write_RAM` command and runs it with `Launch_RAM`. That program runs the LE receiver
itself with plain register writes: it hops advertising channels 37/38/39, checks CRC-24,
and keeps a table of advertisers. No vendor patch file is loaded, and nothing is
transmitted.

## Layout

| path | what it is |
|---|---|
| `chip/bt-scan.c`, `chip/bt-scan.ld`, `include/bt-scan.h` | the scanner that runs on the Bluetooth CPU (Cortex-M3, Thumb), and the memory layout it shares with the host |
| `chip/data/le-window-regs.h` | the register values that open one LE receive window |
| `chip/bt-launch.c`, `chip/bt-launch.ld`, `include/bt-launch.h` | a minimal program for the Bluetooth CPU: it returns registers, runs a timed loop, and sends bytes on the UART |
| `host/r5-bt-launch.c` | the host-side driver: Bluetooth power-up and the RTS handshake, sending and waiting on HCI commands, `Write_RAM`/`Read_RAM`/`Launch_RAM`, and a reference passive scan. Built alone it is the `bt-launch` test program; with `R5_NO_MAIN` defined it is a library that other programs `#include` |
| `include/gen/device-facts.h` | constants the code uses, generated from the run's fact base |
| `examples/r11-bt-own-scan-aa.c` | the run's final program: a reference scan by the chip's ROM, a power cycle, then our own scan with our own access address, and the resulting table |

## Building

These files are not self-contained:

- **The host code** builds inside the datasheeter tree, against `libpi` and the host layer (`host.h`, `host-hw.h`, `host-pl011.h`, `host-lpo.h`, `dtest.h`).
- **The chip programs** are built with the ARM toolchain using their `.ld` scripts, and turned into C arrays (`bt-scan-image.h`, `bt-launch-image.h`) that the host programs include.
- **`examples/r11-bt-own-scan-aa.c`** also includes three headers that the run's checkers generate (`r8-notx.h`, `r9-hcd.h`, `r10-rom.h`). Those checkers are left out here, so the example won't compile until its log lines that use them are removed.

## Provenance note

Some values in `chip/data/le-window-regs.h` are literals read from the chip's ROM, taken
from a public ROM dump. The rest are register contents the run read from the chip. The
file records which is which.
