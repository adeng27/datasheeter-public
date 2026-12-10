# cam3: Raspberry Pi Camera Module 3 (IMX708) driver

A bare-metal driver for the Camera Module 3 on a Raspberry Pi Zero, written by a
datasheeter run. It talks to the IMX708 over CCI (I2C), configures the 2x2-binned
2304x1296 RAW10 mode on two CSI-2 lanes at 450 MHz, and receives frames through the
BCM2835's Unicam receiver.

## Layout

| path | what it is |
|---|---|
| `src/imx-cci.c`, `include/imx-cci.h` | 16-bit-address register reads and writes over CCI |
| `src/imx-config.c`, `include/imx-config.h` | mode configuration in standby: common, mode and link register tables, clock-lane mode |
| `include/imx-regs.h` | the register-table entry type |
| `src/cam-rx.c`, `include/cam-rx.h` | frame-start and frame-end events from the Unicam receiver |
| `src/cam-grab.c`, `include/cam-grab.h` | grabbing frames out of a running stream |
| `include/gen/device-facts.h` | constants the driver uses, generated from the run's fact base |
| `include/gen/imx-tables.h` | sensor register tables, generated from the Linux `imx708.c` driver |
| `examples/r12-picture.c` | the program that took the run's final picture: metering, a two-exposure merge, demosaic, PNG out |

## Building

These files are not self-contained. They build inside the datasheeter tree, against
`libpi` and the datasheeter host layer (`host.h`, `host-hw.h`, `rpi.h`,
`host-facts.h`, `dtest.h`). `examples/r12-picture.c` also includes `build-audit.h`,
a stamp the run's build writes.

## License note

`include/gen/imx-tables.h` holds register values copied from the Linux kernel's
`drivers/media/i2c/imx708.c`, which is GPL-2.0. That file is under GPL-2.0, not the
repository's MIT license.
