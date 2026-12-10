#ifndef __SCAN_CM3_H__
#define __SCAN_CM3_H__
// Shared layout of the R11 scan program that runs on the WLAN chip's Cortex-M3 (chip/scan-cm3.c) and of the
// status area and scan table the host reads over the backplane (tests/r11-scan.c).  Plain numbers only: the chip
// build includes it.
//
// Every address is our choice.  Constraints (facts): the image is linked at CPU address 0 and loaded at backplane
// 0 (wsoc.cpu.boot_from_ram0, wsoc.cpu.ram_view_base); everything stays inside RAM 0..0x80000 (wsoc.ram.size) and
// clear of the last RAM word (wsoc.ram.nvram_tail) and of 0x6FFFC (the vendor's shared-pointer word, R7 lesson).
// The D11 DMA uses the same addresses as the CPU (R14: ring at 0x60000, addrhigh 0).
//
//   0x00000 .. SCAN_IMG_MAX     image (.text/.rodata/.data) and .bss (linker ASSERT in chip/scan-cm3.ld)
//   SCAN_BUF_BASE ..            64 receive buffers of SCAN_BUF_STRIDE (end 0x4C000)
//   .. SCAN_STACK_TOP           stack (grows down, 16 KB clear above the buffers)
//   SCAN_RING_BASE              64 receive descriptors (1 KB, inside one 8 KB page)
//   SCAN_AREA                   status words (written only by the CM3)
//   SCAN_TABLE                  scan table (written only by the CM3)

#define SCAN_IMG_MAX        0x00030000u   // our choice
#define SCAN_BUF_BASE       0x00030000u   // our choice
#define SCAN_NDESC          64u           // our choice (as R14)
#define SCAN_BUF_STRIDE     0x700u        // R14
#define SCAN_BUF_SIZE       0x6B4u        // R9 ring: ctrl2 of every posted descriptor
#define SCAN_STACK_TOP      0x0005C000u   // our choice
#define SCAN_RING_BASE      0x00060000u   // R14
#define SCAN_AREA           0x00064000u   // our choice
#define SCAN_AREA_SIZE      0x800u
#define SCAN_TABLE          0x00068000u   // our choice
#define SCAN_TBL_MAX        96u           // our choice: R8 heard 27-37 BSSIDs
#define SCAN_ENT_SIZE       64u
#define SCAN_TBL_HDR        16u
#define SCAN_TABLE_SIZE     (SCAN_TBL_HDR + SCAN_TBL_MAX * SCAN_ENT_SIZE)    // 0x1810
#define SCAN_ZERO_SIZE      0x1C00u       // our choice: the zeroed region (table + slack), host checks it

// scan table header (byte offsets from SCAN_TABLE)
#define TBL_N               0x00    // entries in use
#define TBL_GOOD            0x04    // frames whose CRC-32 matched the FCS
#define TBL_BAD             0x08    // frames whose CRC-32 did not match (not kept)
#define TBL_BEACONS         0x0C    // good beacons
// entry i at SCAN_TABLE + SCAN_TBL_HDR + i * SCAN_ENT_SIZE
#define ENT_BSSID           0x00    // 6 bytes (addr3 of the beacon)
#define ENT_DS              0x06    // DS Parameter Set channel (0 = no DS element)
#define ENT_SSID_LEN        0x07
#define ENT_SSID            0x08    // 32 bytes, as received
#define ENT_COUNT           0x28    // good beacons
#define ENT_TSF_LO          0x2C    // beacon timestamp of the last one, low word
#define ENT_TSF_HI          0x30
#define ENT_TUNED           0x34    // u8: channel we were tuned to for the last one; u8 +1: for the first one
#define ENT_LOCAL           0x38    // our D11 TSF (low word) when the last one was taken

// status area (byte offsets from SCAN_AREA)
#define ST_MARKER           0x00    // reset handler's first store
#define ST_ENTRY_SP         0x04
#define ST_FAULT            0x08    // SCAN_FAULT_TAG | IPSR
#define ST_STEP             0x0C    // last step reached (SCAN_STEP_*)
#define ST_ERR              0x10    // 0, or SCAN_ERR_TAG | step << 8 | code
#define ST_CHIPID           0x14    // ChipCommon word 0 as the CM3 read it
#define ST_PHYVER           0x18    // D11 phyversion word as the CM3 read it
#define ST_RES_STATE        0x1C    // PMU res_state after the masks
#define ST_RES_POLLS        0x20
#define ST_CLKST            0x24    // D11 clk_ctl_st after FORCEHT
#define ST_CLK_POLLS        0x28
#define ST_D11_IOCTL        0x2C    // D11 wrapper IOCTL after reset + R9 IOCTL
#define ST_D11_RST          0x30    // D11 wrapper RESET_CTL after reset
#define ST_UCODE            0x34    // words written | read-back mismatches << 16
#define ST_IHR              0x38    // words written | not reading back << 16
#define ST_PHYRAD           0x3C    // PHY mismatches | radio mismatches << 16 (full channel-6 set)
#define ST_PHYTBL           0x40    // entries written (low 16) | spot-check mismatches << 16
#define ST_RCCAL            0x44    // run 0 polls | run 1 polls << 8 | synth polls << 16
#define ST_RCCNT            0x48    // run 0 count | run 1 count << 16
#define ST_RING             0x4C    // status0 after the first post
#define ST_PSM_START        0x50    // attempts | suspend polls << 8 (first start)
#define ST_PSM_MIS          0x54    // macintstatus at the first self-suspend
#define ST_PSM_USTAT        0x58    // UCODESTAT at suspend | after EN_MAC << 16
#define ST_TSF_FRAC         0x5C    // tsf_clk_frac read back
#define ST_TSF_CTL          0x60    // TSF_CTL word read back
#define ST_MACCTL           0x64    // maccontrol read back after EN_MAC
#define ST_SPIN_PER_MS      0x68    // spin-loop iterations per TSF ms (diagnostic)
#define ST_PSMDEBUG         0x6C
#define ST_HEART            0x70    // main loop passes
#define ST_CHAN             0x74    // channel tuned now
#define ST_CYCLE            0x78    // completed 1-13 sweeps
#define ST_VISITS           0x7C    // channel visits
#define ST_FRAMES           0x80    // descriptors taken
#define ST_LONG             0x84    // frames longer than one buffer (skipped, FCS not judged)
#define ST_UNPARS           0x88    // headers with an impossible length
#define ST_TBLFULL          0x8C    // beacons of new BSSIDs dropped (table full)
#define ST_START_FAIL       0x90    // PSM restarts that never self-suspended
#define ST_SYN_MAX          0x94    // worst synthesizer lock polls over retunes
#define ST_SYN_FAIL         0x98    // retunes whose synthesizer never locked
#define ST_TSF_NOW          0x9C    // our D11 TSF low, updated in the loop
#define ST_STATUS0          0xA0    // last receive status0
#define ST_DWELL_US         0xA4
#define ST_RETRY            0xA8    // PSM start retries over all restarts
#define ST_PROG             0xAC    // progress word inside long steps (diagnostic)
#define ST_BOOTS            0xB0    // reset-handler entries since the host zeroed the area
#define ST_STOPAT           0xB4    // experiment knob: park after this step (0 = never; R11 leaves it 0)
#define ST_GAPUS            0xB8    // experiment knob: gap after each register-set write in us (0 = SET_GAP_US)
#define ST_RESTART_SPIN     0xBC    // a restarted CM3 parks and counts here
#define ST_SETW             0xC0    // channel-6 PHY/radio set: registers written | already at the value << 16
#define ST_NSKIP            0xC4    // entries in the skip list
#define ST_FAULT_CFSR       0xC8    // fault handler: CFSR, HFSR, BFAR, stacked PC, stacked LR
#define ST_FAULT_HFSR       0xCC
#define ST_FAULT_BFAR       0xD0
#define ST_FAULT_PC         0xD4
#define ST_FAULT_LR         0xD8
#define ST_BUSERR           0xDC    // precise bus errors skipped (reads the D11/PHY refused)
#define ST_BUSERR_ADDR      0xE0    // BFAR of the last one
#define ST_PHYTBL_RERR      0xE4    // PHY table spot checks whose read was refused
#define ST_ROPS             0xE8    // R15: rows in the RC-cal / filter-latch / synth-cal lists (bytes 0-2), RC-cal results (byte 3)
#define ST_ROP_ERR          0xEC    // R15: register-operation polls that timed out | unknown ops << 16
#define ST_SKIPS            0x400   // skip list: (1 PHY / 2 radio) << 16 | address, bit 31 = it was a write (else a read)
#define ST_PSMCNT           0x300   // 8 words: SHM counter words 0x60-0x6F at the end of the last dwell (loop, PLCP|complete<<16, push|ovf..)
#define ST_CHPLCP           0x340   // 13 words: PLCP events per channel (sum over dwells)
#define ST_CHPUSH           0x380   // 13 words: pushes per channel
#define SCAN_SKIP_MAX       256u
#define ST_CHGOOD           0x100   // 13 words: good beacons per tuned channel (index channel - 1)
#define ST_CHVISIT          0x140   // 13 words: visits per channel
#define ST_STEPS            0x180   // 16 words: status word per step (SCAN_OK_TAG | step << 16 | detail)

#define SCAN_MARKER         0x4E414353u   // our choice: "SCAN"
#define SCAN_FAULT_TAG      0xFA170000u
#define SCAN_ERR_TAG        0xE0000000u
#define SCAN_OK_TAG         0x5C000000u

// steps (ST_STEPS index)
#define SCAN_STEP_ENTRY     1
#define SCAN_STEP_CHIPID    2
#define SCAN_STEP_PMU       3
#define SCAN_STEP_D11       4
#define SCAN_STEP_HT        5
#define SCAN_STEP_UCODE     6
#define SCAN_STEP_IHR       7
#define SCAN_STEP_PHYRADIO  8
#define SCAN_STEP_PHYTBL    9
#define SCAN_STEP_CAL       10
#define SCAN_STEP_RING      11
#define SCAN_STEP_PSM       12
#define SCAN_STEP_TSF       13
#define SCAN_STEP_RUN       14
#define SCAN_NSTEPS         15

#define SCAN_DWELL_US       250000u       // our choice: per channel (beacons every ~102 ms)
#define SCAN_NCHAN          13u
#endif
