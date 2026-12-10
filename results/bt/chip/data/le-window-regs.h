// Data file: the register values our BT-CPU receiver (chip/bt-scan.c) writes to open one LE
// receive window.  These are values only (no code); each records where it came from.  Values
// taken from ROM literals are ROM data (btre-bt-rom-dump, the public dump that R6 checked byte for
// byte against this chip's ROM); values marked "observed" are register contents this run read
// from the chip while the ROM's own scan had a window armed.  Nothing here comes from the vendor
// patch file (BCM43430A1.hcd): no patch is used by R8/R9.
//
// Radio power-up and calibration: none needed from us.  X-R8-COLD-20261125 (first R8 experiment)
// opened these windows after a cold power-up + HCI_Reset with no LE command, and the receiver
// took CRC-good packets on 37/38/39: the ROM's boot already powers the receiver up.  So no
// register-init table (btpatch.content.reg_table) and no ROM radio routine is used.
#ifndef LE_WINDOW_REGS_H
#define LE_WINDOW_REGS_H

// 0x318B6C (wib_ctrl_reg) for a passive window: 0x0D020100 | 0x300000 | 0x4000
//   0x0D020100  ROM literal at 0x7D04C, stored by 0x7CF66-0x7CF6C (btrad.le.ctrl_scan_base)
//   0x00300000  ROM 0x70C6C-0x70C82, seed-enable bits (btrad.le.ctrl_seed_en)
//   0x00004000  observed: R6-20261125-044743 S1-S3 read 0x0D324100 while the ROM's windows were armed
#define LEW_LE_CTRL      (0x0D020100u | 0x00300000u | 0x00004000u)

// 0x318024 (LCU slot), 0x318000 (LCU ctrl0), 0x318018 (LCU ctrl1): observed, R6-20261125-044743
// S1-S3 (armed scan windows): 1, 0x00800000, 0.  The ROM writes them at 0x4019A-0x401B2.
#define LEW_SLOT         1u
#define LEW_CTRL0        0x00800000u
#define LEW_CTRL1        0u

// 0x31400C (BCS int status) = 8 before each command: ROM 0x40192-0x40198 (btrad.bcs.int_status)
#define LEW_INT_ACK      8u

// 0x318AE0 = 1: ROM 0x3FFD2-0x3FFDC (btrad.lcu.ae0)
#define LEW_AE0          1u

// 0x318340 (task_ind) bit 0 cleared before the command: ROM 0x3FFC2-0x3FFCA (btrad.le.task_ind)
#define LEW_TASK_CLR     1u

// LCU command for a passive LE scan window: GO (bit 31, ROM 0x3FFD8) | 15 (ROM 0x7D0A8-0x7D0B4)
// (btrad.lcu.cmd_go, btrad.lcu.cmd_le_scan).  14 is the active-scan command: never used.
#define LEW_CMD_PASSIVE  (0x80000000u | 0xFu)

#endif
