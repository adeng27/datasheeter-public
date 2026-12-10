// R8/R9/R11: our passive BLE scanner on the Bluetooth CPU (btcpu.core.type: Cortex-M3, Thumb only).
//
// Written with Write_RAM, entered with Launch_RAM (btcpu.launch.context: called like a C function,
// PRIMASK = 1, so no ROM interrupt handler runs while we poll).  It hops 37 -> 38 -> 39, one
// receive window per step, opens each window with plain register writes, polls phy_status for RX
// done with the RX header seen (btrad.bcs.phy_status bits 0 and 1), checks each packet's CRC-24
// itself straight from the RX buffer (preset from the host, 0x555555: btrad.le.adv_crc_init; the
// access address 0x8E89BED6 is matched by the receiver hardware, btrad.le.adv_aa, or in
// BSC_MODE_AA against the value we write to wib_adv_acs), and counts only
// CRC-passing packets into an advertiser table in our RAM (include/bt-scan.h).  Every 500 ms it
// writes a status frame (H4 vendor event 0xFF) to the BT UART itself.  In BSC_MODE_TIMED it then
// sends the table as frames and returns; in BSC_MODE_FOREVER it never returns.  In BSC_MODE_DUMP
// (R9) it never returns either: once BSC_W_TICKS have passed it sends the table, the packet
// records, the window log and the area words as frames, once, and then keeps scanning.
// In BSC_MODE_AA (R11) every window also has the receiver compare the access address our code
// writes to wib_adv_acs (btrad.le.adv_acs_reg, enabled by wib_ctrl_reg bit 15: btrad.le.ctrl_aa_en;
// both from R10).  It first reads that register's cold-start value, then runs two channel-39 control
// phases (BSC_AA_CTRL_WIN windows with the wrong AA BSC_AA_WRONG, then as many with 0x8E89BED6), not
// tabled, sends their counts in an 'A' frame, and then scans as BSC_MODE_DUMP does, writing
// 0x8E89BED6 before every window and reading it back at every window end.
//
// Radio power-up / calibration: none.  The ROM's boot leaves the receiver ready
// (X-R8-COLD-20261125: CRC-good packets on 37/38/39 after a cold power-up and HCI_Reset, no LE
// command sent); our program only tunes and arms it.
//
// One window (register values from chip/data/le-window-regs.h, which records their origins):
//   frequency register 0x3186A4 = (MHz - 2402) | 0x80   (btrad.rf.freq_reg, freq_reg_direct; the
//                                                       ROM's table 0x8A43C gives the same values)
//   whitening seed 0x318BF4 = channel index              (btrad.le.seed_reg)
//   synch_win 0x318B10 = window length in us             (btrad.le.synch_win_us)
//   0x318340 bit 0 cleared, 0x318AE0 = 1                 (btrad.le.task_ind, btrad.lcu.ae0)
//   phy_status bits 0-1 cleared (write 1)                (btrad.bcs.phy_status.w1c)
//   0x31400C = 8, slot 0x318024, ctrl0 0x318000, ctrl1 0x318018
//   wib_ctrl_reg 0x318B6C                                (btrad.le.ctrl_scan_base)
//     BSC_MODE_AA: | 0x8000, with wib_adv_acs 0x318BA8 = the AA written just before arming
//                  (btrad.le.ctrl_aa_en, btrad.le.adv_acs_reg; values from kaa[] below)
//   LCU command 0x318014 = 0x8000000F                    (btrad.lcu.cmd_reg, btrad.lcu.cmd_le_scan)
// ROM routines called: NONE.  Not 0x3FF10 (the LCU command routine), not the scan task
// (0x7D064 / 0x7CFE8 / 0x7CF64), not lm_getRawRssiWithTaskId 0x527B8 (we read the AGC register
// ourselves), no HCI handler.  No ROM data is read at run time.
//
// Never transmits: the only LCU command it writes is the passive-scan receive command (a
// constant here); it writes none of the TX registers (tx_pkt_info, wib_tx_pyld_info, tx_power,
// txPuCtrl, di_tmode_ctl; checked at build time by check-bt-notx.py), and it never clears
// phy_status TX_DONE, so a transmit would stay visible and is counted.  The UART writes go to the
// host-controller UART (btcpu.uart.data_reg), not the radio.
// RX buffer reads are word loads only (byte loads from it fault the core: btrad.le.rx_buf).
#include "bt-scan.h"
#include "data/le-window-regs.h"
#include "device-facts.h"

typedef unsigned int u32;
typedef unsigned char u8;

#define REG(a)  (*(volatile u32 *)(a))
#define AREA    ((volatile u32 *)BSC_AREA)
#define REC(k)  ((volatile u32 *)(BSC_REC + BSC_REC_LEN * (k)))
#define ADV(k)  ((volatile u32 *)(BSC_ADV + BSC_ADV_LEN * (k)))
#define LOG(k)  (*(volatile u32 *)(BSC_LOG + BSC_LOG_LEN * (k)))

#define LEN_MAX     37u             // btrad.le.hdr_length: legacy advertising PDUs carry <= 37 bytes
#define WIN_SLACK   2000u           // our choice: poll this many us past the window before giving up
#define TXWAIT_US   100000u         // our choice: give up on one UART byte after this (115200: 87 us/byte).
                                    // The host's RTS stalls us while it prints; R9's first run lost dump
                                    // bytes with 5 ms here (R9-20261125-062214)
#define SCAN_CMD    (DF_BTRAD_LCU_CMD_GO | DF_BTRAD_LCU_CMD_LE_SCAN)   // ROM 0x3FFD8: 0x8000000F
#define AA_BYTES    6u              // btrad.le.adva_position: AdvA = payload bytes 0-5

_Static_assert(SCAN_CMD == LEW_CMD_PASSIVE, "passive command");

// channel 37/38/39: frequency register value from the channel's MHz (Core Vol 6 Part B 1.4.1)
#define FREQ(mhz)   (((mhz) - DF_BTRAD_CH37_MHZ) | DF_BTRAD_FREQ_REG_DIRECT)
_Static_assert(FREQ(DF_BTRAD_CH37_MHZ) == DF_BTRAD_FREQ_CH37, "ch37");
_Static_assert(FREQ(DF_BTRAD_CH38_MHZ) == DF_BTRAD_FREQ_CH38, "ch38");
_Static_assert(FREQ(DF_BTRAD_CH39_MHZ) == DF_BTRAD_FREQ_CH39, "ch39");
static const u32 ch_freq[3] = { FREQ(DF_BTRAD_CH37_MHZ), FREQ(DF_BTRAD_CH38_MHZ), FREQ(DF_BTRAD_CH39_MHZ) };

// R11: the access-address constants, BSC_K_OFF bytes into our image (chip/bt-scan.ld asserts it) so the
// host prints the values from the image it loads.  volatile: the code reads them from here at run time.
//   register   wib_adv_acs 0x318BA8 (btrad.le.adv_acs_reg: R10 found it is the word the receiver
//              compares once wib_ctrl_reg bit 15 is set; the ROM's programmable-AA path ROM
//              0x7F5CE-0x7F5D2 stores [0x203474] there)
//   AA         0x8E89BED6 (btrad.le.adv_aa: Core Vol 6 Part B 2.1.2; also ROM data 0x8EF6A, which
//              boot decompresses to RAM 0x203474: R10 gen-r10-rom.py)
//   wrong AA   0x71764129 (our choice: the complement, a legal AA)
//   enable     wib_ctrl_reg bit 15 (btrad.le.ctrl_aa_en: R10, ROM 0x7F5B6-0x7F5C0)
__attribute__((section(".aaconst"), used)) const volatile u32 bsc_kaa[BSC_K_N] = {
    [BSC_K_W_MAGIC] = BSC_K_MAGIC,
    [BSC_K_W_REG]   = DF_BTRAD_LE_ADV_ACS_REG,
    [BSC_K_W_AA]    = DF_BTRAD_ADV_AA,
    [BSC_K_W_WRONG] = BSC_AA_WRONG,
    [BSC_K_W_EN]    = DF_BTRAD_LE_CTRL_AA_EN,
};
#define AA_REG  REG(bsc_kaa[BSC_K_W_REG])

// timer1: 32-bit down counter at 1 MHz (btcpu.timer.timer1_value: R5)
static inline u32 now(void) { return REG(DF_BTCPU_TIMER1_VALUE); }
static inline u32 since(u32 t0) { return t0 - now(); }

// ------------------------------------------------ UART frames (btcpu.uart.data_reg, lsr_tx_room)

static void uart_put(u32 b) {
    u32 t0 = now();
    while(!(REG(DF_BTCPU_UART_LSR) & DF_BTCPU_UART_LSR_TX_ROOM))
        if(since(t0) > TXWAIT_US) {
            AREA[BSC_W_TXWAIT_TO]++;
            break;
        }
    REG(DF_BTCPU_UART_DATA) = b & 0xFF;
}

#define fr_sum AREA[BSC_W_FRSUM]     // no .bss: the running frame sum lives in the area
static void fr_byte(u32 b) {
    fr_sum += b & 0xFF;
    uart_put(b);
}
static void fr_u32(u32 v) {
    for(u32 k = 0; k < 4; k++)
        fr_byte(v >> (8 * k));
}
static void fr_begin(u32 len, u32 type) {
    uart_put(DF_BTHCI_H4_EVT);
    uart_put(0xFF);                 // vendor event code
    uart_put(len);
    fr_sum = 0;
    fr_byte(BSC_FR_TAG0);
    fr_byte(BSC_FR_TAG1);
    fr_byte(type);
}
static void fr_end(void) { uart_put((0x100 - (fr_sum & 0xFF)) & 0xFF); }

static void status_frame(u32 seq) {
    fr_begin(BSC_FR_STATUS_LEN, BSC_FR_STATUS);
    fr_byte(seq);
    fr_byte(seq >> 8);
    fr_u32(AREA[BSC_W_PASS]);
    fr_u32(now());
    fr_end();
}

// ------------------------------------------------ CRC-24

// LE CRC-24, one octet in air order (LSB first) (btrad.le.crc_poly, btrad.le.crc_bit_order); run
// over header + payload + the 3 received CRC bytes it leaves 0
static u32 crc24_byte(u32 r, u32 byte) {
    for(u32 j = 0; j < 8; j++) {
        u32 fb = ((r >> 23) ^ (byte >> j)) & 1;
        r = (r << 1) & 0xFFFFFF;
        if(fb)
            r ^= DF_BTRAD_CRC24_POLY;
    }
    return r;
}

// byte k of the RX buffer, by a word load (byte loads from it fault the core: btrad.le.rx_buf)
static inline u32 rxb(u32 k) { return (REG(DF_BTRAD_LE_RX_BUF + (k & ~3u)) >> (8 * (k & 3))) & 0xFF; }

// ------------------------------------------------ one window

static void arm(u32 ch, u32 win_us, u32 le_ctrl) {
    REG(DF_BTRAD_FREQ_REG) = ch_freq[ch];
    REG(DF_BTRAD_LE_SEED_REG) = 37 + ch;            // btrad.le.whiten_seed: the channel index
    REG(DF_BTRAD_SYNCH_WIN) = win_us;
    REG(DF_BTRAD_LE_TASK_IND) &= ~LEW_TASK_CLR;
    REG(DF_BTRAD_LCU_AE0) = LEW_AE0;
    REG(DF_BTRAD_PHY_STATUS) = DF_BTRAD_PHY_RX_DONE | DF_BTRAD_PHY_RX_HDR_DONE;
    REG(DF_BTRAD_BCS_INT_STATUS) = LEW_INT_ACK;
    REG(DF_BTRAD_LCU_SLOT_REG) = LEW_SLOT;
    REG(DF_BTRAD_LCU_CTRL0) = LEW_CTRL0;
    REG(DF_BTRAD_LCU_CTRL1) = LEW_CTRL1;
    REG(DF_BTRAD_LE_CTRL) = le_ctrl;
    REG(DF_BTRAD_LCU_CMD_REG) = SCAN_CMD;
}

// arm one window and poll it to its end (RX done, or the window plus WIN_SLACK); phy_status at the end
static u32 run_window(u32 ch, u32 win_us, u32 le_ctrl) {
    arm(ch, win_us, le_ctrl);
    AREA[BSC_W_CTRL_OR] |= REG(DF_BTRAD_LE_CTRL);
    u32 ta = now(), phy;
    while(1) {
        phy = REG(DF_BTRAD_PHY_STATUS);
        if(phy & DF_BTRAD_PHY_RX_DONE)
            break;
        if(since(ta) > win_us + WIN_SLACK)
            break;
    }
    return phy;
}

// ------------------------------------------------ the table

// count a CRC-passing packet with an AdvA (payload bytes 0-5, type = TxAdd) into the table.
// Returns 1 if counted.
static u32 adv_add(u32 hdr, u32 ch, u32 agc) {
    u32 hdr0 = hdr & 0xFF, pdu = hdr0 & DF_BTRAD_HDR_PDU_TYPE_MASK, typ = (hdr0 & DF_BTRAD_HDR_TXADD) != 0;
    if(pdu == DF_BTRAD_PDU_SCAN_REQ || pdu == DF_BTRAD_PDU_CONNECT_IND || pdu > DF_BTRAD_PDU_ADV_SCAN_IND)
        return 0;                                   // no AdvA in the first 6 bytes
    u32 w0 = rxb(0) | rxb(1) << 8 | rxb(2) << 16 | rxb(3) << 24, w1 = rxb(4) | rxb(5) << 8 | typ << 16;
    u32 n = AREA[BSC_W_NADV], k;
    for(k = 0; k < n; k++)
        if(ADV(k)[BSC_A_ADDR0] == w0 && (ADV(k)[BSC_A_ADDR1] & 0xFFFFFF) == w1)
            break;
    u32 r = agc & 0xFF;
    if(k == n) {
        if(n == BSC_NADV) {
            AREA[BSC_W_ADV_OVER]++;
            return 0;
        }
        ADV(k)[BSC_A_ADDR0] = w0;
        ADV(k)[BSC_A_AGC] = r | r << 8;
        AREA[BSC_W_NADV] = n + 1;
    }
    volatile u32 *e = ADV(k);
    e[BSC_A_ADDR1] = w1 | pdu << 24;
    e[BSC_A_COUNT]++;
    e[BSC_A_CH37 + ch]++;
    e[BSC_A_AGCSUM] += (u32)(int)(signed char)r;
    u32 m = e[BSC_A_AGC], lo = m & 0xFF, hi = (m >> 8) & 0xFF;
    if(r < lo) lo = r;
    if(r > hi) hi = r;
    e[BSC_A_AGC] = lo | hi << 8;
    return 1;
}

// CRC-24 over header + len payload bytes + the 3 CRC bytes of the packet in the RX buffer: 1 if
// the residue is 0.  RX buffer layout (R7, btrad.le.rx_buf): payload from byte 0; the 3 CRC bytes
// follow at byte len when len % 4 <= 1, else from the next word boundary
static int crc_ok(u32 hdr) {
    u32 len = (hdr >> 8) & 0xFF;
    u32 coff = (len & 3) <= 1 ? len : (len + 3) & ~3u;
    u32 r = crc24_byte(AREA[BSC_W_CRCINIT] & 0xFFFFFF, hdr & 0xFF);
    r = crc24_byte(r, len);
    for(u32 k = 0; k < len; k++)
        r = crc24_byte(r, rxb(k));
    for(u32 k = 0; k < DF_BTRAD_CRC_LEN; k++)
        r = crc24_byte(r, rxb(coff + k));
    return r == 0;
}

// one packet has ended: check its CRC over header + len payload bytes + 3 CRC bytes (every
// packet, whatever its length), count it, maybe record it.  Returns the BSC_L_* flags.
static u32 take_packet(u32 win, u32 ch, u32 t, u32 phy, u32 rxst, u32 hdr) {
    u32 agc = REG(DF_BTRAD_AGC_STATUS);
    u32 len = (hdr >> 8) & 0xFF, lf = BSC_L_PKT;
    AREA[BSC_W_PKTS]++;
    AREA[BSC_W_CH_PKTS + ch]++;
    int ok = crc_ok(hdr);
    if(len > LEN_MAX) {
        lf |= BSC_L_LONG;
        AREA[BSC_W_LEN_BAD]++;
    }
    if(ok) {
        lf |= BSC_L_CRC_OK;
        AREA[BSC_W_PASS]++;                         // the packet counter
        AREA[BSC_W_CH_PASS + ch]++;
        if(!AREA[BSC_W_FIRST])
            AREA[BSC_W_FIRST] = t ? t : 1;
        if(ch == 0 && !AREA[BSC_W_FIRST37])
            AREA[BSC_W_FIRST37] = t ? t : 1;
        if(len >= AA_BYTES && len <= LEN_MAX && adv_add(hdr, ch, agc)) {
            lf |= BSC_L_TABLE;
            AREA[BSC_W_TABLED]++;
        }
    } else
        AREA[BSC_W_FAIL]++;
    u32 n = AREA[BSC_W_RECS];
    if(n < BSC_NREC) {
        volatile u32 *rc = REC(n);
        rc[BSC_R_RXST] = rxst;
        rc[BSC_R_PHY] = phy;
        rc[BSC_R_HDR] = hdr;
        rc[BSC_R_AGC] = agc;
        rc[BSC_R_T] = t;
        rc[BSC_R_INFO] = (win & 0xFFFFFF) | ch << 24 | (ok ? BSC_I_CRC_OK : 0) | (len <= LEN_MAX ? BSC_I_LEN_OK : 0);
        for(u32 k = 0; k < BSC_R_NPAY; k++)
            rc[BSC_R_PAY + k] = REG(DF_BTRAD_LE_RX_BUF + 4 * k);   // word loads only
        AREA[BSC_W_RECS] = n + 1;
    }
    return lf;
}

// BSC_MODE_DUMP status frame: also the TX_DONE window count and the window count
static void ustatus_frame(u32 seq) {
    fr_begin(BSC_FR_USTATUS_LEN, BSC_FR_USTATUS);
    fr_byte(seq);
    fr_byte(seq >> 8);
    fr_u32(AREA[BSC_W_PASS]);
    fr_u32(now());
    fr_u32(AREA[BSC_W_TXDONE]);
    fr_u32(AREA[BSC_W_WINDOWS]);
    fr_end();
}

// BSC_MODE_AA status frame: also the scan windows whose AA read-back did not match
static void vstatus_frame(u32 seq) {
    fr_begin(BSC_FR_VSTATUS_LEN, BSC_FR_VSTATUS);
    fr_byte(seq);
    fr_byte(seq >> 8);
    fr_u32(AREA[BSC_W_PASS]);
    fr_u32(now());
    fr_u32(AREA[BSC_W_TXDONE]);
    fr_u32(AREA[BSC_W_WINDOWS]);
    fr_u32(AREA[BSC_W_AA_MISM]);
    fr_end();
}

static void table_frames(void);

// BSC_MODE_DUMP: everything the host would otherwise read back with Read_RAM (which it can't while
// we run: btcpu.launch.blocks_rom): table, records, window log, area words; the 'E' frame last
static void dump_frames(u32 win) {
    AREA[BSC_W_DUMP_WIN] = win;
    u32 nrec = AREA[BSC_W_RECS];
    for(u32 k = 0; k < nrec; k++) {
        fr_begin(BSC_FR_REC_LEN, BSC_FR_REC);
        fr_byte(k);
        for(u32 j = 0; j < BSC_REC_LEN / 4; j++)
            fr_u32(REC(k)[j]);
        fr_end();
    }
    u32 nlog = win < BSC_NLOG ? win : BSC_NLOG;
    for(u32 k = 0; k < nlog; k += BSC_FR_LOG_MAXN) {
        u32 n = nlog - k < BSC_FR_LOG_MAXN ? nlog - k : BSC_FR_LOG_MAXN;
        fr_begin(BSC_FR_LOG_LEN(n), BSC_FR_LOG);
        fr_byte(k);
        fr_byte(k >> 8);
        fr_byte(n);
        for(u32 j = 0; j < n; j++)
            fr_u32(LOG(k + j));
        fr_end();
    }
    fr_begin(BSC_FR_AREA_LEN, BSC_FR_AREA);
    for(u32 j = BSC_W_RESULTS; j < BSC_W_END; j++)
        fr_u32(AREA[j]);
    fr_end();
    table_frames();                                 // 'T' per entry, then 'E'
}

static void table_frames(void) {
    u32 n = AREA[BSC_W_NADV];
    for(u32 k = 0; k < n; k++) {
        fr_begin(BSC_FR_TABLE_LEN, BSC_FR_TABLE);
        fr_byte(k);
        for(u32 j = 0; j < BSC_ADV_LEN / 4; j++)
            fr_u32(ADV(k)[j]);
        fr_end();
        AREA[BSC_W_TFRAMES]++;
    }
    fr_begin(BSC_FR_END_LEN, BSC_FR_END);
    fr_byte(n);
    fr_u32(AREA[BSC_W_PASS]);
    fr_u32(AREA[BSC_W_FAIL]);
    fr_u32(AREA[BSC_W_WINDOWS]);
    fr_end();
}

void bsc_main(void) {
    AREA[BSC_W_MAGIC] = BSC_MAGIC;
    u32 mode = AREA[BSC_W_MODE], ticks = AREA[BSC_W_TICKS], win_us = AREA[BSC_W_WIN_US];
    u32 fr_us = AREA[BSC_W_FRAME_US], win_to = win_us + WIN_SLACK;
    u32 t0 = now(), tf = t0, win = 0, ch = 0, seq = 0, dumped = 0;
    int aam = mode == BSC_MODE_AA, dumping = mode == BSC_MODE_DUMP || aam;
    int endless = mode == BSC_MODE_FOREVER || dumping;
    u32 le_ctrl = aam ? LEW_LE_CTRL | bsc_kaa[BSC_K_W_EN] : LEW_LE_CTRL, aa = bsc_kaa[BSC_K_W_AA];
    if(aam) {
        AREA[BSC_W_AA_COLD] = AA_REG;              // before any write
        // the controls: channel 39, the wrong AA first, then the AA; written before every window
        for(u32 ph = 0; ph < 2; ph++) {
            u32 v = ph ? aa : bsc_kaa[BSC_K_W_WRONG];
            volatile u32 *c = &AREA[ph ? BSC_W_AAR : BSC_W_AAW];
            AA_REG = v;
            c[BSC_AC_RB] = AA_REG;
            for(u32 k = 0; k < BSC_AA_CTRL_WIN; k++) {
                AA_REG = v;
                u32 phy = run_window(2, win_us, le_ctrl);
                c[BSC_AC_MISM] += AA_REG != v;
                AREA[BSC_W_PHY_OR] |= phy;
                if(phy & DF_BTRAD_PHY_TX_DONE) {
                    AREA[BSC_W_TXDONE]++;
                    AREA[BSC_W_AAC_TXDONE]++;
                }
                if((phy & DF_BTRAD_PHY_RX_DONE) && (phy & DF_BTRAD_PHY_RX_HDR_DONE)) {
                    c[BSC_AC_PKTS]++;
                    c[BSC_AC_PASS] += crc_ok(REG(DF_BTRAD_LE_RX_HDR) & 0xFFFF);
                } else if(phy & DF_BTRAD_PHY_RX_DONE)
                    c[BSC_AC_NOHDR]++;
                c[BSC_AC_WIN]++;
                if(since(tf) >= fr_us) {
                    tf -= fr_us;
                    vstatus_frame(seq++);
                    AREA[BSC_W_FRAMES] = seq;
                }
            }
        }
        fr_begin(BSC_FR_AA_LEN, BSC_FR_AA);
        for(u32 j = BSC_W_AA_COLD; j < BSC_W_AA_END; j++)
            fr_u32(AREA[j]);
        fr_end();
        t0 = now();                                 // the table's BSC_W_TICKS start here
    }
    while(endless || since(t0) < ticks) {
        if(win == BSC_NLOG) {
            AREA[BSC_W_LOG_FULL] = 1;
            if(!endless)                            // the counters must never cover more than the log
                break;
        }
        if(aam)
            AA_REG = aa;
        u32 phy = run_window(ch, win_us, le_ctrl), lf = 0;
        // RX done without a header: no packet
        int got = (phy & DF_BTRAD_PHY_RX_DONE) && (phy & DF_BTRAD_PHY_RX_HDR_DONE);
        u32 rxst = REG(DF_BTRAD_LE_RX_STATUS), hdr = REG(DF_BTRAD_LE_RX_HDR) & 0xFFFF;
        if(aam) {
            u32 rb = AA_REG;
            AREA[BSC_W_AA_LAST] = rb;
            if(rb != aa) {
                AREA[BSC_W_AA_MISM]++;
                lf |= BSC_L_AA_BAD;
            }
        }
        AREA[BSC_W_PHY_OR] |= phy;
        if(phy & DF_BTRAD_PHY_TX_DONE)
            AREA[BSC_W_TXDONE]++;
        AREA[BSC_W_CH_WIN + ch]++;
        if(got)
            lf |= take_packet(win, ch, since(t0), phy, rxst, hdr);
        else if(phy & DF_BTRAD_PHY_RX_DONE)
            AREA[BSC_W_WIN_NOHDR]++;
        else
            AREA[BSC_W_WIN_TO]++;
        if(win < BSC_NLOG)
            LOG(win) = (phy & 0xFF) | lf | ch << BSC_L_CH_SH | (got ? hdr : 0) << 16;
        win++;
        AREA[BSC_W_WINDOWS] = win;
        ch = ch == 2 ? 0 : ch + 1;                  // hop 37 -> 38 -> 39
        if(since(tf) >= fr_us) {
            tf -= fr_us;                            // down counter: the next frame time
            if(aam)
                vstatus_frame(seq++);
            else if(mode == BSC_MODE_DUMP)
                ustatus_frame(seq++);
            else
                status_frame(seq++);
            AREA[BSC_W_FRAMES] = seq;
        }
        if(dumping && !dumped && since(t0) >= ticks) {
            dumped = 1;                             // the window just logged has ended: a clean cut
            dump_frames(win);
            tf = now();                             // no burst of overdue status frames after it
        }
    }
    // let the last window run out before handing the radio back, then clear our RX bits
    u32 te = now();
    while(since(te) < win_to)
        ;
    REG(DF_BTRAD_PHY_STATUS) = DF_BTRAD_PHY_RX_DONE | DF_BTRAD_PHY_RX_HDR_DONE;
    AREA[BSC_W_ELAPSED] = since(t0);
    table_frames();
    AREA[BSC_W_DONE] = BSC_DONE;
}

// entry (first word of the image): call bsc_main and return to the ROM's Launch_RAM handler
__attribute__((naked, section(".entry"))) void bsc_entry(void) {
    __asm__ volatile(
        "push {r4, lr}\n"
        "bl   bsc_main\n"
        "pop  {r4, pc}\n");
}
