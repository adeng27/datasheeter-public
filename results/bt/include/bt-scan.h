// R8/R9/R11: layout shared by our BT-CPU scanner (chip/bt-scan.c) and the host program.
//
// The image is linked at BSC_LOAD, written with Write_RAM and entered with Launch_RAM (called like
// a C function, PRIMASK = 1: btcpu.launch.context).  The host writes the parameter words, zeroes
// the result words, the advertiser table, the records and the window log, reads them back zero,
// then launches.  The program hops 37 -> 38 -> 39 one receive window at a time, checks every
// packet's CRC-24 itself, counts only CRC-passing packets into the table, sends a status frame on
// the BT UART every BSC_W_FRAME_US, and (mode BSC_MODE_TIMED) after BSC_W_TICKS sends the table as
// frames and returns.  In BSC_MODE_FOREVER it never returns: only a power-down stops it.
// All places are our choice inside btcpu.ram.free_region (0x217400-0x21CFFF), avoiding the block
// 0x218C00-0x218CFF R5 found nonzero at boot.
#ifndef BT_SCAN_H
#define BT_SCAN_H

#define BSC_AREA      0x217400u     // parameters + counters
#define BSC_AREA_LEN  0x200u
#define BSC_ADV       0x217600u     // advertiser table: BSC_NADV x BSC_ADV_LEN bytes
#define BSC_ADV_LEN   32u
#define BSC_NADV      48u           // 0x217600-0x217BFF
#define BSC_REC       0x217C00u     // full records of the first BSC_NREC packets (pass or fail)
#define BSC_REC_LEN   64u
#define BSC_NREC      16u           // 0x217C00-0x217FFF
#define BSC_LOAD      0x218000u     // image base
#define BSC_IMG_MAX   0xC00u        // must stay below 0x218C00
#define BSC_LOG       0x218D00u     // window log: 4 bytes per window
#define BSC_LOG_LEN   4u
#define BSC_NLOG      4288u         // (0x21D000 - 0x218D00) / 4
#define BSC_MAGIC     0x4E435338u   // "8SCN": the program ran
#define BSC_DONE      0x454E4F44u   // "DONE": it reached its return

#define BSC_MODE_TIMED   1u         // run BSC_W_TICKS, send the table as frames, return
#define BSC_MODE_FOREVER 2u         // run until powered down; status frames only
#define BSC_MODE_DUMP    3u         // R9: run until powered down; status frames 'U'; once BSC_W_TICKS
                                    // have passed, send the table, records, window log and area as
                                    // frames, then keep scanning
#define BSC_MODE_AA      4u         // R11: as BSC_MODE_DUMP, but every window matches the access
                                    // address in wib_adv_acs (wib_ctrl_reg | btrad.le.ctrl_aa_en), and
                                    // two channel-39 control phases come first: BSC_AA_CTRL_WIN windows
                                    // with BSC_AA_WRONG there, then as many with the advertising AA
                                    // (not tabled, not logged; counts in the area, an 'A' frame after).
                                    // Status frames are 'V'.  The table timer starts after the control.

// R11: the access-address constants sit in the image at BSC_K_OFF (just after the 8-byte entry), so
// the host prints the values our code uses from the image bytes it loads.  Words:
#define BSC_K_OFF     8u
#define BSC_K_MAGIC   0x4B414131u   // "1AAK"
#define BSC_K_W_MAGIC 0
#define BSC_K_W_REG   1             // the AA register: btrad.le.adv_acs_reg (wib_adv_acs, R10)
#define BSC_K_W_AA    2             // the advertising AA: btrad.le.adv_aa (Core Vol 6 Part B 2.1.2)
#define BSC_K_W_WRONG 3             // the control's wrong AA: BSC_AA_WRONG
#define BSC_K_W_EN    4             // wib_ctrl_reg bit that makes the receiver compare it: btrad.le.ctrl_aa_en
#define BSC_K_N       5
#define BSC_AA_WRONG  0x71764129u   // our choice: ~0x8E89BED6, a legal AA that gave 0 packets in R10
#define BSC_AA_CTRL_WIN 300u        // rung R11: windows per control phase

// window log entry (one u32 per window): phy_status at the end (bits 0-7) | BSC_L_* (bits 8-13)
// | rx_hdr low half (bits 16-31).  In BSC_MODE_TIMED the run stops (and says so) if the log fills,
// so the counters never cover more windows than the log; in BSC_MODE_FOREVER logging just stops.
#define BSC_L_PKT     (1u << 8)     // RX done with the RX header: a packet, CRC-checked
#define BSC_L_CRC_OK  (1u << 9)     // our CRC-24 residue was 0
#define BSC_L_LONG    (1u << 10)    // header length > 37 (checked all the same)
#define BSC_L_TABLE   (1u << 11)    // counted into the advertiser table
#define BSC_L_CH_SH   12            // bits 12-13: channel index 0/1/2 = 37/38/39
#define BSC_L_CH_MASK (3u << 12)
#define BSC_L_AA_BAD  (1u << 14)    // BSC_MODE_AA: the AA register read back != the AA at the window's end

// advertiser table entry (8 words)
#define BSC_A_ADDR0   0             // AdvA bytes 0-3 (air order, LSB first)
#define BSC_A_ADDR1   1             // AdvA bytes 4-5 | TxAdd << 16 | last PDU type << 24
#define BSC_A_COUNT   2             // CRC-passing packets
#define BSC_A_CH37    3             // per-channel counts
#define BSC_A_CH38    4
#define BSC_A_CH39    5
#define BSC_A_AGC     6             // raw AGC byte min (bits 0-7) | max (bits 8-15) (btrad.modem.agc_status)
#define BSC_A_AGCSUM  7             // sum of the sign-extended AGC bytes (mean = sum / count)

// record words (first BSC_NREC packets, for the host's independent CRC recompute)
#define BSC_R_RXST    0             // wib_pkt_log at packet end
#define BSC_R_PHY     1
#define BSC_R_HDR     2             // rx_hdr
#define BSC_R_AGC     3
#define BSC_R_T       4             // timer1 ticks since start
#define BSC_R_INFO    5             // window index (bits 0-23) | channel index << 24 | BSC_I_*
#define BSC_R_PAY     6             // 10 words of the RX buffer (word loads)
#define BSC_R_NPAY    10
#define BSC_I_CRC_OK  (1u << 31)
#define BSC_I_LEN_OK  (1u << 30)

// status / table frames on the BT UART: H4 vendor event 04 FF <len> 'R' '8' <type> ... <ck>,
// ck = two's complement of the sum of every parameter byte before it (parameters sum to 0 mod 256)
#define BSC_FR_TAG0   'R'
#define BSC_FR_TAG1   '8'
#define BSC_FR_STATUS 'S'           // 'S' seq(u16) pass_count(u32) timer1(u32) ck : 14 bytes
#define BSC_FR_TABLE  'T'           // 'T' index(u8) entry(32 bytes) ck : 37 bytes
#define BSC_FR_END    'E'           // 'E' nadv(u8) pass(u32) fail(u32) windows(u32) ck : 17 bytes
#define BSC_FR_STATUS_LEN 14u
#define BSC_FR_TABLE_LEN  37u
#define BSC_FR_END_LEN    17u
// BSC_MODE_DUMP only (R9):
#define BSC_FR_USTATUS 'U'          // 'U' seq(u16) pass(u32) timer1(u32) txdone(u32) windows(u32) ck : 22 bytes
#define BSC_FR_REC     'P'          // 'P' index(u8) record(64 bytes) ck : 69 bytes
#define BSC_FR_LOG     'L'          // 'L' first(u16) n(u8) n x log entry(u32) ck : 7 + 4n bytes
#define BSC_FR_AREA    'X'          // 'X' area words BSC_W_RESULTS..BSC_W_END-1 (u32 each) ck : 4 + 4 x 49 bytes
#define BSC_FR_USTATUS_LEN 22u
#define BSC_FR_REC_LEN     69u
#define BSC_FR_LOG_MAXN    56u
#define BSC_FR_LOG_LEN(n)  (7u + 4u * (n))
#define BSC_FR_AREA_LEN    (4u + 4u * (BSC_W_END - BSC_W_RESULTS))
// BSC_MODE_AA only (R11):
#define BSC_FR_VSTATUS 'V'          // 'V' seq(u16) pass timer1 txdone windows aa_mismatch (u32 each) ck : 26 bytes
#define BSC_FR_AA      'A'          // 'A' area words BSC_W_AA_COLD..BSC_W_AA_END-1 (u32 each) ck : 4 + 4 x 14 bytes
#define BSC_FR_VSTATUS_LEN 26u
#define BSC_FR_AA_LEN      (4u + 4u * (BSC_W_AA_END - BSC_W_AA_COLD))

// area word offsets
#define BSC_W_MODE      0           // params (host writes)
#define BSC_W_TICKS     1           // BSC_MODE_TIMED: run time in timer1 ticks
#define BSC_W_WIN_US    2           // window length written to synch_win
#define BSC_W_FRAME_US  3           // status frame period
#define BSC_W_CRCINIT   4           // CRC-24 preset
#define BSC_W_FRSUM     15          // chip scratch: running frame checksum
#define BSC_W_RESULTS   16          // from here on: must read 0 before a launch
#define BSC_W_MAGIC     16
#define BSC_W_DONE      17
#define BSC_W_WINDOWS   18
#define BSC_W_PKTS      19          // packets (RX done with header)
#define BSC_W_PASS      20          // the packet counter: CRC-passing packets
#define BSC_W_FAIL      21
#define BSC_W_LEN_BAD   22
#define BSC_W_WIN_TO    23          // windows that timed out
#define BSC_W_WIN_NOHDR 24          // RX done without header
#define BSC_W_PHY_OR    25
#define BSC_W_TXDONE    26          // windows whose phy_status had TX_DONE
#define BSC_W_NADV      27
#define BSC_W_ADV_OVER  28          // table-eligible packets that found no free entry
#define BSC_W_TABLED    29          // packets counted into the table
#define BSC_W_RECS      30
#define BSC_W_LOG_FULL  31
#define BSC_W_ELAPSED   32
#define BSC_W_FRAMES    33          // status frames sent
#define BSC_W_FIRST37   34          // ticks from start to the first CRC-passing packet on ch 37 (0: none)
#define BSC_W_FIRST     35          // ticks to the first CRC-passing packet on any channel
#define BSC_W_TXWAIT_TO 36          // UART TX-room waits that timed out
#define BSC_W_CH_WIN    37          // 3 words: windows per channel
#define BSC_W_CH_PASS   40          // 3 words: CRC passes per channel
#define BSC_W_CH_PKTS   43          // 3 words: packets per channel
#define BSC_W_TFRAMES   46          // table frames sent
#define BSC_W_DUMP_WIN  47          // BSC_MODE_DUMP: windows when the dump began (0: not yet)
// BSC_MODE_AA (R11)
#define BSC_W_AA_COLD   48          // the AA register at entry, before any write (its cold-start value)
#define BSC_W_CTRL_OR   49          // OR of wib_ctrl_reg read right after each window's command
#define BSC_W_AAW       50          // 6 words: the wrong-AA control phase (BSC_AC_*)
#define BSC_W_AAR       56          // 6 words: the AA control phase that follows it
#define BSC_W_AA_END    62          // end of the words the 'A' frame carries
#define BSC_W_AA_MISM   62          // scan windows whose AA register read back != the AA at the end
#define BSC_W_AA_LAST   63          // the AA register read back at the end of the last scan window
#define BSC_W_AAC_TXDONE 64         // control windows whose phy_status had TX_DONE (also in BSC_W_TXDONE)
#define BSC_W_END       65
#define BSC_AC_RB       0           // control phase: the AA register read back after the phase's first write
#define BSC_AC_WIN      1           // windows
#define BSC_AC_PKTS     2           // packets (RX done with header)
#define BSC_AC_PASS     3           // CRC-passing packets
#define BSC_AC_MISM     4           // windows whose read-back at the end != the phase's value
#define BSC_AC_NOHDR    5           // windows that ended RX done without a header

#endif
