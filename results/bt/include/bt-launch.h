// R5: layout shared by the BT-CPU program (chip/bt-launch.c) and the host (tests/r5-bt-launch.c).
//
// The image is linked at BTL_LOAD and entered through Launch_RAM (bthci.vnd.launch_ram.opcode),
// which calls it like a C function on the ROM's process stack with PRIMASK = 1
// (btcpu.launch.context).  The host writes the parameter words, the program writes the result
// words and returns.  Both places are our choice inside btcpu.ram.free_region (0x217400-0x21CFFF),
// away from 0x210000, which the ROM zeroes on HCI_Reset (btcpu.ram.load_zeroed), and from the
// ROM's HCI buffers at 0x211000-0x217400 (btcpu.ram.hci_buffers).
#ifndef BT_LAUNCH_H
#define BT_LAUNCH_H

#define BTL_LOAD      0x218000u     // image base (our choice)
#define BTL_IMG_MAX   0x800u        // image must fit below BTL_LOAD + this
#define BTL_AREA      0x21A000u     // parameters + results (our choice)
#define BTL_AREA_LEN  1024u
#define BTL_MAGIC     0x52354C21u   // "!L5R": the program ran
#define BTL_DONE      0x454E4F44u   // "DONE": the program reached its return

// modes
#define BTL_MODE_CONTEXT 1          // record entry context, spin arg_cycles DWT cycles sampling timer1
#define BTL_MODE_SPIN    2          // count loop iterations until arg_ticks timer1 ticks have passed
#define BTL_MODE_UART    3          // one 8-byte H4 0xFF event per arg_ticks timer1 ticks, 3 of them
#define BTL_MODE_BURST   4          // experiment: one BTL_BURST_LEN-byte H4 0xFF event with no waits,
                                    // LSR/TFL after each write and BTL_NDRAIN samples while it drains

#define BTL_FLAG_WDOG    1u         // service the watchdog while spinning (only if a run reset)

#define BTL_NSAMP        16         // timer1 / DWT sample pairs in mode 1
#define BTL_FRAME_LEN    8          // H4 indicator, event code 0xFF, length 5, 5 payload bytes
#define BTL_NFRAMES      3
#define BTL_BURST_LEN    16         // H4 indicator, 0xFF, length 13, 13 payload bytes
#define BTL_NDRAIN       128
#define BTL_DRAIN_CYCLES 480        // ~20 us between drain samples at 24 MHz

// word offsets in the area; the asm entry stub stores r0-r3, sp and lr by these
#define BTL_W_MODE       0          // params (host writes)
#define BTL_W_CYCLES     1
#define BTL_W_TICKS      2
#define BTL_W_FLAGS      3
#define BTL_W_RESULTS    4          // first result word: everything from here must read 0 before a launch
#define BTL_W_R0         4
#define BTL_W_R1         5
#define BTL_W_R2         6
#define BTL_W_R3         7
#define BTL_W_SP         8          // SP at entry, before the stub's push
#define BTL_W_LR         9
#define BTL_W_MAGIC      10
#define BTL_W_PRIMASK    11
#define BTL_W_CONTROL    12
#define BTL_W_IPSR       13
#define BTL_W_DEMCR0     14         // DEMCR and DWT_CTRL as found
#define BTL_W_DWTCTRL0   15
#define BTL_W_CYC0       16
#define BTL_W_CYC1       17
#define BTL_W_T1CTRL     18
#define BTL_W_T1LOAD     19
#define BTL_W_T1FIRST    20
#define BTL_W_T1LAST     21
#define BTL_W_ELAPSED    22         // timer1 ticks accumulated by the program
#define BTL_W_COUNT      23         // loop counter (mode 2), written to RAM every iteration
#define BTL_W_RELOADS    24         // reloads / wraps seen by the tick accumulator
#define BTL_W_WD0        25         // WDOGVALUE at start / end, WDOGCONTROL
#define BTL_W_WD1        26
#define BTL_W_WDCTRL     27
#define BTL_W_WDKICKS    28
#define BTL_W_TXWAITTO   29         // bytes whose TX-level wait timed out (mode 3)
#define BTL_W_FRAMES     30
#define BTL_W_LSRIDLE    31
#define BTL_W_TFLIDLE    32
#define BTL_W_TXWAITMAX  33         // longest TX-level wait in DWT cycles
#define BTL_W_DONE       34
#define BTL_W_CPUID      35
#define BTL_W_LSR_B      36         // 8 bytes: LSR low byte before each byte of frame 1
#define BTL_W_LSR_A      38         // 8 bytes: LSR low byte right after each write of frame 1
#define BTL_W_TFL_A      40         // 8 bytes: TFL low byte right after each write of frame 1
#define BTL_W_FRAME_T    42         // 3 words: timer1 elapsed ticks when each frame started
#define BTL_W_T1S        48         // BTL_NSAMP words: timer1 samples (mode 1)
#define BTL_W_CYS        64         // BTL_NSAMP words: DWT samples at the same moments
#define BTL_W_BURST_W    80         // BTL_BURST_LEN u16: LSR low byte | TFL low byte << 8 after each write
#define BTL_W_DRAIN      88         // BTL_NDRAIN u16: the same, every BTL_DRAIN_CYCLES after the burst
#define BTL_W_END        152

#endif
