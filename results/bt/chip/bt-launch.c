// R5: our program on the Bluetooth CPU (btcpu.core.type: Cortex-M3, Thumb only).
//
// Linked at BTL_LOAD (chip/bt-launch.ld), written into RAM with Write_RAM and entered with
// Launch_RAM, which calls it like a C function with PRIMASK = 1 (btcpu.launch.context).  The
// host picks what it does through the parameter words of the area in include/bt-launch.h:
//   mode 1  record the entry registers, SP, PRIMASK, CONTROL, IPSR and CPUID, then spin
//           arg_cycles DWT cycles taking BTL_NSAMP timer1/DWT sample pairs (timer calibration)
//   mode 2  increment a RAM counter until arg_ticks timer1 ticks have passed (long run)
//   mode 3  write one 8-byte H4 vendor event (04 FF 05 'R' '5' seq C3 3C) to the BT UART data
//           register every arg_ticks timer1 ticks, 3 frames, waiting before each byte for LSR's
//           TX-room bit; return arg_ticks after the last frame
//   mode 4  (experiment) a 16-byte H4 vendor event written back to back, LSR/TFL sampled after
//           each write and while the FIFO drains
// and then returns to the ROM.  It calls no ROM routine and touches only: its own area, DWT
// (enables the cycle counter), timer1 and the watchdog (read; the watchdog is written only
// with BTL_FLAG_WDOG), and the BT UART data register (mode 3).  Nothing here can transmit
// over the radio: no radio, modem or baseband register is touched.
#include "bt-launch.h"
#include "device-facts.h"

typedef unsigned int u32;
typedef unsigned char u8;

#define REG(a)   (*(volatile u32 *)(a))
#define AREA     ((volatile u32 *)BTL_AREA)
#define AREA8(w) ((volatile u8 *)(BTL_AREA + 4 * (w)))

// btcpu.dwt.cyccnt: DWT_CTRL at CYCCNT - 4, DEMCR.TRCENA bit 24
#define DWT_CTRL   (DF_BTCPU_DWT_CYCCNT - 4)
#define DEMCR      0xE000EDFCu
#define TRCENA     (1u << 24)
#define CPUID      0xE000ED00u              // btcpu.cpuid.value
// btcpu.wdog.base: SP805-style WDOGLOAD +0, WDOGVALUE +4, WDOGCONTROL +8, WDOGINTCLR +0xC
#define WDOGLOAD   (DF_BTCPU_WDOG_BASE + 0x0)
#define WDOGVALUE  (DF_BTCPU_WDOG_BASE + 0x4)
#define WDOGCTRL   (DF_BTCPU_WDOG_BASE + 0x8)
#define WDOGINTCLR (DF_BTCPU_WDOG_BASE + 0xC)
#define WDOG_RELOAD 0x02DC6C00u             // btcpu.wdog.rom_kick: the ROM's own reload value
// btcpu.timer.timer1_control / timer1_value: load at control - 8
#define T1LOAD     (DF_BTCPU_TIMER1_CONTROL - 8)
#define T1CTRL_32BIT    (1u << 1)           // SP804 layout (assumed; R5 logs the control word)
#define T1CTRL_PERIODIC (1u << 6)

#define TXWAIT_CYCLES 24000u                // our choice: ~1 ms at btcpu.clock.cpu_rate (a byte
                                            // takes 87 us at 115200), then write anyway and count it

static inline u32 cyc(void) { return REG(DF_BTCPU_DWT_CYCCNT); }

// timer1 as a down counter (btre-fr-timer-h); width from its control word, reloads from LOAD
typedef struct { u32 mask, load, prev, elapsed, reloads; } ticks_t;

static void ticks_init(ticks_t *t) {
    u32 c = REG(DF_BTCPU_TIMER1_CONTROL);
    t->mask = (c & T1CTRL_32BIT) ? 0xFFFFFFFFu : 0xFFFFu;
    t->load = (c & T1CTRL_PERIODIC) ? (REG(T1LOAD) & t->mask) : 0;
    t->prev = REG(DF_BTCPU_TIMER1_VALUE) & t->mask;
    t->elapsed = 0;
    t->reloads = 0;
}

static u32 ticks_update(ticks_t *t) {
    u32 cur = REG(DF_BTCPU_TIMER1_VALUE) & t->mask;
    u32 d = (t->prev - cur) & t->mask;
    if(t->load && d > t->load) {            // reloaded from LOAD since the last sample
        d = (t->prev + t->load + 1 - cur) & t->mask;
        t->reloads++;
    } else if(cur > t->prev)
        t->reloads++;                       // wrapped through 0 (free-running)
    t->prev = cur;
    t->elapsed += d;
    return t->elapsed;
}

static void wdog_kick(void) {
    REG(WDOGLOAD) = WDOG_RELOAD;
    REG(WDOGINTCLR) = 1;
    AREA[BTL_W_WDKICKS]++;
}

static void mode_context(void) {
    u32 v;
    __asm__ volatile("mrs %0, primask" : "=r"(v));
    AREA[BTL_W_PRIMASK] = v;
    __asm__ volatile("mrs %0, control" : "=r"(v));
    AREA[BTL_W_CONTROL] = v;
    __asm__ volatile("mrs %0, ipsr" : "=r"(v));
    AREA[BTL_W_IPSR] = v;
    AREA[BTL_W_CPUID] = REG(CPUID);

    u32 n = AREA[BTL_W_CYCLES], step = n / BTL_NSAMP;
    u32 c0 = cyc();
    AREA[BTL_W_CYC0] = c0;
    AREA[BTL_W_T1FIRST] = REG(DF_BTCPU_TIMER1_VALUE);
    for(int k = 0; k < BTL_NSAMP; k++) {
        while(cyc() - c0 < step * (u32)k)
            ;
        AREA[BTL_W_T1S + k] = REG(DF_BTCPU_TIMER1_VALUE);
        AREA[BTL_W_CYS + k] = cyc();
    }
    while(cyc() - c0 < n)
        ;
    AREA[BTL_W_T1LAST] = REG(DF_BTCPU_TIMER1_VALUE);
    AREA[BTL_W_CYC1] = cyc();
}

static void mode_spin(void) {
    ticks_t t;
    u32 target = AREA[BTL_W_TICKS], kick_at = target / 64, count = 0;
    int kick = AREA[BTL_W_FLAGS] & BTL_FLAG_WDOG;
    AREA[BTL_W_CYC0] = cyc();
    ticks_init(&t);
    AREA[BTL_W_T1FIRST] = t.prev;
    while(ticks_update(&t) < target) {
        AREA[BTL_W_COUNT] = ++count;
        if(kick && t.elapsed >= kick_at) {
            wdog_kick();
            kick_at += target / 64;
        }
    }
    AREA[BTL_W_ELAPSED] = t.elapsed;
    AREA[BTL_W_RELOADS] = t.reloads;
    AREA[BTL_W_T1LAST] = t.prev;
    AREA[BTL_W_CYC1] = cyc();
}

// write one byte once LSR says the TX FIFO has room (btcpu.uart.lsr_tx_room), or after TXWAIT_CYCLES
static void uart_put(u8 b, int idx) {
    if(idx >= 0)
        AREA8(BTL_W_LSR_B)[idx] = (u8)REG(DF_BTCPU_UART_LSR);
    u32 c0 = cyc(), w;
    while(!(REG(DF_BTCPU_UART_LSR) & DF_BTCPU_UART_LSR_TX_ROOM) && cyc() - c0 < TXWAIT_CYCLES)
        ;
    w = cyc() - c0;
    if(w >= TXWAIT_CYCLES)
        AREA[BTL_W_TXWAITTO]++;
    if(w > AREA[BTL_W_TXWAITMAX])
        AREA[BTL_W_TXWAITMAX] = w;
    REG(DF_BTCPU_UART_DATA) = b;
    if(idx >= 0) {
        AREA8(BTL_W_LSR_A)[idx] = (u8)REG(DF_BTCPU_UART_LSR);
        AREA8(BTL_W_TFL_A)[idx] = (u8)REG(DF_BTCPU_UART_TFL);
    }
}

// experiment (mode 4): BTL_BURST_LEN bytes back to back, then watch LSR/TFL while the FIFO drains
static void mode_burst(void) {
    volatile unsigned short *w = (volatile unsigned short *)(BTL_AREA + 4 * BTL_W_BURST_W);
    volatile unsigned short *d = (volatile unsigned short *)(BTL_AREA + 4 * BTL_W_DRAIN);
    AREA[BTL_W_LSRIDLE] = REG(DF_BTCPU_UART_LSR);
    AREA[BTL_W_TFLIDLE] = REG(DF_BTCPU_UART_TFL);
    for(int k = 0; k < BTL_BURST_LEN; k++) {
        u8 b = k == 0 ? 0x04 : k == 1 ? 0xFF : k == 2 ? BTL_BURST_LEN - 3 : (u8)(0xB0 + k);
        REG(DF_BTCPU_UART_DATA) = b;
        w[k] = (unsigned short)((REG(DF_BTCPU_UART_LSR) & 0xFF) | (REG(DF_BTCPU_UART_TFL) & 0xFF) << 8);
    }
    u32 c0 = cyc();
    for(int k = 0; k < BTL_NDRAIN; k++) {
        while(cyc() - c0 < BTL_DRAIN_CYCLES * (u32)k)
            ;
        d[k] = (unsigned short)((REG(DF_BTCPU_UART_LSR) & 0xFF) | (REG(DF_BTCPU_UART_TFL) & 0xFF) << 8);
    }
    AREA[BTL_W_FRAMES] = 1;
}

static void mode_uart(void) {
    ticks_t t;
    u32 per = AREA[BTL_W_TICKS];
    AREA[BTL_W_LSRIDLE] = REG(DF_BTCPU_UART_LSR);
    AREA[BTL_W_TFLIDLE] = REG(DF_BTCPU_UART_TFL);
    AREA[BTL_W_CYC0] = cyc();
    ticks_init(&t);
    for(u32 f = 0; f < BTL_NFRAMES; f++) {
        while(ticks_update(&t) < f * per)
            ;
        AREA[BTL_W_FRAME_T + f] = t.elapsed;
        // H4 event indicator (bthci.h4.evt), vendor event 0xFF, 5 parameter bytes
        const u8 fr[BTL_FRAME_LEN] = { 0x04, 0xFF, 0x05, 'R', '5', (u8)(f + 1), 0xC3, 0x3C };
        for(int k = 0; k < BTL_FRAME_LEN; k++)
            uart_put(fr[k], f == 0 ? k : -1);
        AREA[BTL_W_FRAMES] = f + 1;
    }
    while(ticks_update(&t) < BTL_NFRAMES * per)
        ;
    AREA[BTL_W_ELAPSED] = t.elapsed;
    AREA[BTL_W_RELOADS] = t.reloads;
    AREA[BTL_W_CYC1] = cyc();
}

void btl_main(void) {
    AREA[BTL_W_MAGIC] = BTL_MAGIC;
    AREA[BTL_W_DEMCR0] = REG(DEMCR);
    AREA[BTL_W_DWTCTRL0] = REG(DWT_CTRL);
    REG(DEMCR) |= TRCENA;
    REG(DWT_CTRL) |= 1;                     // CYCCNTENA
    AREA[BTL_W_T1CTRL] = REG(DF_BTCPU_TIMER1_CONTROL);
    AREA[BTL_W_T1LOAD] = REG(T1LOAD);
    AREA[BTL_W_WD0] = REG(WDOGVALUE);
    AREA[BTL_W_WDCTRL] = REG(WDOGCTRL);
    switch(AREA[BTL_W_MODE]) {
    case BTL_MODE_CONTEXT: mode_context(); break;
    case BTL_MODE_SPIN:    mode_spin(); break;
    case BTL_MODE_UART:    mode_uart(); break;
    case BTL_MODE_BURST:   mode_burst(); break;
    default: break;
    }
    AREA[BTL_W_WD1] = REG(WDOGVALUE);
    AREA[BTL_W_DONE] = BTL_DONE;
}

#define S_(x) #x
#define S(x) S_(x)

// entry (first word of the image): store r0-r3, the entry SP and LR before any C code runs, call
// btl_main, return to the ROM's Launch_RAM handler.
__attribute__((naked, section(".entry"))) void btl_entry(void) {
    __asm__ volatile(
        "push {r4, lr}\n"
        "ldr  r4, =" S(BTL_AREA) "\n"
        "str  r0, [r4, #" S(BTL_W_R0) " * 4]\n"
        "str  r1, [r4, #" S(BTL_W_R1) " * 4]\n"
        "str  r2, [r4, #" S(BTL_W_R2) " * 4]\n"
        "str  r3, [r4, #" S(BTL_W_R3) " * 4]\n"
        "add  r0, sp, #8\n"
        "str  r0, [r4, #" S(BTL_W_SP) " * 4]\n"
        "ldr  r0, [sp, #4]\n"
        "str  r0, [r4, #" S(BTL_W_LR) " * 4]\n"
        "bl   btl_main\n"
        "pop  {r4, pc}\n"
        ".ltorg\n");
}
