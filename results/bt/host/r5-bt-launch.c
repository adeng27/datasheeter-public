// R5: our code on the BT CPU.  Write_RAM an image, Launch_RAM it, read its results, a long run
// and return, bytes on the BT UART from our code.
//
// R3's power-off (BT_ON and WL_ON low 300 ms), RTS handshake and PL011 115200 8N1 RTS/CTS, then:
//   R5.no_patch        HCI_Reset; Read_Local_Name = "BCM43430A1"; Read_RAM of the patchram enable
//                      bitmap (16 bytes) all zero.  Also: Read_Local_Version (kept for later),
//                      CPUID, the patchram target table (q.btcpu.patchram_inactive_default) and a
//                      marker at 0x210000 across an HCI_Reset (btcpu.ram.load_zeroed).
//   R5.ram_rw          512-byte pattern at BTL_LOAD with Write_RAM (<= 251 data bytes each), read
//                      back with Read_RAM; every status 0.
//   (survey setup)     a block map of 0x217000-0x21FFFF as found; 0x5A fill of the free region
//                      0x217400-0x21CFFF and of the 0x21E000-0x21FFFF blocks that read all zero.
//   R5.ram_survey      the fill is unchanged after a 5 s passive scan (R4's parameters) and after
//                      the launches (apart from our image and area); changed ranges are printed.
//   R5.launch_return   image written and read back; area zeroed and read back zero (control);
//                      Launch_RAM(BTL_LOAD | 1) mode 1: magic, r0-r3, SP, LR, PRIMASK, CONTROL,
//                      IPSR, CPUID and 1 s of timer1/DWT samples; Command Complete status 0.
//   R5.rom_alive_after Read_Local_Version equal to before; image's first 64 bytes unchanged.
//   R5.long_run        mode 2 for 1 s of timer1 ticks (loop rate), then for 30 s; an HCI command
//                      sent 5 s into the 30 s run must not be answered before our code returns;
//                      watchdog registers read before and after; Write_Local_Name marker,
//                      image and HCI checked afterwards.  If the core reset, power-cycle, reload and
//                      repeat with the watchdog serviced (BTL_FLAG_WDOG).
//   R5.uart_out        mode 3: three 8-byte H4 0xFF events from our code, ~1 s apart, intact,
//                      in order, before Launch_RAM's Command Complete.
// Tail probe (btcpu.launch.thumb_forced): Launch_RAM(BTL_LOAD) with bit 0 clear, mode 1.
//
// Commands sent are printed as hex except the bulk Write_RAM/Read_RAM of the survey, which are
// summarised (count, statuses).  No command here advertises, scans actively, inquires, pages or
// connects; the only vendor commands are Write_RAM/Read_RAM/Launch_RAM, never at or above
// bthci.vnd.ram_eeprom_window, and no patch is loaded.  At the end BT_ON and WL_ON are left low.
#include "host.h"
#include "host-hw.h"
#include "host-pl011.h"
#include "host-lpo.h"
#include "device-facts.h"
#include "dtest.h"
#include "bt-launch.h"
#include "bt-launch-image.h"

#define BT_ON    HF_ZEROW_BT_ON_GPIO
#define WL_ON    HF_ZEROW_WL_ON_GPIO
#define CTS0     HF_PL011_CTS_GPIO
#define RTS0     HF_PL011_RTS_GPIO
#define TXD0     HF_PL011_TXD_GPIO
#define RXD0     HF_PL011_RXD_GPIO
#define BT_ON_LV DF_BTBRD_BT_REG_ON_ON_LEVEL

#define HOLD_US       (DF_BTBRD_POWER_OFF_HOLD_MS * 1000)
#define SETTLE_US     (DF_BTBRD_POWER_UP_SETTLE_MS * 1000)
#define RELEASE_TO_US 1000000
#define RTS_TO_US     1000000
#define PRE_US        50000
#define EVT_TO_US     2000000      // our choice: ordinary command
#define TX_TO_US      200000
#define LPO_WINDOW_US 100000

#define XFER          DF_BTCPU_RAM_XFER_MAX     // 251
#define EEPROM_BASE   DF_BTPATCH_WRITE_RAM_EEPROM_BASE
#define CAL_CYCLES    24000000u    // mode 1: ~1 s at btcpu.clock.cpu_rate
#define LONG_S        30           // rung: 30 s
#define PROBE_AT_US   5000000      // our choice: HCI probe 5 s into the long run
#define SCAN_US       5000000      // rung: R4-style 5 s passive scan
#define SCAN_IVL      0x0030       // R4: 30 ms, interval = window
#define FILL          0x5A
#define MARK0         0x210000u    // btcpu.load.cs340lx_load_addr / btcpu.ram.load_zeroed
#define ROM_SP_NEAR   0x21DB58u    // btcpu.ram.rom_process_stack
#define SP_TOL        0x200u       // our choice
#define LAUNCH_RET_LR 0x768CFu     // btcpu.launch.handler: blx r4 at 0x768CC returns to 0x768CE|1
#define CTRL_EXPECT   2u           // btcpu.launch.context: CONTROL = 2 (process stack)

// survey regions
#define MAP_LO   0x217000u
#define MAP_HI   0x220000u         // btcpu.ram.known_end
#define FREE_LO  DF_BTCPU_RAM_FREE_START
#define FREE_HI  0x21D000u         // btcpu.ram.free_region: to 0x21CFFF
#define TOP_LO   0x21E000u
#define TOP_HI   0x220000u
#define BLK      256u

static const char hx[] = "0123456789ABCDEF";
static unsigned entry_fsel[54];
static uint8_t rx[260];
static unsigned rx_code, rx_len;
static uint32_t rx_t;
static int quiet;                   // 1: don't print bulk commands / events

static unsigned line_err, stray, other_evts, n_cmds, n_cmds_ok, dropped;
static unsigned scan_reports;       // LE advertising report events seen

// vendor 0xFF events (our frames)
#define MAXFR 8
static uint8_t fr_b[MAXFR][16];
static unsigned fr_len[MAXFR], n_fr;
static uint32_t fr_t[MAXFR];

static void print_hex(const char *tag, const uint8_t *b, unsigned n) {
    for(unsigned k = 0; k < n; k += 16) {
        printk("NOTE   %s[%d]:", tag, k);
        for(unsigned j = k; j < k + 16 && j < n; j++)
            printk(" %c%c", hx[b[j] >> 4], hx[b[j] & 0xF]);
        printk("\n");
    }
}

static void pins_gpio(void) {
    host_gpio_write(RTS0, 1);
    host_gpio_write(TXD0, 1);
    host_gpio_fsel(RTS0, HW_GPIO_FSEL_OUTPUT);
    host_gpio_fsel(TXD0, HW_GPIO_FSEL_OUTPUT);
    host_gpio_fsel(CTS0, HW_GPIO_FSEL_INPUT);
    host_gpio_fsel(RXD0, HW_GPIO_FSEL_INPUT);
    host_gpio_pull(CTS0, HF_PL011_CTS_PULL);
    host_gpio_pull(RXD0, HF_PL011_RXD_PULL);
    host_gpio_pull(RTS0, HF_PL011_RTS_PULL);
    host_gpio_pull(TXD0, HF_PL011_TXD_PULL);
}

static void drive_out(unsigned pin, unsigned v) {
    host_gpio_write(pin, v);
    host_gpio_fsel(pin, HW_GPIO_FSEL_OUTPUT);
}

static uint32_t power_off(int *release_us) {
    drive_out(BT_ON, !BT_ON_LV);
    drive_out(WL_ON, 0);
    *release_us = T_WAIT_US(host_gpio_read(CTS0), RELEASE_TO_US);
    uint32_t low = 0, t0 = timer_get_usec();
    while(t_since(t0) < HOLD_US)
        low += !host_gpio_read(CTS0);
    return low;
}

static void lpo_note(const char *when) {
    host_lpo_state_t s;
    host_lpo_read(&s);
    host_edge_count_t e;
    host_gpio_count_edges(HOST_LPO_PIN, LPO_WINDOW_US, &e);
    t_note("LPO %s: CM_GP2CTL=%x CM_GP2DIV=%x GPIO43 fsel=%d running=%d; %d Hz", when, s.ctl,
           s.div, s.fsel, host_lpo_running(&s), host_edge_rate_hz(&e));
}

// read one whole event into rx[] within <to_us>.  1 = event, 0 = nothing, -1 = broken.
static int read_event(uint32_t to_us) {
    uint32_t t0 = timer_get_usec();
    while(1) {
        int w = host_pl011_getw(t_since(t0) < to_us ? 1000 : 0);
        if(w < 0) {
            if(t_since(t0) >= to_us)
                return 0;
            continue;
        }
        rx_t = timer_get_usec();
        if(w >> 8)
            line_err++;
        if((w & 0xFF) != DF_BTHCI_H4_EVT) {
            uint8_t b = (uint8_t)w;
            print_hex("rx stray", &b, 1);
            stray++;
            continue;
        }
        int code = host_pl011_getw(100000), len = code < 0 ? -1 : host_pl011_getw(100000);
        if(len < 0) {
            t_note("truncated event header");
            return -1;
        }
        rx_code = code & 0xFF;
        rx_len = len & 0xFF;
        unsigned i;
        for(i = 0; i < rx_len; i++) {
            int b = host_pl011_getw(100000);
            if(b < 0)
                break;
            if(b >> 8)
                line_err++;
            rx[i] = (uint8_t)b;
        }
        if(i != rx_len) {
            uint8_t hdr[3] = { DF_BTHCI_H4_EVT, (uint8_t)rx_code, (uint8_t)rx_len };
            print_hex("rx", hdr, 3);
            print_hex("rx+", rx, i);
            t_note("truncated event: %d of %d parameter bytes", i, rx_len);
            return -1;
        }
        return 1;
    }
}

static void print_event(const char *tag) {
    uint8_t hdr[3] = { DF_BTHCI_H4_EVT, (uint8_t)rx_code, (uint8_t)rx_len };
    print_hex(tag, hdr, 3);
    print_hex("rx+", rx, rx_len);
}

static void (*report_hook)(void);   // NULL in R5

// an event that is not the awaited completion: our 0xFF frames, advertising reports, others
static void side_event(void) {
    if(rx_code == 0xFF) {           // H4 vendor event: R5.uart_out frames from our program
        if(n_fr < MAXFR) {
            fr_b[n_fr][0] = DF_BTHCI_H4_EVT;
            fr_b[n_fr][1] = (uint8_t)rx_code;
            fr_b[n_fr][2] = (uint8_t)rx_len;
            for(unsigned k = 0; k < rx_len && k < 13; k++)
                fr_b[n_fr][3 + k] = rx[k];
            fr_len[n_fr] = 3 + (rx_len < 13 ? rx_len : 13);
            fr_t[n_fr] = rx_t;
        }
        n_fr++;
        print_event("rx vendor");
        return;
    }
    if(rx_code == DF_BTHCI_EVT_LE_META && rx_len >= 1 && rx[0] == DF_BTHCI_LE_SUBEVT_ADV_REPORT) {
        scan_reports++;
        if(report_hook)             // programs that #include this one (R6) collect the reports
            report_hook();
        if(scan_reports <= 3)
            print_event("rx report");
        return;
    }
    print_event("rx other");
    other_evts++;
}

// send one command; read events until its Command Complete.  Returns the status byte, or -1.
// The completion's parameters stay in rx[] (rx[4..] = return parameters after the status).
static uint32_t cmd_t_sent, cmd_t_done;
// programs that #include this one (R9) may check every command before it is sent; nonzero = refuse
static int (*tx_hook)(uint16_t op, const uint8_t *par, unsigned plen);   // NULL in R5-R8
static int hci_send(uint16_t op, const uint8_t *par, unsigned plen) {
    uint8_t h[4] = { DF_BTHCI_H4_CMD, op & 0xFF, op >> 8, (uint8_t)plen };
    if(tx_hook && tx_hook(op, par, plen)) {
        t_note("cmd %x (%d parameter bytes) refused by the program's command check", op, plen);
        return -1;
    }
    if(!quiet) {
        print_hex("tx", h, 4);
        if(plen)
            print_hex("tx+", par, plen);
    }
    n_cmds++;
    cmd_t_sent = timer_get_usec();
    unsigned n = host_pl011_write(h, 4, TX_TO_US);
    if(plen)
        n += host_pl011_write(par, plen, TX_TO_US);
    if(n != 4 + plen) {
        t_note("cmd %x: only %d of %d bytes sent", op, n, 4 + plen);
        return -1;
    }
    return 0;
}

static int hci_wait(uint16_t op, uint32_t to_us) {
    uint32_t t0 = timer_get_usec();
    while(t_since(t0) < to_us) {
        int r = read_event(to_us - t_since(t0) + 1);
        if(r < 0)
            return -1;
        if(r == 0)
            break;
        if(rx_code == DF_BTHCI_EVT_CMD_COMPLETE && rx_len >= 4 && (rx[1] | rx[2] << 8) == op) {
            cmd_t_done = rx_t;
            if(!quiet || rx[3])
                print_event("rx");
            n_cmds_ok++;
            return rx[3];
        }
        if(rx_code == DF_BTHCI_EVT_CMD_STATUS && rx_len >= 4 && (rx[2] | rx[3] << 8) == op) {
            print_event("rx");
            t_note("cmd %x: Command Status %x instead of Command Complete", op, rx[0]);
            n_cmds_ok++;
            return rx[0] ? rx[0] : 0x100;
        }
        side_event();
    }
    t_note("cmd %x: no Command Complete within %d us", op, to_us);
    return -1;
}

static int hci_cmd_to(uint16_t op, const uint8_t *par, unsigned plen, uint32_t to_us) {
    if(hci_send(op, par, plen) < 0)
        return -1;
    return hci_wait(op, to_us);
}

static int hci_cmd(uint16_t op, const uint8_t *par, unsigned plen) {
    return hci_cmd_to(op, par, plen, EVT_TO_US);
}

// ------------------------------------------------ vendor RAM access

static unsigned wr_cmds, wr_bad, rd_cmds, rd_bad, wr_max;

static void le_put32(uint8_t *p, uint32_t v) {
    p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24;
}
static uint32_t le_get32(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

// Write_RAM <n> bytes at <a> in chunks of at most XFER (btpatch.write_ram.param_layout:
// address u32 LE, then data).  1 if every chunk returned status 0.
static int write_ram(uint32_t a, const uint8_t *d, unsigned n) {
    if(a >= EEPROM_BASE || a + n > EEPROM_BASE || a + n < a) {   // bthci.vnd.ram_eeprom_window
        t_note("write_ram %x+%d refused: EEPROM window", a, n);
        return 0;
    }
    int ok = 1;
    uint8_t p[4 + XFER];
    for(unsigned off = 0; off < n; off += XFER) {
        unsigned c = n - off < XFER ? n - off : XFER;
        le_put32(p, a + off);
        memcpy(p + 4, d + off, c);
        int st = hci_cmd(DF_BTHCI_VOP_WRITE_RAM, p, 4 + c);
        wr_cmds++;
        if(c > wr_max)
            wr_max = c;
        if(st != 0) {
            wr_bad++;
            ok = 0;
            t_note("Write_RAM %x len %d: status %d", a + off, c, st);
            if(st < 0)
                return 0;
        }
    }
    return ok;
}

static int fill_ram(uint32_t a, uint8_t v, unsigned n) {
    static uint8_t b[XFER];
    memset(b, v, sizeof b);
    int ok = 1;
    for(unsigned off = 0; off < n; off += XFER)
        ok &= write_ram(a + off, b, n - off < XFER ? n - off : XFER);
    return ok;
}

// Read_RAM (bthci.vnd.read_ram.opcode: address u32 LE, length u8; returns status, data)
static int read_ram(uint32_t a, uint8_t *d, unsigned n) {
    int ok = 1;
    for(unsigned off = 0; off < n; off += XFER) {
        unsigned c = n - off < XFER ? n - off : XFER;
        uint8_t p[5];
        le_put32(p, a + off);
        p[4] = (uint8_t)c;
        int st = hci_cmd(DF_BTHCI_VOP_READ_RAM, p, 5);
        rd_cmds++;
        if(st != 0 || rx_len != 4 + c) {
            rd_bad++;
            t_note("Read_RAM %x len %d: status %d, %d parameter bytes", a + off, c, st, rx_len);
            if(st < 0)
                return 0;
            ok = 0;
            continue;
        }
        memcpy(d + off, rx + 4, c);
    }
    return ok;
}

static int read32(uint32_t a, uint32_t *v) {
    uint8_t b[4];
    *v = 0xDEADBEEF;
    if(!read_ram(a, b, 4))
        return 0;
    *v = le_get32(b);
    return 1;
}

// ------------------------------------------------ power, HCI basics

static int power_up(const char *what) {
    int release_us;
    t_note("%s: BT_ON -> %d (off), WL_ON -> 0, hold %d ms", what, !BT_ON_LV,
           DF_BTBRD_POWER_OFF_HOLD_MS);
    uint32_t off_low = power_off(&release_us);
    unsigned bt_off_rb = host_gpio_read(BT_ON);
    lpo_note("while off");
    uint32_t t0 = timer_get_usec(), settle_low = 0;
    host_gpio_write(BT_ON, BT_ON_LV);
    unsigned bt_on_rb = host_gpio_read(BT_ON), rts_rb = host_gpio_read(RTS0);
    while(t_since(t0) < SETTLE_US)
        settle_low += !host_gpio_read(CTS0);
    host_gpio_write(RTS0, 0);
    int t4 = T_WAIT_US(!host_gpio_read(CTS0), RTS_TO_US);
    unsigned wl_rb = host_gpio_read(WL_ON);
    t_note("%s: BT_ON lev %d during hold -> %d after rise; GPIO30 high %d us after off, low "
           "samples hold %d settle %d; GPIO31 rb %d; T4 %d us; WL_ON %d", what, bt_off_rb,
           bt_on_rb, release_us, off_low, settle_low, rts_rb, t4, wl_rb);
    int hs = release_us >= 0 && off_low == 0 && bt_off_rb == !BT_ON_LV && bt_on_rb == BT_ON_LV
             && rts_rb == 1 && settle_low == 0 && t4 >= 0 && wl_rb == 0;
    host_pl011_init(DF_BTHCI_UART_INIT_BAUD, HOST_PL011_FLOW);
    host_pl011_rx_clear();
    host_pl011_rsr_take();
    host_pl011_reset_counts();
    host_pl011_route_pins();
    uint32_t t1 = timer_get_usec();
    while(t_since(t1) < PRE_US)
        host_pl011_poll();
    unsigned npre = host_pl011_rx_avail();
    while(host_pl011_getw(0) >= 0)
        ;
    t_note("%s: %d unprompted bytes before the first command", what, npre);
    return hs;
}

static void uart_down(void) {
    line_err += host_pl011_rsr_take() != 0;
    const host_pl011_state_t *ps = host_pl011_state();
    for(int k = 0; k < 4; k++)
        line_err += ps->err_count[k];
    dropped += ps->rx_dropped;
    host_pl011_disable();
    pins_gpio();
}

static int read_version(uint8_t v[8]) {
    int st = hci_cmd(DF_BTHCI_OP_READ_LOCAL_VERSION, 0, 0);
    if(st != 0 || rx_len < 12)
        return 0;
    memcpy(v, rx + 4, 8);
    t_note("version: HCI %x rev %x LMP %x manufacturer %x subversion %x", v[0], v[1] | v[2] << 8,
           v[3], v[4] | v[5] << 8, v[6] | v[7] << 8);
    return 1;
}

// Read_Local_Name into <name> (NUL-terminated, at most 31 chars).  1 if status 0.
static int read_name(char *name) {
    int st = hci_cmd(DF_BTHCI_OP_READ_LOCAL_NAME, 0, 0);
    name[0] = 0;
    if(st != 0 || rx_len < 5)
        return 0;
    unsigned k;
    for(k = 0; k < 31 && 4 + k < rx_len && rx[4 + k]; k++)
        name[k] = (rx[4 + k] >= 0x20 && rx[4 + k] < 0x7F && rx[4 + k] != '%') ? rx[4 + k] : '.';
    name[k] = 0;
    return 1;
}

static int write_name(const char *s) {
    uint8_t p[248];
    memset(p, 0, sizeof p);
    memcpy(p, s, strlen(s));
    quiet = 1;
    int st = hci_cmd(DF_BTHCI_OP_WRITE_LOCAL_NAME, p, sizeof p);
    quiet = 0;
    t_note("Write_Local_Name \"%s\": status %d", s, st);
    return st == 0;
}

// R4-style passive scan of <us>: parameters (type 0x00), enable, listen, disable.
static int passive_scan(uint32_t us, int *st) {
    uint8_t p[7] = { DF_BTHCI_LE_SCAN_PASSIVE, SCAN_IVL & 0xFF, SCAN_IVL >> 8, SCAN_IVL & 0xFF,
                     SCAN_IVL >> 8, 0x00, 0x00 };
    if(p[0] != DF_BTHCI_LE_SCAN_PASSIVE)    // never anything but passive
        return 0;
    t_note("LE_Set_Scan_Parameters: LE_Scan_Type %x (passive), interval = window = %x", p[0],
           SCAN_IVL);
    scan_reports = 0;
    st[0] = hci_cmd(DF_BTHCI_OP_LE_SET_SCAN_PARAMS, p, 7);
    if(st[0] != 0)
        return 0;
    uint8_t en[2] = { 0x01, 0x00 }, dis[2] = { 0x00, 0x00 };
    st[1] = hci_cmd(DF_BTHCI_OP_LE_SET_SCAN_ENABLE, en, 2);
    if(st[1] != 0)
        return 0;
    uint32_t t0 = timer_get_usec();
    while(t_since(t0) < us) {
        int r = read_event(us - t_since(t0));
        if(r == 0)
            break;
        if(r > 0)
            side_event();
    }
    st[2] = hci_cmd(DF_BTHCI_OP_LE_SET_SCAN_ENABLE, dis, 2);
    uint32_t t1 = timer_get_usec();
    while(t_since(t1) < 500000) {
        int r = read_event(500000 - t_since(t1));
        if(r == 0)
            break;
        if(r > 0)
            side_event();
    }
    t_note("passive scan %d ms: params %d enable %d disable %d; %d advertising report events",
           us / 1000, st[0], st[1], st[2], scan_reports);
    return st[2] == 0;
}

// ------------------------------------------------ survey

#define MAPN ((MAP_HI - MAP_LO) / BLK)
static uint8_t snap[MAP_HI - MAP_LO];
static uint8_t filled[MAPN];        // 1: block filled with FILL
static char map_str[MAPN + 1];

static int in_excl(uint32_t a) {
    return (a >= BTL_LOAD && a < BTL_LOAD + BTL_IMG_MAX) || (a >= BTL_AREA && a < BTL_AREA + BTL_AREA_LEN);
}

static int snap_read(void) {
    quiet = 1;
    int ok = read_ram(MAP_LO, snap, sizeof snap);
    quiet = 0;
    return ok;
}

// map: '.' block all zero, 'F' all FILL, 'x' anything else
static void print_map(const char *what) {
    for(unsigned b = 0; b < MAPN; b++) {
        const uint8_t *p = snap + b * BLK;
        unsigned z = 0, f = 0;
        for(unsigned k = 0; k < BLK; k++) {
            z += !p[k];
            f += p[k] == FILL;
        }
        map_str[b] = z == BLK ? '.' : f == BLK ? 'F' : 'x';
    }
    map_str[MAPN] = 0;
    for(unsigned b = 0; b < MAPN; b += 48) {
        char line[49];
        unsigned k;
        for(k = 0; k < 48 && b + k < MAPN; k++)
            line[k] = map_str[b + k];
        line[k] = 0;
        t_note("map %s %x: %s", what, MAP_LO + b * BLK, line);
    }
}

// compare filled blocks with FILL, skipping our image and area if <excl>; print changed ranges.
static unsigned survey_diff(const char *what, int excl) {
    unsigned changed = 0, ranges = 0;
    uint32_t r0 = 0, rlast = 0;
    int in = 0;
    for(uint32_t i = 0; i < sizeof snap; i++) {
        uint32_t a = MAP_LO + i;
        int bad = filled[i / BLK] && !(excl && in_excl(a)) && snap[i] != FILL;
        if(bad) {
            changed++;
            if(!in || a != rlast + 1) {
                if(in) {
                    if(ranges <= 40)
                        t_note("survey %s: changed %x-%x", what, r0, rlast);
                }
                r0 = a;
                in = 1;
                ranges++;
            }
            rlast = a;
        }
    }
    if(in && ranges <= 40)
        t_note("survey %s: changed %x-%x", what, r0, rlast);
    t_note("survey %s: %d changed bytes in %d ranges (filled blocks, image/area %s)", what,
           changed, ranges, excl ? "excluded" : "included");
    return changed;
}

// ------------------------------------------------ launches

static uint32_t area[BTL_W_END];

static int area_read(void) {
    uint8_t b[BTL_W_END * 4];
    quiet = 1;
    int ok = read_ram(BTL_AREA, b, sizeof b);
    quiet = 0;
    for(unsigned k = 0; k < BTL_W_END; k++)
        area[k] = le_get32(b + 4 * k);
    return ok;
}

// zero the area, confirm its result words read zero, write the parameters.  1 if all ok.
static int area_setup(uint32_t mode, uint32_t cycles, uint32_t ticks, uint32_t flags, int *zero_ok) {
    quiet = 1;
    int ok = fill_ram(BTL_AREA, 0, BTL_AREA_LEN);
    quiet = 0;
    ok &= area_read();
    unsigned nz = 0;
    for(unsigned k = BTL_W_RESULTS; k < BTL_W_END; k++)
        nz += area[k] != 0;
    *zero_ok = ok && nz == 0;
    uint8_t p[16];
    le_put32(p, mode);
    le_put32(p + 4, cycles);
    le_put32(p + 8, ticks);
    le_put32(p + 12, flags);
    ok &= write_ram(BTL_AREA, p, 16);
    t_note("area set up: mode %d cycles %d ticks %d flags %d; result words zero before launch: %d "
           "(%d nonzero)", mode, cycles, ticks, flags, *zero_ok, nz);
    return ok;
}

static uint32_t launch_ms, launch_us, launch_t0;   // Launch_RAM sent -> its Command Complete
static int launch(uint32_t addr, uint32_t to_us) {
    uint8_t p[4];
    le_put32(p, addr);
    n_fr = 0;
    int st = hci_cmd_to(DF_BTHCI_VOP_LAUNCH_RAM, p, 4, to_us);
    launch_t0 = cmd_t_sent;
    launch_us = cmd_t_done - cmd_t_sent;
    launch_ms = launch_us / 1000;
    t_note("Launch_RAM %x: status %d after %d ms", addr, st, st < 0 ? -1 : (int)launch_ms);
    return st;
}

static uint8_t img_rb[BTL_IMG_MAX];
static int load_image(void) {
    if(bt_launch_bin_len > BTL_IMG_MAX) {
        t_note("image %d bytes exceeds BTL_IMG_MAX", bt_launch_bin_len);
        return 0;
    }
    quiet = 1;
    int ok = write_ram(BTL_LOAD, bt_launch_bin, bt_launch_bin_len);
    ok &= read_ram(BTL_LOAD, img_rb, bt_launch_bin_len);
    quiet = 0;
    int same = ok && !memcmp(img_rb, bt_launch_bin, bt_launch_bin_len);
    t_note("image: %d bytes at %x, written and read back identical: %d", bt_launch_bin_len,
           BTL_LOAD, same);
    return same;
}

static int image_intact(unsigned n) {
    quiet = 1;
    int ok = read_ram(BTL_LOAD, img_rb, n);
    quiet = 0;
    return ok && !memcmp(img_rb, bt_launch_bin, n);
}

static void wdog_regs(const char *when, uint32_t w[6]) {
    quiet = 1;
    for(int k = 0; k < 6; k++)
        read32(DF_BTCPU_WDOG_BASE + 4 * k, &w[k]);
    quiet = 0;
    t_note("watchdog %s: LOAD %x VALUE %x CONTROL %x INTCLR %x RIS %x MIS %x", when, w[0], w[1],
           w[2], w[3], w[4], w[5]);
}

// ------------------------------------------------ main

static uint8_t pat[512], pat_rb[512];

#ifndef R5_NO_MAIN
void notmain(void) {
    t_begin("R5");
    for(unsigned q = 0; q < 54; q++)
        entry_fsel[q] = host_gpio_fsel_get(q);
    t_note("entry: BT_ON fsel=%d lev=%d; WL_ON fsel=%d lev=%d", entry_fsel[BT_ON],
           host_gpio_read(BT_ON), entry_fsel[WL_ON], host_gpio_read(WL_ON));
    host_lpo_state_t ls;
    host_lpo_read(&ls);
    lpo_note("entry");
    if(!host_lpo_running(&ls)) {
        t_note("LPO was off: host_lpo_restore = %d", host_lpo_restore());
        lpo_note("after restore");
    }
    host_pl011_disable();
    pins_gpio();
    t_note("image: chip/bt-launch.c, %d bytes, load %x, area %x; no vendor patch is loaded in this "
           "program", bt_launch_bin_len, BTL_LOAD, BTL_AREA);

    int hs = power_up("power-up 1");
    t_check("R5.handshake", hs, "R1/R3 power-off and RTS handshake");

    // ------------------------------------------------ no_patch
    int st_reset = hs ? hci_cmd(DF_BTHCI_OP_RESET, 0, 0) : -1;
    uint8_t ver0[8], ver1[8];
    char name[32];
    int ver_ok = st_reset == 0 && read_version(ver0);
    int name_ok = st_reset == 0 && read_name(name);
    uint8_t bm[16];
    memset(bm, 0xEE, sizeof bm);
    int bm_ok = st_reset == 0 && read_ram(DF_BTCPU_PATCHRAM_ENABLE, bm, 16);
    int bm_rx_ok = bm_ok && rx_len == 4 + 16 && (rx[1] | rx[2] << 8) == DF_BTHCI_VOP_READ_RAM;
    unsigned bm_nz = 0;
    for(int k = 0; k < 16; k++)
        bm_nz += bm[k] != 0;
    print_hex("patchram enable bitmap", bm, 16);
    int name_is = name_ok && !strcmp(name, "BCM43430A1");
    t_note("Read_Local_Name \"%s\"; enable bitmap read %d, %d nonzero bytes", name, bm_ok, bm_nz);
    // target table (q.btcpu.patchram_inactive_default), CPUID
    uint8_t tt[64];
    int tt_ok = st_reset == 0 && read_ram(DF_BTCPU_PATCHRAM_TARGET_TABLE, tt, 64);
    if(tt_ok)
        print_hex("patchram target table", tt, 64);
    uint32_t cpuid = 0;
    int cpuid_ok = st_reset == 0 && read32(0xE000ED00u, &cpuid);
    t_note("CPUID (Read_RAM 0xE000ED00): %x (read %d)", cpuid, cpuid_ok);
    int no_patch = name_is && bm_ok && bm_nz == 0;
    t_check("R5.no_patch", no_patch, "name \"%s\", bitmap %d nonzero bytes", name, bm_nz);

    // marker at 0x210000 across HCI_Reset (btcpu.ram.load_zeroed)
    uint32_t m_before = 0, m_after = 0xDEADBEEF;
    uint8_t mk[4];
    le_put32(mk, 0xA5C3E10Fu);
    int mk_wr = st_reset == 0 && write_ram(MARK0, mk, 4) && read32(MARK0, &m_before);
    int st_reset_m = mk_wr ? hci_cmd(DF_BTHCI_OP_RESET, 0, 0) : -1;
    int mk_rd = st_reset_m == 0 && read32(MARK0, &m_after);
    t_note("marker at %x: %x written, %x read back, %x after HCI_Reset (status %d)", MARK0,
           0xA5C3E10Fu, m_before, m_after, st_reset_m);

    // ------------------------------------------------ ram_rw
    for(unsigned k = 0; k < sizeof pat; k++)
        pat[k] = (uint8_t)(k * 7 + (k >> 8) * 13 + 0x31);
    unsigned wr0 = wr_cmds, wb0 = wr_bad, rd0 = rd_cmds, rb0 = rd_bad;
    wr_max = 0;
    int rw_w = no_patch && write_ram(BTL_LOAD, pat, sizeof pat);
    int rw_r = rw_w && read_ram(BTL_LOAD, pat_rb, sizeof pat);
    int rw_same = rw_r && !memcmp(pat, pat_rb, sizeof pat);
    unsigned rw_wcmds = wr_cmds - wr0, rw_rcmds = rd_cmds - rd0;
    int rw_ok = rw_same && wr_bad == wb0 && rd_bad == rb0;
    t_check("R5.ram_rw", rw_ok, "512 bytes at %x: %d Write_RAM (max %d data bytes), %d Read_RAM, all "
            "status 0 %d, identical %d", BTL_LOAD, rw_wcmds, wr_max, rw_rcmds,
            wr_bad == wb0 && rd_bad == rb0, rw_same);

    // ------------------------------------------------ survey: map, fill, verify
    int map_ok = rw_ok && snap_read();
    if(map_ok)
        print_map("as found");
    unsigned nfill = 0, top_skip = 0;
    for(unsigned b = 0; b < MAPN; b++) {
        uint32_t a = MAP_LO + b * BLK;
        int z = 1;
        for(unsigned k = 0; k < BLK; k++)
            z &= !snap[b * BLK + k];
        filled[b] = (a >= FREE_LO && a < FREE_HI) || (a >= TOP_LO && a < TOP_HI && z);
        top_skip += a >= TOP_LO && a < TOP_HI && !z;
        nfill += filled[b];
    }
    t_note("survey: filling %d blocks of %d bytes with %x (free region all; top of RAM: blocks "
           "that read zero, %d nonzero blocks skipped)", nfill, BLK, FILL, top_skip);
    int fill_ok = map_ok;
    unsigned wf0 = wr_cmds;
    quiet = 1;
    for(unsigned b = 0; b < MAPN && fill_ok; b++)
        if(filled[b])
            fill_ok &= fill_ram(MAP_LO + b * BLK, FILL, BLK);
    quiet = 0;
    t_note("survey fill: %d Write_RAM, ok %d", wr_cmds - wf0, fill_ok);
    unsigned ch_fill = 0, ch_scan = 0, ch_long = 0;
    int v_ok = fill_ok && snap_read();
    if(v_ok)
        ch_fill = survey_diff("right after fill", 0);
    // 5 s passive scan (R4's parameters), then the survey
    int sst[3] = { -1, -1, -1 };
    int scan_ok = v_ok && passive_scan(SCAN_US, sst);
    unsigned survey_reports = scan_reports;
    int s1_ok = scan_ok && snap_read();
    if(s1_ok) {
        ch_scan = survey_diff("after 5 s scan", 0);
        print_map("after scan");
    }

    // ------------------------------------------------ launch_return
    int img_ok = s1_ok && load_image();
    int zero1 = 0, st_l1 = -1;
    int setup1 = img_ok && area_setup(BTL_MODE_CONTEXT, CAL_CYCLES, 0, 0, &zero1);
    if(setup1)
        st_l1 = launch(BTL_LOAD | 1, 5000000);
    uint32_t l1_ms = launch_ms, l1_us = launch_us;
    int rd1 = st_l1 == 0 && area_read();
    uint32_t *A = area;
    if(rd1) {
        t_note("mode 1 results: magic %x done %x r0 %x r1 %x r2 %x r3 %x", A[BTL_W_MAGIC],
               A[BTL_W_DONE], A[BTL_W_R0], A[BTL_W_R1], A[BTL_W_R2], A[BTL_W_R3]);
        t_note("mode 1 results: SP %x LR %x PRIMASK %x CONTROL %x IPSR %x CPUID %x", A[BTL_W_SP],
               A[BTL_W_LR], A[BTL_W_PRIMASK], A[BTL_W_CONTROL], A[BTL_W_IPSR], A[BTL_W_CPUID]);
        t_note("mode 1 results: DEMCR %x DWT_CTRL %x (as found); timer1 control %x load %x; "
               "WDOG value %x -> %x control %x", A[BTL_W_DEMCR0], A[BTL_W_DWTCTRL0],
               A[BTL_W_T1CTRL], A[BTL_W_T1LOAD], A[BTL_W_WD0], A[BTL_W_WD1], A[BTL_W_WDCTRL]);
        for(int k = 0; k < BTL_NSAMP; k += 4)
            t_note("mode 1 samples %d-%d: t1 %x %x %x %x  cyc %x %x %x %x", k, k + 3,
                   A[BTL_W_T1S + k], A[BTL_W_T1S + k + 1], A[BTL_W_T1S + k + 2],
                   A[BTL_W_T1S + k + 3], A[BTL_W_CYS + k], A[BTL_W_CYS + k + 1],
                   A[BTL_W_CYS + k + 2], A[BTL_W_CYS + k + 3]);
    }
    uint32_t r_sp = A[BTL_W_SP], r_lr = A[BTL_W_LR], r_pm = A[BTL_W_PRIMASK];
    uint32_t r_ctl = A[BTL_W_CONTROL], r_ipsr = A[BTL_W_IPSR], r_cpuid = A[BTL_W_CPUID];
    int magic1 = rd1 && A[BTL_W_MAGIC] == BTL_MAGIC && A[BTL_W_DONE] == BTL_DONE;
    // timer calibration: timer1 a down counter?  ticks and cycles across the spin vs the Pi clock
    uint32_t cyc_d = A[BTL_W_CYC1] - A[BTL_W_CYC0];
    uint32_t t1_d = A[BTL_W_T1FIRST] - A[BTL_W_T1LAST];        // down counter
    int t1_down = rd1, t1_moves = 0;
    for(int k = 1; k < BTL_NSAMP; k++) {
        t1_down &= A[BTL_W_T1S + k] < A[BTL_W_T1S + k - 1];
        t1_moves |= A[BTL_W_T1S + k] != A[BTL_W_T1S + k - 1];
    }
    // the host's Launch_RAM round trip minus ~1.5 ms of command and event bytes
    uint32_t host_us = l1_us > 1500 ? l1_us - 1500 : 1;
    uint32_t cyc_hz = (uint32_t)((uint64_t)cyc_d * 1000000 / host_us);
    uint32_t t1_hz = (uint32_t)((uint64_t)t1_d * 1000000 / host_us);
    t_note("calibration: spin %d DWT cycles, timer1 %x -> %x (%d ticks, down %d), host %d us: "
           "DWT %d Hz, timer1 %d Hz", cyc_d, A[BTL_W_T1FIRST], A[BTL_W_T1LAST], t1_d, t1_down,
           host_us, cyc_hz, t1_hz);
    t_result("dwt_hz", cyc_hz);
    t_result("timer1_hz", t1_hz);
    int sp_near = r_sp >= ROM_SP_NEAR - SP_TOL && r_sp <= ROM_SP_NEAR + SP_TOL;
    int ctx_ok = r_pm == 1 && r_ctl == CTRL_EXPECT && r_ipsr == 0;
    int lr_ok = r_lr == LAUNCH_RET_LR;
    t_check("R5.launch_return", st_l1 == 0 && magic1 && zero1, "Launch_RAM status %d, magic %d, "
            "result area zero before %d; SP %x LR %x PRIMASK %d CONTROL %d IPSR %d", st_l1, magic1,
            zero1, r_sp, r_lr, r_pm, r_ctl, r_ipsr);

    // ------------------------------------------------ rom_alive_after
    int ver_ok1 = st_l1 == 0 && read_version(ver1);
    int ver_same = ver_ok && ver_ok1 && !memcmp(ver0, ver1, 8);
    int img_same1 = st_l1 == 0 && image_intact(64);
    t_check("R5.rom_alive_after", ver_same && img_same1, "version equal %d, image's first 64 bytes "
            "unchanged %d", ver_same, img_same1);

    // ------------------------------------------------ long_run
    int marker_set = magic1 && write_name("R5-LONG-RUN");
    uint32_t wd_a[6] = { 0 }, wd_b[6] = { 0 }, wd_c[6] = { 0 };
    int long_ok = 0, attempts = 0, reset_seen = 0, probe_early = -1, wd_service = 0;
    uint32_t rate = 0, cnt_long = 0, long_ms = 0, ticks_1s = t1_hz, expect = 0;
    int dev_ppm = 0, img_after = 0, ver_after = 0, name_kept = 0;
    char name2[32];
    name2[0] = 0;
    while(magic1 && t1_down && t1_hz > 1000 && attempts < 2 && !long_ok) {
        attempts++;
        uint32_t flags = wd_service ? BTL_FLAG_WDOG : 0;
        // 1 s run: the loop rate
        int z;
        int st_s = -1;
        if(area_setup(BTL_MODE_SPIN, 0, ticks_1s, flags, &z))
            st_s = launch(BTL_LOAD | 1, 5000000);
        uint32_t s_ms = launch_ms;
        if(st_s != 0 || !area_read())
            break;
        uint32_t c1 = A[BTL_W_COUNT];
        rate = c1;                  // iterations in 1 s of timer1 ticks (ticks_1s = t1_hz)
        t_note("attempt %d, 1 s run: count %d, elapsed %d ticks, reloads %d, host %d ms, "
               "done %x; loop rate %d per s", attempts, c1, A[BTL_W_ELAPSED], A[BTL_W_RELOADS],
               s_ms, A[BTL_W_DONE], rate);
        // 30 s run, with an HCI probe 5 s in
        wdog_regs("before 30 s", wd_a);
        int st_lr = -1;
        if(!area_setup(BTL_MODE_SPIN, 0, ticks_1s * LONG_S, flags, &z))
            break;
        uint8_t lp[4];
        le_put32(lp, BTL_LOAD | 1);
        n_fr = 0;
        int sent = hci_send(DF_BTHCI_VOP_LAUNCH_RAM, lp, 4) == 0;
        uint32_t t_l = cmd_t_sent;
        // nothing may come back before our code returns: listen 5 s, then probe
        unsigned early = 0;
        while(sent && t_since(t_l) < PROBE_AT_US)
            if(host_pl011_getw(1000) >= 0)
                early++;
        uint32_t t_probe = timer_get_usec();
        uint8_t vh[4] = { DF_BTHCI_H4_CMD, DF_BTHCI_OP_READ_LOCAL_VERSION & 0xFF,
                          DF_BTHCI_OP_READ_LOCAL_VERSION >> 8, 0 };
        if(sent) {
            print_hex("tx (probe)", vh, 4);
            n_cmds++;
            host_pl011_write(vh, 4, TX_TO_US);
        }
        // wait for Launch_RAM's completion (up to 30 s + 15 s), then the probe's
        st_lr = sent ? hci_wait(DF_BTHCI_VOP_LAUNCH_RAM, (LONG_S + 15) * 1000000) : -1;
        uint32_t t_cc = cmd_t_done;
        long_ms = (t_cc - t_l) / 1000;
        int st_probe = st_lr == 0 ? hci_wait(DF_BTHCI_OP_READ_LOCAL_VERSION, EVT_TO_US) : -1;
        uint32_t t_pr = cmd_t_done;
        // the probe is answered only after our code returned (Launch CC first)
        probe_early = st_probe == 0 && (int32_t)(t_pr - t_cc) < 0;
        t_note("attempt %d, 30 s run: Launch_RAM status %d after %d ms; %d bytes in the first 5 s; "
               "probe sent at +%d ms answered status %d at +%d ms (Launch CC at +%d ms)", attempts,
               st_lr, long_ms, early, (t_probe - t_l) / 1000, st_probe, (t_pr - t_l) / 1000,
               long_ms);
        if(st_lr == 0 && area_read()) {
            cnt_long = A[BTL_W_COUNT];
            t_note("attempt %d, 30 s run: count %d, elapsed %d ticks, reloads %d, done %x, kicks "
                   "%d, WDOG value %x -> %x control %x", attempts, cnt_long, A[BTL_W_ELAPSED],
                   A[BTL_W_RELOADS], A[BTL_W_DONE], A[BTL_W_WDKICKS], A[BTL_W_WD0], A[BTL_W_WD1],
                   A[BTL_W_WDCTRL]);
        }
        wdog_regs("after 30 s", wd_b);
        expect = rate * LONG_S;
        dev_ppm = expect ? (int)(((int64_t)cnt_long - expect) * 1000000 / expect) : 0;
        img_after = image_intact(64);
        ver_after = read_version(ver1) && !memcmp(ver0, ver1, 8);
        name_kept = read_name(name2) && !strcmp(name2, "R5-LONG-RUN");
        int host_ok = long_ms >= LONG_S * 1000 - 300 && long_ms <= LONG_S * 1000 + 1500;
        t_note("attempt %d: counter %d vs %d expected (%d ppm), host %d ms, image intact %d, "
               "version same %d, name \"%s\" kept %d, early bytes %d", attempts, cnt_long, expect,
               dev_ppm, long_ms, img_after, ver_after, name2, name_kept, early);
        long_ok = st_lr == 0 && A[BTL_W_DONE] == BTL_DONE && dev_ppm > -20000 && dev_ppm < 20000
                  && host_ok && img_after && ver_after && name_kept && early == 0;
        if(!long_ok && (!img_after || !name_kept || st_lr != 0)) {
            reset_seen = 1;
            wd_service = 1;
            t_note("attempt %d: the BT core seems to have reset; power-cycling, reloading and "
                   "repeating with the watchdog serviced", attempts);
            uart_down();
            int z2;
            if(!power_up("power-up (long-run retry)") || hci_cmd(DF_BTHCI_OP_RESET, 0, 0) != 0
               || !load_image() || !area_setup(0, 0, 0, 0, &z2) || !write_name("R5-LONG-RUN"))
                break;
        } else
            break;
    }
    wdog_regs("end of long run", wd_c);
    t_check("R5.long_run", long_ok, "%d attempts, reset seen %d, watchdog serviced %d; counter %d "
            "vs %d (%d ppm); host %d ms; probe answered after return %d", attempts, reset_seen,
            wd_service, cnt_long, expect, dev_ppm, long_ms, probe_early == 0);
    t_result("long_run_ms", long_ms);
    t_result("long_run_count", cnt_long);
    t_result("loop_rate_per_s", rate);

    // survey after the launches
    int s2_ok = long_ok && !reset_seen && snap_read();
    if(s2_ok) {
        ch_long = survey_diff("after long run", 1);
        print_map("after long run");
    }
    t_check("R5.ram_survey", v_ok && s1_ok && s2_ok && ch_fill == 0 && ch_scan == 0 && ch_long == 0
            && survey_reports > 0, "changed bytes: after fill %d, after %d-report scan %d, after "
            "long run %d", ch_fill, survey_reports, ch_scan, ch_long);

    // ------------------------------------------------ uart_out
    int zero3 = 0, st_u = -1;
    if(long_ok && area_setup(BTL_MODE_UART, 0, ticks_1s, 0, &zero3))
        st_u = launch(BTL_LOAD | 1, 10000000);
    uint32_t t_ucc = cmd_t_done;
    int rd3 = st_u == 0 && area_read();
    static const uint8_t want[BTL_FRAME_LEN] = { 0x04, 0xFF, 0x05, 'R', '5', 0, 0xC3, 0x3C };
    unsigned fr_ok = 0;
    int gaps_ok = 1, before_cc = 1;
    for(unsigned f = 0; f < n_fr && f < MAXFR; f++) {
        int good = fr_len[f] == BTL_FRAME_LEN;
        for(unsigned k = 0; good && k < BTL_FRAME_LEN; k++)
            good = fr_b[f][k] == (k == 5 ? f + 1 : want[k]);
        fr_ok += good;
        before_cc &= (int32_t)(t_ucc - fr_t[f]) > 0;
        int gap = f ? (int)(fr_t[f] - fr_t[f - 1]) / 1000 : 0;
        if(f && (gap < 900 || gap > 1100))
            gaps_ok = 0;
        t_note("frame %d: intact %d, at +%d ms after Launch_RAM sent, %d ms after the previous", f + 1,
               good, (fr_t[f] - launch_t0) / 1000, gap);
    }
    if(rd3) {
        t_note("mode 3: frames %d, TX-level waits timed out %d, longest wait %d cycles, LSR idle %x, "
               "TFL idle %x, frame start ticks %d %d %d", A[BTL_W_FRAMES], A[BTL_W_TXWAITTO],
               A[BTL_W_TXWAITMAX], A[BTL_W_LSRIDLE], A[BTL_W_TFLIDLE], A[BTL_W_FRAME_T],
               A[BTL_W_FRAME_T + 1], A[BTL_W_FRAME_T + 2]);
        print_hex("frame 1 LSR before each byte", (uint8_t *)&A[BTL_W_LSR_B], 8);
        print_hex("frame 1 LSR after each byte", (uint8_t *)&A[BTL_W_LSR_A], 8);
        print_hex("frame 1 TFL after each byte", (uint8_t *)&A[BTL_W_TFL_A], 8);
    }
    // copy what the facts need now: the tail probe below reuses the result area
    unsigned tx_to = rd3 ? A[BTL_W_TXWAITTO] : 99;
    uint32_t tfl_idle = A[BTL_W_TFLIDLE], lsr_idle = A[BTL_W_LSRIDLE];
    uint32_t tx_wait_max = A[BTL_W_TXWAITMAX];
    int tfl_moved = 0;
    for(int k = 0; rd3 && k < BTL_FRAME_LEN; k++)
        tfl_moved |= ((uint8_t *)&A[BTL_W_TFL_A])[k] != (tfl_idle & 0xFF);
    int uart_ok = st_u == 0 && n_fr == BTL_NFRAMES && fr_ok == BTL_NFRAMES && gaps_ok && before_cc
                  && tx_to == 0;
    t_check("R5.uart_out", uart_ok, "Launch_RAM %d after %d ms; %d frames, %d intact, gaps ok %d, "
            "all before Command Complete %d, TX-room waits timed out %d", st_u, launch_ms, n_fr,
            fr_ok, gaps_ok, before_cc, tx_to);

    // ------------------------------------------------ tail probe: bit 0 clear
    int zero4 = 0, st_e = -1, magic_e = 0;
    if(uart_ok && area_setup(BTL_MODE_CONTEXT, 240000, 0, 0, &zero4)) {
        t_note("tail probe: Launch_RAM with the even address %x (btcpu.launch.thumb_forced)", BTL_LOAD);
        st_e = launch(BTL_LOAD, 3000000);
        magic_e = st_e == 0 && area_read() && A[BTL_W_MAGIC] == BTL_MAGIC && A[BTL_W_DONE] == BTL_DONE;
        t_note("tail probe: status %d, ran %d, LR %x", st_e, magic_e, A[BTL_W_LR]);
    }
    uart_down();
    t_note("link: %d commands, %d completed; Write_RAM %d (%d bad), Read_RAM %d (%d bad); %d line "
           "errors, %d ring drops, %d stray bytes, %d other events", n_cmds, n_cmds_ok, wr_cmds,
           wr_bad, rd_cmds, rd_bad, line_err, dropped, stray, other_evts);
    int clean = !line_err && !dropped;

    // ------------------------------------------------ facts
    t_fact("btcpu.patchram.off_without_patch", "R5.no_patch", bm_nz == 0, bm_rx_ok && name_is,
           "nonzero=%d", bm_nz);
    t_fact("btcpu.patchram.enable_bitmap", "R5.no_patch", bm_nz == 0, 0, "nonzero=%d", bm_nz);
    t_note("btcpu.patchram.enable_bitmap is INCONCLUSIVE: 16 zero bytes are what the claim "
           "predicts with no patch, but nothing here shows these bits enable patch slots");
    t_fact("bthci.vnd.read_ram.opcode", "R5.no_patch", bm_rx_ok && rw_same, st_reset == 0 && rw_w,
           "%x", DF_BTHCI_VOP_READ_RAM);
    t_fact("btpatch.op.write_ram", "R5.ram_rw", rw_same && wr_bad == 0, rw_r, "%x",
           DF_BTHCI_VOP_WRITE_RAM);
    t_fact("btpatch.write_ram.param_layout", "R5.ram_rw", rw_same, rw_r, "addr=%x", BTL_LOAD);
    t_fact("btcpu.load.ram_xfer_max", "R5.ram_rw", rw_same && wr_max == XFER, rw_r, "%d", wr_max);
    t_fact("btcpu.ram.free_region", "R5.ram_survey", ch_fill == 0 && ch_scan == 0 && ch_long == 0,
           v_ok && s1_ok && s2_ok && survey_reports > 0, "changed=%d+%d+%d", ch_fill, ch_scan,
           ch_long);
    t_fact("bthci.vnd.launch_ram.opcode", "R5.launch_return", st_l1 == 0 && magic1, zero1, "%x",
           DF_BTHCI_VOP_LAUNCH_RAM);
    t_fact("btcpu.launch.handler", "R5.launch_return", lr_ok, magic1 && zero1, "lr=%x", r_lr);
    t_fact("btcpu.launch.context", "R5.launch_return", ctx_ok, magic1 && zero1,
           "primask=%d,control=%d,ipsr=%d", r_pm, r_ctl, r_ipsr);
    t_fact("btcpu.ram.rom_process_stack", "R5.launch_return", sp_near, magic1 && zero1, "sp=%x", r_sp);
    t_fact("btcpu.core.type", "R5.launch_return", r_cpuid == DF_BTCPU_CPUID && cpuid == DF_BTCPU_CPUID,
           magic1 && cpuid_ok, "cpuid=%x", r_cpuid);
    t_fact("btcpu.cpuid.value", "R5.launch_return", r_cpuid == DF_BTCPU_CPUID, magic1, "%x", r_cpuid);
    // Thumb code linked at BTL_LOAD ran and returned on a core whose CPUID is a Cortex-M3
    // (ARMv7-M, which has no ARM state)
    t_fact("btcpu.isa.thumb_only", "R5.launch_return", magic1 && r_cpuid == DF_BTCPU_CPUID,
           zero1, "ran=%d", magic1);
    t_fact("btcpu.launch.thumb_forced", "R5.launch_return", magic_e, st_e >= 0 && zero4,
           "even_ran=%d", magic_e);
    t_fact("btcpu.load.cs340lx_load_addr", "R5.launch_return", magic1, 0, "load=%x", BTL_LOAD);
    t_note("btcpu.load.cs340lx_load_addr is INCONCLUSIVE: R5 loads at %x, not 0x210000", BTL_LOAD);
    t_fact("btcpu.ram.load_zeroed", "R5.rom_alive_after", m_after == 0,
           mk_wr && mk_rd && m_before == 0xA5C3E10Fu, "after_reset=%x", m_after);
    t_fact("btcpu.launch.blocks_rom", "R5.long_run", long_ok && probe_early == 0 && ver_same,
           attempts > 0 && probe_early >= 0, "probe_early=%d,count=%d", probe_early, cnt_long);
    // watchdog: SP805 layout at the base reads back, VALUE moves while CONTROL enables it
    int wd_moving = wd_a[1] != wd_b[1], wd_en = (wd_a[2] & 1) != 0;
    t_fact("btcpu.wdog.base", "R5.long_run", wd_moving && wd_en, attempts > 0 && wd_en,
           "ctrl=%x,v=%x->%x", wd_a[2], wd_a[1], wd_b[1]);
    if(!wd_en)
        t_note("btcpu.wdog.base: WDOGCONTROL bit 0 clear, the watchdog is not running: INCONCLUSIVE");
    t_fact("btcpu.timer.base", "R5.long_run", t1_down && long_ok, rd1, "t1_hz=%d", t1_hz);
    t_fact("btcpu.timer.timer1_value", "R5.long_run", t1_down && long_ok, rd1, "t1_hz=%d", t1_hz);
    int cyc_in = cyc_hz > 22800000 && cyc_hz < 25200000;    // +-5 percent of 24 MHz
    t_fact("btcpu.clock.cpu_rate", "R5.launch_return", cyc_in, rd1 && cyc_d > 0 && l1_ms > 500,
           "%dHz", cyc_hz);
    t_fact("btcpu.dwt.cyccnt", "R5.launch_return", cyc_d > 0, rd1, "cycles=%d", cyc_d);
    t_fact("btcpu.uart.data_reg", "R5.uart_out", uart_ok, st_u == 0 && rd3 && clean, "frames=%d", fr_ok);
    t_fact("btcpu.uart.base", "R5.uart_out", uart_ok, st_u == 0 && rd3 && clean, "frames=%d", fr_ok);
    // LSR bit 3 as the TX-room flag: every wait ended on it (none timed out) and the frames
    // arrived intact; TFL as a live level: it should change while bytes are queued
    t_fact("btcpu.uart.lsr", "R5.uart_out", tx_to == 0 && fr_ok == BTL_NFRAMES, st_u == 0 && rd3,
           "lsr_idle=%x,timeouts=%d", lsr_idle, tx_to);
    t_fact("btcpu.uart.lsr_tx_room", "R5.uart_out", tx_to == 0 && fr_ok == BTL_NFRAMES,
           st_u == 0 && rd3, "timeouts=%d,maxwait=%d", tx_to, tx_wait_max);
    t_fact("btcpu.uart.tfl", "R5.uart_out", tfl_moved, st_u == 0 && rd3 && fr_ok == BTL_NFRAMES,
           "idle=%x,moved=%d", tfl_idle, tfl_moved);
    t_fact("bthci.vnd.ram_eeprom_window", "R5.ram_rw", 1, 0, "not_accessed");
    t_note("bthci.vnd.ram_eeprom_window is INCONCLUSIVE: nothing at or above 0xFF000000 is ever "
           "accessed (the host refuses it)");
    t_note("context: LR %x expected %x; SP %x (ROM process stack near %x); t1 moves %d", r_lr,
           LAUNCH_RET_LR, r_sp, ROM_SP_NEAR, t1_moves);

    // ------------------------------------------------ power down
    int rel;
    t_note("end: BT_ON -> %d, WL_ON -> 0", !BT_ON_LV);
    power_off(&rel);
    for(unsigned k = CTS0; k <= RXD0; k++)
        host_gpio_fsel(k, entry_fsel[k]);
    lpo_note("end");
    t_note("end: BT_ON lev=%d WL_ON lev=%d", host_gpio_read(BT_ON), host_gpio_read(WL_ON));
    t_end();
}
#endif
