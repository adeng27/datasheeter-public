// R11: the own-scan goal's full program with the access address ours: R9's program, where our code on
// the BT CPU writes 0x8E89BED6 to the AA register R10 identified (wib_adv_acs 0x318BA8, compared by the
// receiver once wib_ctrl_reg bit 15 is set) before every window, and runs a wrong-AA control in the
// same launch.
//
//   reference    R3's power-off (BT_ON and WL_ON low 300 ms), RTS handshake, PL011 115200 8N1
//                RTS/CTS, HCI_Reset, Read_Local_Name, R4's event masks and R4's 15 s passive scan
//                (LE_Scan_Type 0x00) on the unpatched ROM; its table and its three strongest
//                advertisers by mean RSSI
//   power_cycle  BT_ON and WL_ON low (read back), held 300 ms, BT_ON raised with the RTS handshake,
//                HCI_Reset, Read_Local_Name = BCM43430A1, patchram enable bitmap zero.  From here on
//                the command check (tx_hook) refuses any Write_RAM outside our image and table
//                regions and any Download_Minidriver (this program never sends one)
//   image        chip/bt-scan.c, built in this make: load address, size, SHA-256 (computed by the
//                build, and again here over the bytes sent), the longest run shared with the vendor
//                patch file (cmp-bt-hcd.py), the ROM routines it calls (none: every branch in its
//                listing stays in the image); written and read back
//   zeroed       area, table, records and window log zeroed with Write_RAM and read back zero
//   aa_control   BSC_MODE_AA: right after launch our program reads the AA register's cold-start
//                value, then runs 300 channel-39 windows with 0x71764129 in it and 300 with
//                0x8E89BED6 (read back at each phase start and at each window end), not tabled,
//                and sends the counts in an 'A' frame
//   table        then it hops 37/38/39 with 0x8E89BED6 written before every window and read back at
//                every window end, and never returns.  A status frame ('V') every 500 ms; 15 s after
//                the controls it sends records, window log, area words, table and an end frame, and
//                keeps scanning.  A Read_Local_Version sent 5 s in must stay unanswered
//   counter_halt two status frames after the table show the counter still growing; BT_ON and WL_ON
//                low (read back) with our code mid-scan; 3 s of raw listening (no valid frame);
//                power-up after the hold, the counter word before HCI_Reset, HCI_Reset (no launch),
//                two Read_RAMs of the counter word 1 s apart
// Commands: only those on the allow-list in cmd_check (Reset, Set_Event_Mask, LE_Set_Event_Mask,
// Read_Local_Name, Read_Local_Version, LE_Set_Scan_Parameters with type 0x00, LE_Set_Scan_Enable,
// Write_RAM, Read_RAM, Launch_RAM).  Nothing here advertises, scans actively, inquires, pages or
// connects; no vendor patch is loaded anywhere in this program.  At the end BT_ON and WL_ON are low.
#define R5_NO_MAIN
#include "r5-bt-launch.c"
#include "bt-scan.h"
#include "bt-scan-image.h"
#include "r8-notx.h"
#include "r9-hcd.h"
#include "r10-rom.h"

#define REF_US        15000000u    // rung: R4's 15 s scan
#define RUN_TICKS     15000000u    // rung: table after 15 s of our scan
#define WIN_US        20000u       // R8: window length
#define FRAME_US      500000u      // R8: a status frame every 500 ms
#define LAUNCH_TO_US  60000000u    // our choice: give up on the launch phase after this (controls
                                   // ~12 s + 15 s + dump)
#define R9_PROBE_US   5000000u     // our choice: the blocks_rom probe, 5 s into the launch
#define SILENT_US     3000000u     // rung: 3 s with no valid frame after the power-down
#define TX_PYLD_B84   (DF_BTRAD_LE_CTRL + 0x18)   // btrad.le.passive_tx_regs_zero: 0x318B84
#define CRC_WRONG     0x555554u    // R8: a wrong preset for the CRC control
#define CNT_ADDR      (BSC_AREA + 4 * BSC_W_PASS) // the packet counter word
#define NAMEMAX       24           // R4: name characters kept
#define AD_NAME_SHORT 0x08         // R4 (bthci.ad.local_name_types)
#define AD_NAME_FULL  0x09
#define REF_MAX       96           // R4: table size

// ------------------------------------------------ command check (every command this program sends)

static int locked;                  // 1 from the power cycle on: Write_RAM regions enforced
static unsigned c_refused, c_wr_out, c_minidrv, c_active, c_notallowed, c_scanparams, c_scanen;
static unsigned c_launch, c_wr, c_rd;

static int in_regions(uint32_t a, unsigned n) {
    uint32_t e = a + n;
    return (a >= BSC_AREA && e <= BSC_REC + BSC_NREC * BSC_REC_LEN) ||
           (a >= BSC_LOAD && e <= BSC_LOAD + BSC_IMG_MAX) ||
           (a >= BSC_LOG && e <= BSC_LOG + BSC_NLOG * BSC_LOG_LEN);
}

static int cmd_check(uint16_t op, const uint8_t *p, unsigned n) {
    switch(op) {
    case DF_BTHCI_OP_RESET: case DF_BTHCI_OP_SET_EVENT_MASK: case DF_BTHCI_OP_LE_SET_EVENT_MASK:
    case DF_BTHCI_OP_READ_LOCAL_NAME: case DF_BTHCI_OP_READ_LOCAL_VERSION:
        return 0;
    case DF_BTHCI_OP_LE_SET_SCAN_PARAMS:
        c_scanparams++;
        if(n < 1 || p[0] != DF_BTHCI_LE_SCAN_PASSIVE) {
            c_active++;
            c_refused++;
            return 1;
        }
        return 0;
    case DF_BTHCI_OP_LE_SET_SCAN_ENABLE:
        c_scanen++;
        return 0;
    case DF_BTHCI_VOP_READ_RAM:
        c_rd++;
        return 0;
    case DF_BTHCI_VOP_LAUNCH_RAM:
        c_launch++;
        return 0;
    case DF_BTHCI_VOP_WRITE_RAM: {
        c_wr++;
        uint32_t a = n >= 4 ? (uint32_t)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24) : 0;
        if(n < 4 || (locked && !in_regions(a, n - 4))) {
            c_wr_out++;
            c_refused++;
            return 1;
        }
        if(quiet)
            t_note("tx(bulk) Write_RAM %x len %d", a, n - 4);
        return 0;
    }
    case DF_BTHCI_VOP_DOWNLOAD_MINIDRIVER:
        c_minidrv++;
        c_refused++;
        return 1;
    default:
        c_notallowed++;
        c_refused++;
        return 1;
    }
}

// ------------------------------------------------ SHA-256 (FIPS 180-4) of the bytes we load

static const uint32_t sha_k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
    0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
    0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
    0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
    0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
    0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2 };
#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void sha_block(uint32_t h[8], const uint8_t *b) {
    uint32_t w[64], v[8];
    for(int i = 0; i < 16; i++)
        w[i] = (uint32_t)b[4 * i] << 24 | b[4 * i + 1] << 16 | b[4 * i + 2] << 8 | b[4 * i + 3];
    for(int i = 16; i < 64; i++) {
        uint32_t s0 = ROR(w[i - 15], 7) ^ ROR(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = ROR(w[i - 2], 17) ^ ROR(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    for(int i = 0; i < 8; i++)
        v[i] = h[i];
    for(int i = 0; i < 64; i++) {
        uint32_t S1 = ROR(v[4], 6) ^ ROR(v[4], 11) ^ ROR(v[4], 25), ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
        uint32_t t1 = v[7] + S1 + ch + sha_k[i] + w[i];
        uint32_t S0 = ROR(v[0], 2) ^ ROR(v[0], 13) ^ ROR(v[0], 22), mj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
        for(int j = 7; j > 0; j--)
            v[j] = v[j - 1];
        v[4] += t1;
        v[0] = t1 + S0 + mj;
    }
    for(int i = 0; i < 8; i++)
        h[i] += v[i];
}

static void sha256_hex(const uint8_t *d, unsigned n, char out[65]) {
    uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
    unsigned k;
    for(k = 0; k + 64 <= n; k += 64)
        sha_block(h, d + k);
    uint8_t b[128];
    unsigned r = n - k;
    memset(b, 0, sizeof b);
    memcpy(b, d + k, r);
    b[r] = 0x80;
    unsigned tot = r + 9 <= 64 ? 64 : 128;
    uint64_t bits = (uint64_t)n * 8;
    for(int j = 0; j < 8; j++)
        b[tot - 1 - j] = (uint8_t)(bits >> (8 * j));
    sha_block(h, b);
    if(tot == 128)
        sha_block(h, b + 64);
    for(int i = 0; i < 32; i++) {
        uint8_t x = h[i / 4] >> (24 - 8 * (i % 4));
        out[2 * i] = hx[x >> 4];
        out[2 * i + 1] = hx[x & 15];
    }
    out[64] = 0;
}

static void lower(char *s) {
    for(; *s; s++)
        if(*s >= 'A' && *s <= 'F')
            *s += 'a' - 'A';
}

// ------------------------------------------------ the reference scan (R4's, on the ROM)

static const char *pdu_name[] = { "ADV_IND", "ADV_DIRECT_IND", "ADV_SCAN_IND", "ADV_NONCONN_IND", "SCAN_RSP" };
static const char *at_name[] = { "pub", "rnd", "pubid", "rndid" };

typedef struct {
    uint8_t a[6], atype;
    unsigned pdus, n;
    int rmin, rmax, rsum, mf;
    char name[NAMEMAX + 1];
} ref_t;
static ref_t ref[REF_MAX];
static unsigned n_ref, ref_over, rep_bad, rep_n, rep_scanrsp, rep_evts;
static int collect;                 // 1 while the reference scan runs

static void addr_str(char *s, const uint8_t *a) {     // a[] LSB first, printed MSB first
    for(int k = 0; k < 6; k++) {
        s[3 * k] = hx[a[5 - k] >> 4];
        s[3 * k + 1] = hx[a[5 - k] & 15];
        s[3 * k + 2] = k == 5 ? 0 : ':';
    }
}

static void ad_parse(ref_t *x, const uint8_t *d, unsigned n) {
    for(unsigned i = 0; i < n;) {
        unsigned l = d[i];
        if(l == 0 || i + 1 + l > n)
            break;
        unsigned ty = d[i + 1], vl = l - 1;
        const uint8_t *v = d + i + 2;
        if((ty == AD_NAME_FULL || (ty == AD_NAME_SHORT && !x->name[0])) && vl) {
            unsigned k;
            for(k = 0; k < vl && k < NAMEMAX; k++)
                x->name[k] = (v[k] >= 0x20 && v[k] < 0x7F && v[k] != '%' && v[k] != '"') ? v[k] : '.';
            x->name[k] = 0;
        }
        if(ty == DF_BTHCI_AD_MANUFACTURER && vl >= 2)
            x->mf = v[0] | v[1] << 8;
        i += 1 + l;
    }
}

// one LE Advertising Report event (rx[0] = subevent, rx[1] = Num_Reports, then per report
// {type addr_type addr[6] len data rssi}: R4's bthci.evt.le_adv_report.format)
static void on_report(void) {
    if(!collect)
        return;
    rep_evts++;
    unsigned num = rx[1], i = 2;
    for(unsigned r = 0; r < num; r++) {
        if(i + 9 > rx_len || i + 10 + rx[i + 8] > rx_len) {
            rep_bad++;
            return;
        }
        unsigned et = rx[i], at = rx[i + 1], dl = rx[i + 8];
        int rssi = (int8_t)rx[i + 9 + dl];
        rep_n++;
        rep_scanrsp += et == 4;
        unsigned k;
        for(k = 0; k < n_ref; k++)
            if(ref[k].atype == at && !memcmp(ref[k].a, rx + i + 2, 6))
                break;
        if(k == n_ref) {
            if(n_ref == REF_MAX) {
                ref_over++;
                i += 10 + dl;
                continue;
            }
            n_ref++;
            memset(&ref[k], 0, sizeof ref[k]);
            memcpy(ref[k].a, rx + i + 2, 6);
            ref[k].atype = at;
            ref[k].mf = -1;
            ref[k].rmin = 127;
            ref[k].rmax = -128;
        }
        ref_t *x = &ref[k];
        x->pdus |= 1u << (et & 7);
        x->n++;
        x->rsum += rssi;
        if(rssi < x->rmin) x->rmin = rssi;
        if(rssi > x->rmax) x->rmax = rssi;
        ad_parse(x, rx + i + 9, dl);
        i += 10 + dl;
    }
}

// R4's scan: passive parameters, enable, <us> of reports, disable, 0.5 s more.  st[] = statuses.
static uint32_t ref_t_en, ref_t_dis;
static int ref_scan(uint32_t us, int st[3]) {
    uint8_t p[7] = { DF_BTHCI_LE_SCAN_PASSIVE, SCAN_IVL & 0xFF, SCAN_IVL >> 8, SCAN_IVL & 0xFF, SCAN_IVL >> 8, 0, 0 };
    uint8_t en[2] = { 1, 0 }, dis[2] = { 0, 0 };
    t_note("LE_Set_Scan_Parameters: LE_Scan_Type %x (passive), interval = window = %x, own address "
           "public, filter accept all", p[0], SCAN_IVL);
    st[0] = hci_cmd(DF_BTHCI_OP_LE_SET_SCAN_PARAMS, p, 7);
    if(st[0] != 0)
        return 0;
    collect = 1;
    st[1] = hci_cmd(DF_BTHCI_OP_LE_SET_SCAN_ENABLE, en, 2);
    ref_t_en = cmd_t_done;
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
    ref_t_dis = cmd_t_done;
    collect = 0;
    uint32_t t1 = timer_get_usec();
    while(t_since(t1) < 500000) {
        int r = read_event(500000 - t_since(t1));
        if(r == 0)
            break;
        if(r > 0)
            side_event();
    }
    return st[2] == 0;
}

static int ref_mean(unsigned k) { return ref[k].rsum / (int)ref[k].n; }

// ------------------------------------------------ frames from our program (BSC_MODE_DUMP)

#define MAXSF 160
static struct {
    unsigned n_u, n_t, n_p, n_l, n_x, n_e, n_a, n_bad, n_before;   // n_before: frames before Launch_RAM
    unsigned seq[MAXSF];
    uint32_t cnt[MAXSF], tim[MAXSF], txd[MAXSF], win[MAXSF], mism[MAXSF], host[MAXSF];
    uint32_t aa[BSC_W_AA_END];      // words from the 'A' frame (index = area word offset)
    uint32_t a_t;                   // 'A' frame arrival
    unsigned u_at_a;                // status frames before it
    uint32_t first_t, e_t;          // first frame, end frame arrival
    unsigned u_at_e;                // status frames before the end frame
    uint8_t tab[BSC_NADV][BSC_ADV_LEN];
    unsigned tab_seen[BSC_NADV], tab_dup;
    uint32_t rec[BSC_NREC][BSC_REC_LEN / 4];
    unsigned rec_seen;
    uint32_t log[BSC_NLOG];
    unsigned log_n, log_gap;        // entries received in order; out-of-order / overlong frames
    uint32_t A[BSC_W_END];          // area words from the 'X' frame (index = word offset)
    uint32_t e_nadv, e_pass, e_fail, e_win;
} F;
static int launched;             // launch_t0 (R5): Launch_RAM sent

static void on_frame(void) {
    unsigned sum = 0;
    for(unsigned k = 0; k < rx_len; k++)
        sum += rx[k];
    if(!launched) {
        F.n_before++;
        print_event("rx vendor before launch");
        return;
    }
    if(rx_len < 4 || rx[0] != BSC_FR_TAG0 || rx[1] != BSC_FR_TAG1 || (sum & 0xFF) != 0) {
        F.n_bad++;
        print_event("rx vendor BAD");
        return;
    }
    if(!(F.n_u + F.n_t + F.n_p + F.n_l + F.n_x + F.n_e + F.n_a))
        F.first_t = rx_t;
    unsigned ty = rx[2];
    if(ty == BSC_FR_VSTATUS && rx_len == BSC_FR_VSTATUS_LEN) {
        unsigned i = F.n_u++;
        if(i < MAXSF) {
            F.seq[i] = rx[3] | rx[4] << 8;
            F.cnt[i] = le_get32(rx + 5);
            F.tim[i] = le_get32(rx + 9);
            F.txd[i] = le_get32(rx + 13);
            F.win[i] = le_get32(rx + 17);
            F.mism[i] = le_get32(rx + 21);
            F.host[i] = rx_t;       // printed after the halt: printk while the chip streams stalls it (RTS)
        }
    } else if(ty == BSC_FR_AA && rx_len == BSC_FR_AA_LEN) {
        F.n_a++;
        F.a_t = rx_t;
        F.u_at_a = F.n_u;
        for(unsigned j = BSC_W_AA_COLD; j < BSC_W_AA_END; j++)
            F.aa[j] = le_get32(rx + 3 + 4 * (j - BSC_W_AA_COLD));
    } else if(ty == BSC_FR_TABLE && rx_len == BSC_FR_TABLE_LEN) {
        unsigned k = rx[3];
        F.n_t++;
        if(k < BSC_NADV) {
            F.tab_dup += F.tab_seen[k] != 0;
            F.tab_seen[k]++;
            memcpy(F.tab[k], rx + 4, BSC_ADV_LEN);
        } else
            F.n_bad++;
    } else if(ty == BSC_FR_REC && rx_len == BSC_FR_REC_LEN) {
        unsigned k = rx[3];
        F.n_p++;
        if(k == F.rec_seen && k < BSC_NREC) {
            for(unsigned j = 0; j < BSC_REC_LEN / 4; j++)
                F.rec[k][j] = le_get32(rx + 4 + 4 * j);
            F.rec_seen++;
        } else
            F.n_bad++;
    } else if(ty == BSC_FR_LOG && rx_len >= BSC_FR_LOG_LEN(1) && rx_len == BSC_FR_LOG_LEN(rx[5])) {
        unsigned first = rx[3] | rx[4] << 8, n = rx[5];
        F.n_l++;
        if(first != F.log_n || n > BSC_FR_LOG_MAXN || first + n > BSC_NLOG) {
            F.log_gap++;
            return;
        }
        for(unsigned j = 0; j < n; j++)
            F.log[first + j] = le_get32(rx + 6 + 4 * j);
        F.log_n += n;
    } else if(ty == BSC_FR_AREA && rx_len == BSC_FR_AREA_LEN) {
        F.n_x++;
        for(unsigned j = BSC_W_RESULTS; j < BSC_W_END; j++)
            F.A[j] = le_get32(rx + 3 + 4 * (j - BSC_W_RESULTS));
    } else if(ty == BSC_FR_END && rx_len == BSC_FR_END_LEN) {
        F.n_e++;
        F.e_t = rx_t;
        F.u_at_e = F.n_u;
        F.e_nadv = rx[3];
        F.e_pass = le_get32(rx + 4);
        F.e_fail = le_get32(rx + 8);
        F.e_win = le_get32(rx + 12);
        t_note("frame E: %d entries, pass %d fail %d windows %d; Pi +%d ms after Launch_RAM; dump frames: "
               "%d records, %d log (%d entries), %d area, %d table", F.e_nadv, F.e_pass, F.e_fail, F.e_win,
               (rx_t - launch_t0) / 1000, F.n_p, F.n_l, F.log_n, F.n_x, F.n_t);
    } else {
        F.n_bad++;
        print_event("rx vendor BAD");
    }
}

// two status frames after the end frame, the second with a higher counter
static int halt_ready(void) {
    unsigned n = F.n_u < MAXSF ? F.n_u : MAXSF;
    return F.n_e == 1 && n >= F.u_at_e + 2 && F.cnt[n - 1] > F.cnt[F.u_at_e];
}

// raw bytes after the power-down: valid 'V' frames, line errors, bytes
static void listen_silent(uint32_t us, unsigned *valid, unsigned *nbytes, unsigned *nerr) {
    static uint8_t b[4096];
    unsigned n = 0;
    *nerr = 0;
    uint32_t t0 = timer_get_usec();
    while(t_since(t0) < us) {
        int w = host_pl011_getw(1000);
        if(w < 0)
            continue;
        if(w >> 8)
            (*nerr)++;
        if(n < sizeof b)
            b[n] = (uint8_t)w;
        n++;
    }
    *nbytes = n;
    *valid = 0;
    unsigned m = n < sizeof b ? n : sizeof b;
    for(unsigned k = 0; k + 3 + BSC_FR_VSTATUS_LEN <= m; k++) {
        if(b[k] != DF_BTHCI_H4_EVT || b[k + 1] != 0xFF || b[k + 2] != BSC_FR_VSTATUS_LEN ||
           b[k + 3] != BSC_FR_TAG0 || b[k + 4] != BSC_FR_TAG1 || b[k + 5] != BSC_FR_VSTATUS)
            continue;
        unsigned s = 0;
        for(unsigned j = 0; j < BSC_FR_VSTATUS_LEN; j++)
            s += b[k + 3 + j];
        *valid += (s & 0xFF) == 0;
    }
    if(m)
        print_hex("after power-down rx", b, m < 64 ? m : 64);
}

// ------------------------------------------------ helpers from R8

static uint32_t crc24(uint32_t init, const uint8_t *b, unsigned n) {
    uint32_t r = init & 0xFFFFFF;
    for(unsigned i = 0; i < n; i++)
        for(int j = 0; j < 8; j++) {
            uint32_t fb = ((r >> 23) ^ (b[i] >> j)) & 1;
            r = (r << 1) & 0xFFFFFF;
            if(fb)
                r ^= DF_BTRAD_CRC24_POLY;
        }
    return r;
}

static int has_adva(unsigned pdu) {
    return pdu == DF_BTRAD_PDU_ADV_IND || pdu == DF_BTRAD_PDU_ADV_DIRECT_IND ||
           pdu == DF_BTRAD_PDU_ADV_NONCONN_IND || pdu == DF_BTRAD_PDU_ADV_SCAN_IND ||
           pdu == DF_BTRAD_PDU_SCAN_RSP;
}

// a record as air-order bytes (header + payload + CRC); returns the byte count or 0
static unsigned rec_bytes(const uint32_t *rc, uint8_t *b) {
    unsigned hdr = rc[BSC_R_HDR] & 0xFFFF, len = hdr >> 8, co = (len & 3) <= 1 ? len : (len + 3) & ~3u;
    if(!(rc[BSC_R_INFO] & BSC_I_LEN_OK))
        return 0;
    b[0] = hdr & 0xFF;
    b[1] = len;
    for(unsigned k = 0; k < len; k++)
        b[2 + k] = rc[BSC_R_PAY + k / 4] >> (8 * (k % 4));
    for(unsigned k = 0; k < DF_BTRAD_CRC_LEN; k++)
        b[2 + len + k] = rc[BSC_R_PAY + (co + k) / 4] >> (8 * ((co + k) % 4));
    return 2 + len + DF_BTRAD_CRC_LEN;
}

static uint32_t tw(const uint8_t *e, unsigned w) { return le_get32(e + 4 * w); }

static int zero_check(uint32_t a, unsigned n, unsigned *nz) {
    static uint8_t b[BSC_NLOG * BSC_LOG_LEN];
    int ok = fill_ram(a, 0, n) && read_ram(a, b, n);
    for(unsigned k = 0; k < n; k++)
        *nz += b[k] != 0;
    return ok;
}

// ------------------------------------------------ main

void notmain(void) {
    t_begin("R11");
    report_hook = on_report;
    tx_hook = cmd_check;
    for(unsigned q = 0; q < 54; q++)
        entry_fsel[q] = host_gpio_fsel_get(q);
    t_note("entry: BT_ON fsel=%d lev=%d; WL_ON fsel=%d lev=%d", entry_fsel[BT_ON], host_gpio_read(BT_ON),
           entry_fsel[WL_ON], host_gpio_read(WL_ON));
    host_lpo_state_t ls;
    host_lpo_read(&ls);
    lpo_note("entry");
    if(!host_lpo_running(&ls)) {
        t_note("LPO was off: host_lpo_restore = %d", host_lpo_restore());
        lpo_note("after restore");
    }
    host_pl011_disable();
    pins_gpio();
    t_note("vendor patch: none is loaded anywhere in this program (no .hcd, no Download_Minidriver); both "
           "the reference scan and our scan run on the unpatched ROM's boot state");

    // ================================================ reference
    int hs0 = power_up("reference");
    int st_reset0 = hs0 ? hci_cmd(DF_BTHCI_OP_RESET, 0, 0) : -1;
    char name0[32];
    int name0_ok = st_reset0 == 0 && read_name(name0);
    t_note("reference: Read_Local_Name \"%s\" (%d)", name0, name0_ok);
    uint64_t m = DF_BTHCI_EVT_MASK_DEFAULT | (1ull << DF_BTHCI_EVT_MASK_LE_META_BIT);
    uint8_t em[8], lem[8];
    for(int k = 0; k < 8; k++)
        em[k] = (uint8_t)(m >> (8 * k));
    memset(lem, 0, 8);
    lem[DF_BTHCI_LE_EVT_MASK_ADV_REPORT_BIT / 8] = 1u << (DF_BTHCI_LE_EVT_MASK_ADV_REPORT_BIT % 8);
    int st_em = st_reset0 == 0 ? hci_cmd(DF_BTHCI_OP_SET_EVENT_MASK, em, 8) : -1;
    int st_lem = st_em == 0 ? hci_cmd(DF_BTHCI_OP_LE_SET_EVENT_MASK, lem, 8) : -1;
    int sst[3] = { -1, -1, -1 };
    int ref_ok = st_lem == 0 && ref_scan(REF_US, sst);
    uint32_t ref_ms = ref_ok ? (ref_t_dis - ref_t_en) / 1000 : 0;
    t_note("reference scan: params %d enable %d disable %d; %d ms enable complete to disable complete; %d "
           "report events, %d reports, %d unparsable, %d SCAN_RSP, %d addresses (overflow %d)", sst[0],
           sst[1], sst[2], ref_ms, rep_evts, rep_n, rep_bad, rep_scanrsp, n_ref, ref_over);
    t_note("reference table (ROM passive scan, no vendor patch): # address type pdu-types rssi min/mean/max n mfr name");
    for(unsigned k = 0; k < n_ref; k++) {
        const ref_t *x = &ref[k];
        char a[18], pd[80], mf[8] = "-";
        addr_str(a, x->a);
        pd[0] = 0;
        for(unsigned t = 0; t < 5; t++)
            if(x->pdus >> t & 1) {
                if(pd[0])
                    strcat(pd, ",");
                strcat(pd, pdu_name[t]);
            }
        if(x->mf >= 0) {
            mf[0] = hx[x->mf >> 12 & 15]; mf[1] = hx[x->mf >> 8 & 15];
            mf[2] = hx[x->mf >> 4 & 15]; mf[3] = hx[x->mf & 15]; mf[4] = 0;
        }
        t_note("REF %d %s %s %s rssi %d/%d/%d n %d mfr %s name \"%s\"", k + 1, a, at_name[x->atype & 3], pd,
               x->rmin, ref_mean(k), x->rmax, x->n, mf, x->name);
    }
    // the three strongest by mean RSSI
    int top[3] = { -1, -1, -1 };
    for(int t = 0; t < 3; t++)
        for(unsigned k = 0; k < n_ref; k++) {
            if((int)k == top[0] || (int)k == top[1])
                continue;
            if(top[t] < 0 || ref_mean(k) > ref_mean(top[t]))
                top[t] = k;
        }
    for(int t = 0; t < 3; t++)
        if(top[t] >= 0) {
            char a[18];
            addr_str(a, ref[top[t]].a);
            t_note("reference strongest %d: %s %s mean rssi %d over %d reports", t + 1, a,
                   at_name[ref[top[t]].atype & 3], ref_mean(top[t]), ref[top[t]].n);
        }
    int reference = hs0 && st_reset0 == 0 && st_em == 0 && st_lem == 0 && ref_ok && sst[0] == 0 &&
                    sst[1] == 0 && sst[2] == 0 && ref_ms >= REF_US / 1000 && rep_bad == 0 && rep_scanrsp == 0 &&
                    n_ref >= 3 && top[2] >= 0;
    t_check("R11.reference", reference, "handshake %d, reset %d, masks %d/%d, passive scan %d ms: params %d "
            "enable %d disable %d; %d addresses, %d SCAN_RSP, top 3 printed %d", hs0, st_reset0, st_em, st_lem,
            ref_ms, sst[0], sst[1], sst[2], n_ref, rep_scanrsp, top[2] >= 0);
    t_fact("bthci.le_scan.type_passive", "R11.reference", sst[0] == 0 && rep_n > 0 && rep_scanrsp == 0,
           st_lem == 0, "%x,scan_rsp=%d", DF_BTHCI_LE_SCAN_PASSIVE, rep_scanrsp);
    t_fact("bthci.cmd.le_set_scan_params.opcode", "R11.reference", sst[0] == 0, st_lem == 0, "%x",
           DF_BTHCI_OP_LE_SET_SCAN_PARAMS);
    t_fact("bthci.cmd.le_set_scan_enable.opcode", "R11.reference", sst[1] == 0 && sst[2] == 0 && rep_n > 0,
           sst[0] == 0, "%x", DF_BTHCI_OP_LE_SET_SCAN_ENABLE);

    // ================================================ power_cycle
    uart_down();
    drive_out(BT_ON, !BT_ON_LV);
    drive_out(WL_ON, 0);
    unsigned bt_rb = host_gpio_read(BT_ON), wl_rb = host_gpio_read(WL_ON);
    t_note("power cycle: BT_ON and WL_ON driven low; read back BT_ON %d WL_ON %d", bt_rb, wl_rb);
    locked = 1;                     // from here on: Write_RAM only in our regions, no Download_Minidriver
    unsigned refused0 = c_refused;
    int hs1 = power_up("power cycle");
    int st_reset1 = hs1 ? hci_cmd(DF_BTHCI_OP_RESET, 0, 0) : -1;
    char name1[32];
    int name1_ok = st_reset1 == 0 && read_name(name1);
    uint8_t bm[16];
    memset(bm, 0xEE, sizeof bm);
    int bm_ok = st_reset1 == 0 && read_ram(DF_BTCPU_PATCHRAM_ENABLE, bm, 16);
    unsigned bm_nz = 0;
    for(int k = 0; k < 16; k++)
        bm_nz += bm[k] != 0;
    int no_patch = name1_ok && !strcmp(name1, "BCM43430A1") && bm_ok && bm_nz == 0;
    t_note("after the power cycle: reset %d, name \"%s\", patchram enable bitmap %x read %d with %d nonzero "
           "bytes", st_reset1, name1, DF_BTCPU_PATCHRAM_ENABLE, bm_ok, bm_nz);
    uint32_t pyld = 0xDEADBEEF, b84 = 0xDEADBEEF, offw = 0;
    int guard = no_patch && read32(DF_BTRAD_TX_LE_PYLD_INFO, &pyld) && read32(TX_PYLD_B84, &b84) &&
                pyld == 0 && b84 == 0;
    int off_ok = no_patch && read32(DF_BTRAD_RSSI_OFFSET_VAR & ~3u, &offw);
    int rssi_off = (int8_t)(offw >> (8 * (DF_BTRAD_RSSI_OFFSET_VAR & 3)));
    t_note("guard: tx_pyld_info %x = %x, %x = %x (both must be 0); RSSI offset byte %x = %d (read %d)",
           DF_BTRAD_TX_LE_PYLD_INFO, pyld, TX_PYLD_B84, b84, DF_BTRAD_RSSI_OFFSET_VAR, rssi_off, off_ok);
    int pc_ok = bt_rb == !BT_ON_LV && wl_rb == 0 && hs1 && st_reset1 == 0 && no_patch;
    // (R9.power_cycle is decided at the end: it also covers every command sent after this point)

    // ================================================ image
    char sha_here[65], sha_build[65] = BHC_IMG_SHA256;
    sha256_hex(bt_scan_bin, bt_scan_bin_len, sha_here);
    lower(sha_here);
    t_note("image: chip/bt-scan.c built in this make, %d bytes, load address %x (entry %x, Thumb)",
           bt_scan_bin_len, BSC_LOAD, BSC_LOAD | 1);
    t_note("image SHA-256 (build): %s", sha_build);
    t_note("image SHA-256 (here, over the bytes written): %s", sha_here);
    t_note("vendor patch file %s (%s): %d bytes, sha256 %s", BHC_HCD_FILE, BHC_HCD_NAME, BHC_HCD_LEN, BHC_HCD_SHA256);
    t_note("longest run of bytes the image shares with it: %d (image+%d, file+%d; limit 64); control "
           "(100-byte slice spliced in) found %d", BHC_RUN_MAX, BHC_RUN_IMG_OFF, BHC_RUN_HCD_OFF, BHC_CTRL_RUN);
    for(unsigned k = 0; k < BHC_N_OTHER; k++)
        t_note("also compared: %s", bhc_other[k]);
    t_note("ROM routines the image calls: none (%d branches in its listing, %d with a target outside the "
           "image, %d indirect); not 0x3FF10, not the scan task 0x7D064/0x7CFE8/0x7CF64, no HCI handler",
           BHC_BRANCHES, BHC_ROM_CALLS, BHC_INDIRECT);
    t_note("register values: data file chip/data/le-window-regs.h (ROM literal addresses / R6 "
           "observations), written only to radio registers; no-TX fence: %d TX registers, source hits "
           "%d + %d, image hits %d, LCU command writes %d (not passive %d)", NOTX_REGS_CHECKED,
           NOTX_BT_SCAN_SRC_HITS, NOTX_LE_WINDOW_REGS_SRC_HITS, NOTX_BT_SCAN_BIN_HITS, NOTX_BT_SCAN_CMD_WRITES,
           NOTX_BT_SCAN_CMD_BAD);
    // the AA constants our code uses, printed from the image bytes this program loads (BSC_K_OFF)
    uint32_t k_magic = le_get32(bt_scan_bin + BSC_K_OFF + 4 * BSC_K_W_MAGIC);
    uint32_t k_reg = le_get32(bt_scan_bin + BSC_K_OFF + 4 * BSC_K_W_REG);
    uint32_t k_aa = le_get32(bt_scan_bin + BSC_K_OFF + 4 * BSC_K_W_AA);
    uint32_t k_wrong = le_get32(bt_scan_bin + BSC_K_OFF + 4 * BSC_K_W_WRONG);
    uint32_t k_en = le_get32(bt_scan_bin + BSC_K_OFF + 4 * BSC_K_W_EN);
    int k_ok = k_magic == BSC_K_MAGIC && k_reg == DF_BTRAD_LE_ADV_ACS_REG && k_aa == DF_BTRAD_ADV_AA &&
               k_wrong == BSC_AA_WRONG && k_en == DF_BTRAD_LE_CTRL_AA_EN && k_wrong != k_aa;
    t_note("image constants at %x (magic %x): AA %x written to register %x before every window, wib_ctrl_reg "
           "%x |= %x; control's wrong AA %x", BSC_LOAD + BSC_K_OFF, k_magic, k_aa, k_reg, DF_BTRAD_LE_CTRL, k_en,
           k_wrong);
    t_note("they equal the facts btrad.le.adv_aa / adv_acs_reg / ctrl_aa_en: %d.  AA source: Core Vol 6 Part B "
           "2.1.2; ROM data %x, boot-decompressed to RAM %x (R10)", k_ok, R10_ROM_AA_ADDR, R10_ROM_AA_RAM);
    t_note("register source (R10): R10-20261125-075808.log aa_perturb, 0x318BA8 with wib_ctrl_reg bit 15 is the "
           "only register whose value changes reception; ROM 0x7F5CE-0x7F5D2 stores [%x] there", R10_ROM_AA_RAM);
    t_note("not wib_AA %x (btrad.le.aa_reg, REFUTED in R10: its value never changed reception)", DF_BTRAD_LE_AA_REG);
    static uint8_t rb[BSC_IMG_MAX];
    int img_ok = 0;
    if(pc_ok && guard && bt_scan_bin_len <= BSC_IMG_MAX) {
        quiet = 1;
        img_ok = write_ram(BSC_LOAD, bt_scan_bin, bt_scan_bin_len) && read_ram(BSC_LOAD, rb, bt_scan_bin_len) &&
                 !memcmp(rb, bt_scan_bin, bt_scan_bin_len);
        quiet = 0;
    }
    int sha_eq = !strcmp(sha_here, sha_build);
    t_note("image written at %x and read back identical: %d", BSC_LOAD, img_ok);
    int image = img_ok && sha_eq && bt_scan_bin_len == BHC_IMG_LEN && BHC_RUN_MAX < 64 && BHC_CTRL_RUN >= 100 &&
                BHC_ROM_CALLS == 0 && BHC_INDIRECT == 0 && k_ok;
    t_check("R11.image", image, "%d B at %x, sha256 build = here %d, longest run with the patch file %d (< 64), "
            "ROM calls %d, indirect %d; loaded and read back %d; AA constants %d", bt_scan_bin_len, BSC_LOAD, sha_eq,
            BHC_RUN_MAX, BHC_ROM_CALLS, BHC_INDIRECT, img_ok, k_ok);
    // the build compared the image with the file whose hash it checked against the fact
    t_fact("btpatch.file.sha256", "R11.image", !strcmp(BHC_HCD_SHA256, "c096ad4a5c3f06ed7d69eba246bf89ada9acba64a5b6f51b1e9c12f99bb1e1a7"),
           1, "%x..,len=%d", 0xc096ad4a, BHC_HCD_LEN);
    // which file the Zero W's driver loads is not exercised: no patch is loaded here
    t_fact("btpatch.file.name", "R11.image", 1, 0, "not_loaded");
    // wib_AA is not the register our code writes (R10 refuted it); nothing here tests it
    t_fact("btrad.le.aa_reg", "R11.image", 1, 0, "not_used,uses=%x", k_reg);

    // ================================================ zeroed
    unsigned nz = 0;
    int zero_ok = 0;
    if(image) {
        quiet = 1;
        int ok = zero_check(BSC_AREA, BSC_AREA_LEN, &nz) && zero_check(BSC_ADV, BSC_NADV * BSC_ADV_LEN, &nz) &&
                 zero_check(BSC_REC, BSC_NREC * BSC_REC_LEN, &nz) && zero_check(BSC_LOG, BSC_NLOG * BSC_LOG_LEN, &nz);
        quiet = 0;
        uint32_t c0 = 0xDEADBEEF;
        ok = ok && read32(CNT_ADDR, &c0);
        zero_ok = ok && nz == 0 && c0 == 0;
        t_note("zeroed: area %x (%d B), table %x (%d B), records %x (%d B), log %x (%d B): read back %d nonzero "
               "bytes; counter word %x = %d", BSC_AREA, BSC_AREA_LEN, BSC_ADV, BSC_NADV * BSC_ADV_LEN, BSC_REC,
               BSC_NREC * BSC_REC_LEN, BSC_LOG, BSC_NLOG * BSC_LOG_LEN, nz, CNT_ADDR, c0);
    }
    int par_ok = 0;
    if(zero_ok) {
        uint8_t b[BSC_W_RESULTS * 4];
        memset(b, 0, sizeof b);
        le_put32(b + 4 * BSC_W_MODE, BSC_MODE_AA);
        le_put32(b + 4 * BSC_W_TICKS, RUN_TICKS);
        le_put32(b + 4 * BSC_W_WIN_US, WIN_US);
        le_put32(b + 4 * BSC_W_FRAME_US, FRAME_US);
        le_put32(b + 4 * BSC_W_CRCINIT, DF_BTRAD_ADV_CRC_INIT);
        uint8_t rbp[BSC_W_RESULTS * 4];
        quiet = 1;
        par_ok = write_ram(BSC_AREA, b, sizeof b) && read_ram(BSC_AREA, rbp, sizeof rbp) && !memcmp(b, rbp, sizeof b);
        quiet = 0;
        t_note("parameters: mode %d (AA), table %d ticks after the controls, window %d us, frame every %d us, CRC "
               "init %x; written %d", BSC_MODE_AA, RUN_TICKS, WIN_US, FRAME_US, DF_BTRAD_ADV_CRC_INIT, par_ok);
    }
    t_check("R11.zeroed", zero_ok && par_ok, "table region and counter zeroed with Write_RAM and read back zero "
            "before Launch_RAM: %d (%d nonzero bytes); params %d", zero_ok, nz, par_ok);

    // ================================================ launch
    unsigned n_before = n_fr + F.n_before, other0 = other_evts;
    int returned = -1, probe_sent = 0, probe_answered = 0, stop = 0;
    uint32_t probe_t = 0;
    if(zero_ok && par_ok) {
        uint8_t p[4];
        le_put32(p, BSC_LOAD | 1);
        launched = 1;
        if(hci_send(DF_BTHCI_VOP_LAUNCH_RAM, p, 4) == 0) {
            launch_t0 = cmd_t_sent;
            t_note("Launch_RAM %x sent at Pi time %d us", BSC_LOAD | 1, launch_t0);
            while(t_since(launch_t0) < LAUNCH_TO_US) {
                if(!probe_sent && t_since(launch_t0) >= R9_PROBE_US) {
                    probe_sent = 1;
                    probe_t = timer_get_usec();
                    hci_send(DF_BTHCI_OP_READ_LOCAL_VERSION, 0, 0);
                    t_note("probe: Read_Local_Version sent %d ms after Launch_RAM, while our code runs",
                           (probe_t - launch_t0) / 1000);
                }
                int r = read_event(1000);
                if(r <= 0)
                    continue;
                if(rx_code == DF_BTHCI_EVT_CMD_COMPLETE && rx_len >= 4) {
                    unsigned op = rx[1] | rx[2] << 8;
                    print_event("rx");
                    if(op == DF_BTHCI_VOP_LAUNCH_RAM)
                        returned = rx[3];
                    else if(op == DF_BTHCI_OP_READ_LOCAL_VERSION)
                        probe_answered++;
                    else
                        other_evts++;
                    n_cmds_ok++;
                } else if(rx_code == 0xFF)
                    on_frame();
                else
                    side_event();
                if(halt_ready()) {
                    stop = 1;
                    break;
                }
            }
        }
    }
    unsigned nu = F.n_u < MAXSF ? F.n_u : MAXSF;
    uint32_t last = nu ? F.cnt[nu - 1] : 0, last_txd = nu ? F.txd[nu - 1] : 0;

    // ================================================ halt (power-down with our code mid-scan)
    unsigned valid_after = 99, nb_after = 0, ne_after = 0, bt_rb2 = 9, wl_rb2 = 9;
    uint32_t t_off = 0;
    if(stop) {
        drive_out(BT_ON, !BT_ON_LV);
        drive_out(WL_ON, 0);
        t_off = timer_get_usec();
        bt_rb2 = host_gpio_read(BT_ON);
        wl_rb2 = host_gpio_read(WL_ON);
        t_note("halt: BT_ON and WL_ON driven low %d ms after Launch_RAM with our code scanning; read back BT_ON "
               "%d WL_ON %d; last counter logged %d (frame seq %d, %d ms before)", (t_off - launch_t0) / 1000,
               bt_rb2, wl_rb2, last, nu ? F.seq[nu - 1] : -1, nu ? (t_off - F.host[nu - 1]) / 1000 : -1);
        host_pl011_rsr_take();
        listen_silent(SILENT_US, &valid_after, &nb_after, &ne_after);
        t_note("after the power-down, %d ms: %d bytes, %d with line errors (logged, not counted), %d valid "
               "status frames", SILENT_US / 1000, nb_after, ne_after, valid_after);
    } else
        t_note("launch: no halt (status frames %d, end frames %d, returned %d): the halt test did not start",
               F.n_u, F.n_e, returned);
    uart_down();
    int hs2 = stop && power_up("after halt");
    uint32_t c_pre = 0xDEADBEEF;
    uint8_t ih[64];
    int pre_ok = hs2 && read32(CNT_ADDR, &c_pre);
    quiet = 1;
    int ih_ok = pre_ok && read_ram(BSC_LOAD, ih, sizeof ih);
    quiet = 0;
    int img_gone = ih_ok && memcmp(ih, bt_scan_bin, sizeof ih) != 0;
    t_note("after power-up, before HCI_Reset: counter word %x = %d (last logged %d); image head differs from "
           "our image %d (read %d)", CNT_ADDR, c_pre, last, img_gone, ih_ok);
    int st_reset2 = hs2 ? hci_cmd(DF_BTHCI_OP_RESET, 0, 0) : -1;
    uint32_t c1 = 0xDEADBEEF, c2 = 0xDEADBEEE;
    int rd1 = st_reset2 == 0 && read32(CNT_ADDR, &c1);
    uint32_t tr = timer_get_usec();
    while(t_since(tr) < 1000000)
        ;
    int rd2 = rd1 && read32(CNT_ADDR, &c2);
    uint32_t tgap = t_since(tr);
    uint8_t ver[8];
    int ver_ok = st_reset2 == 0 && read_version(ver);
    t_note("after HCI_Reset (no launch): counter word %d then %d, %d ms apart; Read_Local_Version %d", c1, c2,
           tgap / 1000, ver_ok);

    // ================================================ verdicts: counter_grows
    for(unsigned i = 0; i < nu; i++)
        t_note("frame V seq %d count %d chip timer %x txdone %d windows %d aa_mism %d; Pi +%d ms after Launch_RAM%s",
               F.seq[i], F.cnt[i], F.tim[i], F.txd[i], F.win[i], F.mism[i], (F.host[i] - launch_t0) / 1000,
               F.n_e && i == F.u_at_e ? " (first after the table)" : F.n_a && i == F.u_at_a ? " (first after 'A')" : "");
    unsigned seq_bad = 0, cnt_dec = 0;
    for(unsigned k = 1; k < nu; k++) {
        seq_bad += F.seq[k] != F.seq[k - 1] + 1;
        cnt_dec += F.cnt[k] < F.cnt[k - 1];
    }
    // growth is judged from the first status frame of the scan phase (after the 'A' frame): during the
    // controls the counter stays 0 by design
    int grow = 0;
    unsigned g0 = F.n_a == 1 ? F.u_at_a : 0, g1 = g0;
    for(unsigned k = g0 + 1; k < nu && !grow; k++)
        if(F.host[k] - F.host[g0] >= 1000000) {
            g1 = k;
            grow = F.cnt[k] > F.cnt[g0];
        }
    int first_after = nu > 0 && n_before == 0 && F.first_t - launch_t0 < 0x80000000u && F.seq[0] == 0;
    t_note("status frames: %d (seq gaps %d, counter decreases %d); frames before Launch_RAM %d; first frame "
           "+%d ms after Launch_RAM; frame %d count %d -> frame %d (+%d ms) count %d", nu, seq_bad, cnt_dec,
           n_before, nu ? (int)(F.first_t - launch_t0) / 1000 : -1, g0, nu > g0 ? F.cnt[g0] : 0, g1,
           nu > g1 ? (F.host[g1] - F.host[g0]) / 1000 : 0, nu > g1 ? F.cnt[g1] : 0);
    t_note("blocks_rom: Launch_RAM completion %d (never expected), probe sent %d answered %d, other events "
           "during the launch %d", returned, probe_sent, probe_answered, other_evts - other0);
    int counter = stop && nu >= 2 && F.n_a == 1 && first_after && grow && F.n_bad == 0 && seq_bad == 0 && cnt_dec == 0;
    t_note("counter: %d status frames, all valid %d, first after Launch_RAM %d, counter %d -> %d over >= 1 s: "
           "grows %d", nu, F.n_bad == 0, first_after, nu > g0 ? F.cnt[g0] : 0, nu > g1 ? F.cnt[g1] : 0, grow);
    t_fact("btcpu.launch.blocks_rom", "R11.counter_halt", probe_sent && probe_answered == 0 && returned < 0,
           nu >= 2 && grow, "probe_answered=%d,returned=%d", probe_answered, returned);
    t_fact("btcpu.uart.base", "R11.counter_halt", nu >= 2, 1, "%x,frames=%d", DF_BTCPU_UART_BASE,
           nu + F.n_t + F.n_p + F.n_l + F.n_x + F.n_e + F.n_a);
    t_fact("btcpu.uart.data_reg", "R11.counter_halt", nu >= 2 && grow, 1, "%x,frames=%d",
           DF_BTCPU_UART_DATA, nu + F.n_t + F.n_p + F.n_l + F.n_x + F.n_e + F.n_a);

    // ================================================ aa_control
    uint32_t *K = F.aa, *KW = F.aa + BSC_W_AAW, *KR = F.aa + BSC_W_AAR;
    int a_ok = F.n_a == 1 && F.u_at_a <= nu;
    t_note("'A' frame %d: Pi +%d ms after Launch_RAM, after %d status frames", F.n_a, a_ok ? (F.a_t - launch_t0) / 1000 : -1,
           F.u_at_a);
    t_note("AA register %x cold-start value (read at entry, before any write): %x", k_reg, K[BSC_W_AA_COLD]);
    t_note("wib_ctrl_reg read right after each window's command, OR of all: %x (bit 15 %d)", K[BSC_W_CTRL_OR],
           (K[BSC_W_CTRL_OR] & DF_BTRAD_LE_CTRL_AA_EN) != 0);
    for(int ph = 0; ph < 2; ph++) {
        uint32_t *c = ph ? KR : KW;
        t_note("control %s %x, ch 39: read back %x at phase start; %d windows, %d packets, %d CRC passes, %d "
               "no-header ends, %d end read-back mismatches", ph ? "AA" : "wrong AA", ph ? k_aa : k_wrong, c[BSC_AC_RB],
               c[BSC_AC_WIN], c[BSC_AC_PKTS], c[BSC_AC_PASS], c[BSC_AC_NOHDR], c[BSC_AC_MISM]);
    }
    int rb_w = KW[BSC_AC_RB] == k_wrong, rb_r = KR[BSC_AC_RB] == k_aa;
    int full = KW[BSC_AC_WIN] == BSC_AA_CTRL_WIN && KR[BSC_AC_WIN] == BSC_AA_CTRL_WIN && KW[BSC_AC_MISM] == 0 &&
               KR[BSC_AC_MISM] == 0 && (K[BSC_W_CTRL_OR] & DF_BTRAD_LE_CTRL_AA_EN);
    int ctl_rx = a_ok && KR[BSC_AC_PASS] > 0;          // the radio was receiving right after the wrong phase
    int aa_control = a_ok && rb_w && rb_r && full && KW[BSC_AC_PASS] == 0 && ctl_rx;
    t_check("R11.aa_control", aa_control, "register %x cold %x; wrong %x read back %x: %d pass (%d pkts) in %d "
            "windows; AA %x read back %x: %d pass in %d windows; bit 15 set %d", k_reg, K[BSC_W_AA_COLD], k_wrong,
            KW[BSC_AC_RB], KW[BSC_AC_PASS], KW[BSC_AC_PKTS], KW[BSC_AC_WIN], k_aa, KR[BSC_AC_RB], KR[BSC_AC_PASS],
            KR[BSC_AC_WIN], (K[BSC_W_CTRL_OR] & DF_BTRAD_LE_CTRL_AA_EN) != 0);
    t_result("r11_wrong_aa_pass", KW[BSC_AC_PASS]);
    t_result("r11_wrong_aa_pkts", KW[BSC_AC_PKTS]);
    t_result("r11_aa_pass", KR[BSC_AC_PASS]);
    t_fact("btrad.le.adv_acs_reg", "R11.aa_control", rb_w && rb_r && KW[BSC_AC_PASS] == 0 && KR[BSC_AC_PASS] > 0,
           ctl_rx && full, "%x,rb=%x/%x", k_reg, KW[BSC_AC_RB], KR[BSC_AC_RB]);
    t_fact("btrad.le.ctrl_aa_en", "R11.aa_control", (K[BSC_W_CTRL_OR] & DF_BTRAD_LE_CTRL_AA_EN) && KW[BSC_AC_PASS] == 0,
           ctl_rx && full, "%x,ctrl=%x", DF_BTRAD_LE_CTRL_AA_EN, K[BSC_W_CTRL_OR]);
    t_fact("btrad.le.adv_aa", "R11.aa_control", rb_r && KR[BSC_AC_PASS] > 0 && KW[BSC_AC_PASS] == 0,
           a_ok && rb_w && full, "%x,pass=%d,wrong=%d", k_aa, KR[BSC_AC_PASS], KW[BSC_AC_PASS]);
    t_fact("btrad.le.rx_acceptance", "R11.aa_control", KW[BSC_AC_PASS] == 0, ctl_rx && rb_w && full,
           "wrong_pkts=%d,pass=%d", KW[BSC_AC_PKTS], KW[BSC_AC_PASS]);
    t_fact("btrad.rf.freq_ch39", "R11.aa_control", KR[BSC_AC_PASS] > 0, a_ok && rb_r && full, "%x,pass=%d",
           DF_BTRAD_FREQ_CH39, KR[BSC_AC_PASS]);

    // ================================================ table
    uint32_t *A = F.A;
    unsigned dwin = A[BSC_W_DUMP_WIN], nlog = dwin < BSC_NLOG ? dwin : BSC_NLOG;
    unsigned lp = 0, lpass = 0, lfail = 0, ltab = 0, ltab_bad = 0, lch_tab[3] = { 0, 0, 0 }, lch_pass[3] = { 0, 0, 0 };
    unsigned lpdu_bad = 0, unflag = 0, ch_seq_bad = 0, txw_log = 0, aa_bad_log = 0, phy_hist[256];
    memset(phy_hist, 0, sizeof phy_hist);
    for(unsigned k = 0; k < F.log_n && k < BSC_NLOG; k++) {
        uint32_t w = F.log[k];
        unsigned ch = (w & BSC_L_CH_MASK) >> BSC_L_CH_SH, hdr = w >> 16, pdu = hdr & DF_BTRAD_HDR_PDU_TYPE_MASK;
        phy_hist[w & 0xFF]++;
        ch_seq_bad += ch != k % 3;
        txw_log += (w & DF_BTRAD_PHY_TX_DONE) != 0;
        aa_bad_log += (w & BSC_L_AA_BAD) != 0;
        if(!(w & BSC_L_PKT)) {
            unflag += (w & (BSC_L_CRC_OK | BSC_L_LONG | BSC_L_TABLE)) != 0;
            continue;
        }
        lp++;
        if(w & BSC_L_CRC_OK) {
            lpass++;
            lch_pass[ch]++;
            lpdu_bad += pdu > DF_BTRAD_PDU_ADV_SCAN_IND;
        } else
            lfail++;
        if(w & BSC_L_TABLE) {
            ltab++;
            lch_tab[ch]++;
            ltab_bad += !(w & BSC_L_CRC_OK) || !has_adva(pdu) || (hdr >> 8) < 6;
        }
    }
    int dump_ok = F.n_e == 1 && F.n_x == 1 && A[BSC_W_MAGIC] == BSC_MAGIC && dwin > 0 && F.log_n == nlog &&
                  F.log_gap == 0 && !A[BSC_W_LOG_FULL] && F.e_win == dwin && A[BSC_W_WINDOWS] == dwin;
    int log_ok = dump_ok && lp == A[BSC_W_PKTS] && lpass == A[BSC_W_PASS] && lfail == A[BSC_W_FAIL] &&
                 ltab == A[BSC_W_TABLED] && unflag == 0 && ch_seq_bad == 0 && F.e_pass == A[BSC_W_PASS] &&
                 F.e_fail == A[BSC_W_FAIL];
    t_note("dump at window %d (end frame %d ms after Launch_RAM): %d log entries received (gaps %d), "
           "log full %d, area frame %d, end frame %d", dwin, F.n_e ? (F.e_t - launch_t0) / 1000 : 0, F.log_n, F.log_gap,
           A[BSC_W_LOG_FULL], F.n_x, F.n_e);
    t_note("window log: hop order broken %d, %d packets, %d pass %d fail, %d tabled (not passing or no AdvA %d); "
           "equals the chip counters %d", ch_seq_bad, lp, lpass, lfail, ltab, ltab_bad, log_ok);
    t_note("window log: passes per channel %d/%d/%d, tabled per channel %d/%d/%d, passing with PDU type > 6: %d",
           lch_pass[0], lch_pass[1], lch_pass[2], lch_tab[0], lch_tab[1], lch_tab[2], lpdu_bad);
    t_note("area: windows %d (timeout %d, RX done without header %d), packets %d, pass %d fail %d (len>37 %d), "
           "tabled %d, entries %d (overflow %d)", A[BSC_W_WINDOWS], A[BSC_W_WIN_TO], A[BSC_W_WIN_NOHDR],
           A[BSC_W_PKTS], A[BSC_W_PASS], A[BSC_W_FAIL], A[BSC_W_LEN_BAD], A[BSC_W_TABLED], A[BSC_W_NADV],
           A[BSC_W_ADV_OVER]);
    for(int c = 0; c < 3; c++)
        t_note("area channel %d: windows %d packets %d CRC pass %d", 37 + c, A[BSC_W_CH_WIN + c],
               A[BSC_W_CH_PKTS + c], A[BSC_W_CH_PASS + c]);
    unsigned mism_fr = 0;
    for(unsigned i = 0; i < nu; i++)
        mism_fr += F.mism[i] != 0;
    int aa_win = dump_ok && aa_bad_log == 0 && A[BSC_W_AA_MISM] == 0 && A[BSC_W_AA_LAST] == k_aa && nu > 0 &&
                 mism_fr == 0 && (A[BSC_W_CTRL_OR] & DF_BTRAD_LE_CTRL_AA_EN);
    t_note("AA per window: written %x before each of %d scan windows; read back != AA at window end: %d (log %d, "
           "status frames with nonzero count %d); last read-back %x", k_aa, A[BSC_W_WINDOWS], A[BSC_W_AA_MISM],
           aa_bad_log, mism_fr, A[BSC_W_AA_LAST]);
    t_note("area: first CRC pass %d us after start (ch 37: %d us); UART waits timed out %d; records %d",
           A[BSC_W_FIRST], A[BSC_W_FIRST37], A[BSC_W_TXWAIT_TO], A[BSC_W_RECS]);
    // records: the host recomputes the CRC of the first packets from their bytes
    unsigned nrec = F.rec_seen, r_agree = 0, r_wrong = 0, r_ok = 0;
    for(unsigned k = 0; k < nrec; k++) {
        uint8_t b[2 + 4 * BSC_R_NPAY];
        unsigned n = rec_bytes(F.rec[k], b);
        int chip_ok = (F.rec[k][BSC_R_INFO] & BSC_I_CRC_OK) != 0, host_ok = n && crc24(DF_BTRAD_ADV_CRC_INIT, b, n) == 0;
        r_agree += chip_ok == host_ok;
        r_ok += host_ok;
        r_wrong += n && crc24(CRC_WRONG, b, n) == 0;
    }
    t_note("records %d (area says %d): host CRC-24 (init %x) agrees with the chip %d, host pass %d, pass with "
           "wrong preset %x: %d", nrec, A[BSC_W_RECS], DF_BTRAD_ADV_CRC_INIT, r_agree, r_ok, CRC_WRONG, r_wrong);
    // our table
    unsigned nadv = A[BSC_W_NADV] < BSC_NADV ? A[BSC_W_NADV] : BSC_NADV, t_sum = 0, t_ch[3] = { 0, 0, 0 };
    unsigned t_chsum_bad = 0, tab_miss = 0;
    t_note("OUR TABLE (our program on the BT CPU, frames after 15 s): # address type pdu channels n(37/38/39) "
           "rssi min/mean/max (dBm, AGC byte + offset %d)", rssi_off);
    for(unsigned k = 0; k < nadv; k++) {
        if(!F.tab_seen[k]) {
            tab_miss++;
            continue;
        }
        const uint8_t *e = F.tab[k];
        unsigned cnt = tw(e, BSC_A_COUNT), c0 = tw(e, BSC_A_CH37), c1x = tw(e, BSC_A_CH38), c2x = tw(e, BSC_A_CH39);
        t_sum += cnt;
        t_ch[0] += c0; t_ch[1] += c1x; t_ch[2] += c2x;
        t_chsum_bad += c0 + c1x + c2x != cnt;
        char as[18], chs[12];
        addr_str(as, e);
        chs[0] = 0;
        if(c0) strcat(chs, "37,");
        if(c1x) strcat(chs, "38,");
        if(c2x) strcat(chs, "39,");
        if(chs[0]) chs[strlen(chs) - 1] = 0;
        unsigned pdu = e[7] & 7;
        int mean = cnt ? (int)tw(e, BSC_A_AGCSUM) / (int)cnt + rssi_off : 0;
        t_note("OWN %d %s %s %s ch %s n %d (%d/%d/%d) rssi %d/%d/%d", k + 1, as, at_name[e[6] & 1],
               pdu < 5 ? pdu_name[pdu] : "?", chs, cnt, c0, c1x, c2x, (int8_t)e[24] + rssi_off, mean,
               (int8_t)e[25] + rssi_off);
    }
    unsigned n_ch = (A[BSC_W_CH_PASS] > 0) + (A[BSC_W_CH_PASS + 1] > 0) + (A[BSC_W_CH_PASS + 2] > 0);
    int tab_cons = log_ok && t_sum == ltab && t_ch[0] == lch_tab[0] && t_ch[1] == lch_tab[1] && t_ch[2] == lch_tab[2] &&
                   t_chsum_bad == 0 && ltab_bad == 0 && A[BSC_W_ADV_OVER] == 0 && tab_miss == 0 && F.tab_dup == 0 &&
                   F.n_t == nadv && F.e_nadv == A[BSC_W_NADV];
    t_note("table counts %d = tabled CRC-passing log entries %d; per channel %d/%d/%d; entries with channel sum "
           "!= count %d; table frames %d (missing %d, dup %d)", t_sum, ltab, t_ch[0], t_ch[1], t_ch[2],
           t_chsum_bad, F.n_t, tab_miss, F.tab_dup);
    // the reference's three strongest in our table (by address)
    unsigned top_in = 0;
    for(int t = 0; t < 3; t++) {
        if(top[t] < 0)
            continue;
        int f = -1;
        for(unsigned k = 0; k < nadv && f < 0; k++)
            if(F.tab_seen[k] && !memcmp(F.tab[k], ref[top[t]].a, 6))
                f = k;
        char a[18];
        addr_str(a, ref[top[t]].a);
        t_note("reference strongest %d %s: in our table %s (entry %d)", t + 1, a, f >= 0 ? "YES" : "no", f + 1);
        top_in += f >= 0;
    }
    unsigned in_ref = 0;
    for(unsigned k = 0; k < nadv; k++)
        for(unsigned j = 0; j < n_ref; j++)
            if(F.tab_seen[k] && !memcmp(F.tab[k], ref[j].a, 6)) {
                in_ref++;
                break;
            }
    t_note("our table holds %d of the reference's 3 strongest addresses; %d of our %d addresses are in the "
           "reference's %d", top_in, in_ref, nadv, n_ref);
    t_result("r11_top3_in_own", top_in);
    t_result("r11_own_addresses", nadv);
    t_result("r11_own_channels", n_ch);
    // the chip starts the dump once its timer says RUN_TICKS have passed since the controls ended ('A' frame)
    int ran_full = dump_ok && a_ok && A[BSC_W_DONE] == 0 && F.e_t - F.a_t >= RUN_TICKS;   // DONE: set only on a return
    int table = ran_full && aa_win && tab_cons && nadv >= 3 && n_ch >= 2 && r_agree == nrec && nrec > 0 && r_wrong == 0 &&
                lpdu_bad == 0 && halt_ready();
    t_check("R11.table", table, "table after %d ms, scanning on (2 more frames, counter %d -> %d); %d addresses, "
            "passes per channel %d/%d/%d (%d channels); every counted packet passed our CRC %d with AA %x in its "
            "window %d; host CRC %d/%d; %d of the reference's top 3", (F.e_t - launch_t0) / 1000,
            F.cnt[F.u_at_e < nu ? F.u_at_e : 0], last, nadv, A[BSC_W_CH_PASS], A[BSC_W_CH_PASS + 1],
            A[BSC_W_CH_PASS + 2], n_ch, tab_cons, k_aa, aa_win, r_agree, nrec, top_in);
    t_fact("btrad.le.adv_crc_init", "R11.table", lpass > 0 && r_ok > 0 && r_agree == nrec, r_wrong == 0 && dump_ok,
           "%x,pass=%d,wrong_init_pass=%d", DF_BTRAD_ADV_CRC_INIT, lpass, r_wrong);
    t_fact("btrad.le.adv_aa", "R11.table", lpass > 0 && aa_win, aa_control && dump_ok, "%x,pass=%d,mism=%d", k_aa,
           lpass, A[BSC_W_AA_MISM]);
    t_fact("btrad.rf.freq_ch37", "R11.table", A[BSC_W_CH_PASS] > 0, ran_full, "%x,pass=%d", DF_BTRAD_FREQ_CH37,
           A[BSC_W_CH_PASS]);
    t_fact("btrad.rf.freq_ch38", "R11.table", A[BSC_W_CH_PASS + 1] > 0, ran_full, "%x,pass=%d", DF_BTRAD_FREQ_CH38,
           A[BSC_W_CH_PASS + 1]);
    t_fact("btrad.rf.freq_ch39", "R11.table", A[BSC_W_CH_PASS + 2] > 0, ran_full, "%x,pass=%d", DF_BTRAD_FREQ_CH39,
           A[BSC_W_CH_PASS + 2]);
    t_fact("btcpu.ram.free_region", "R11.zeroed", zero_ok && log_ok, dump_ok, "used=%x-%x,%x-%x", BSC_AREA,
           BSC_LOAD + BSC_IMG_MAX - 1, BSC_LOG, BSC_LOG + BSC_NLOG * 4 - 1);

    // ================================================ halt
    int halt = counter && stop && bt_rb2 == !BT_ON_LV && wl_rb2 == 0 && valid_after == 0 && hs2 && st_reset2 == 0 && rd2 &&
               c1 == c2 && c1 <= last && ver_ok;
    t_check("R11.counter_halt", halt, "grows %d (%d frames, first after launch %d); counter %d -> %d in 2 frames after "
            "the table; powered down mid-scan (BT_ON %d WL_ON "
            "%d); valid frames in 3 s: %d (%d bytes, %d line errors); after power-up+Reset counter %d / %d 1 s apart "
            "(<= %d)", grow, nu, first_after, F.cnt[F.u_at_e < nu ? F.u_at_e : 0], last, bt_rb2, wl_rb2, valid_after, nb_after, ne_after,
            c1, c2, last);
    t_fact("btbrd.power_off.driver_hold_ms", "R11.counter_halt", halt, stop, "%d,frames_after=%d", DF_BTBRD_POWER_OFF_HOLD_MS,
           valid_after);
    t_fact("btbrd.power_off.no_state_retained", "R11.counter_halt", pre_ok && c_pre != last && img_gone, stop && last > 0,
           "counter=%d,last=%d,image_gone=%d", c_pre, last, img_gone);
    // 0x210000 is outside our regions, so R9 writes no marker there: nothing here can show the zeroing
    t_fact("btcpu.ram.load_zeroed", "R11.counter_halt", pre_ok && c_pre == 0, 0, "no_marker,counter_before_reset=%d", c_pre);

    // ================================================ no_tx
    int src_clean = NOTX_BT_SCAN_SRC_HITS == 0 && NOTX_BT_SCAN_BIN_HITS == 0 && NOTX_BT_SCAN_CMD_BAD == 0 &&
                    NOTX_LE_WINDOW_REGS_SRC_HITS == 0;
    for(unsigned v = 0; v < 256; v++)
        if(phy_hist[v])
            t_note("our scan: phy_status %x at the end of %d logged windows", v, phy_hist[v]);
    t_note("TX_DONE: %d of %d logged windows; area at the dump %d (phy_status OR %x); last status frame %d of %d "
           "windows (Pi %d ms before the power-down)", txw_log, F.log_n, A[BSC_W_TXDONE], A[BSC_W_PHY_OR], last_txd,
           nu ? F.win[nu - 1] : 0, nu ? (t_off - F.host[nu - 1]) / 1000 : -1);
    t_note("commands: %d sent, %d completions; refused %d (Write_RAM outside our regions after the power cycle %d, "
           "Download_Minidriver %d, active scan %d, not on the allow-list %d); scan params %d, scan enable %d, "
           "Write_RAM %d, Read_RAM %d, Launch_RAM %d", n_cmds, n_cmds_ok, c_refused, c_wr_out, c_minidrv, c_active,
           c_notallowed, c_scanparams, c_scanen, c_wr, c_rd, c_launch);
    t_note("control phases: TX_DONE in %d of %d windows", A[BSC_W_AAC_TXDONE], KW[BSC_AC_WIN] + KR[BSC_AC_WIN]);
    int notx = log_ok && F.log_n > 0 && txw_log == 0 && A[BSC_W_TXDONE] == 0 && A[BSC_W_AAC_TXDONE] == 0 && a_ok && !(A[BSC_W_PHY_OR] & DF_BTRAD_PHY_TX_DONE) &&
               nu > 0 && last_txd == 0 && src_clean && c_active == 0 && c_notallowed == 0 && c_minidrv == 0 &&
               c_scanparams == 1;
    t_check("R11.no_tx", notx, "TX_DONE in %d logged windows, %d at the dump, %d in the last frame (%d windows); "
            "fence clean %d; commands: active scan %d, not allowed %d, scan params sent %d (all type 0x00)", txw_log,
            A[BSC_W_TXDONE], last_txd, nu ? F.win[nu - 1] : 0, src_clean, c_active, c_notallowed, c_scanparams);
    t_fact("btrad.bcs.phy_status.tx_done", "R11.no_tx", txw_log == 0 && last_txd == 0, 0, "tx_done=%d/%d",
           last_txd, nu ? F.win[nu - 1] : 0);

    // ================================================ power_cycle (decided now: covers every later command)
    int power_cycle = pc_ok && c_refused == refused0 && c_wr_out == 0 && c_minidrv == 0;
    t_check("R11.power_cycle", power_cycle, "BT_ON/WL_ON read back low %d/%d, held %d ms, handshake %d, reset %d, "
            "name \"%s\", bitmap nonzero %d; since then Write_RAM outside our regions %d, Download_Minidriver %d",
            bt_rb, wl_rb, DF_BTBRD_POWER_OFF_HOLD_MS, hs1, st_reset1, name1, bm_nz, c_wr_out, c_minidrv);
    t_fact("btcpu.patchram.off_without_patch", "R11.power_cycle", bm_ok && bm_nz == 0, name1_ok, "nonzero=%d", bm_nz);
    // the power cycle wiped the reference scan's controller: a fresh boot (patch bitmap zero, boot name)
    t_fact("btbrd.power_off.no_state_retained", "R11.power_cycle", no_patch, hs1 && st_reset1 == 0,
           "name=%s,bitmap_nz=%d", name1_ok ? "boot" : "none", bm_nz);
    t_fact("btbrd.power_off.driver_hold_ms", "R11.power_cycle", hs1 && st_reset1 == 0, bt_rb == !BT_ON_LV && wl_rb == 0,
           "%d", DF_BTBRD_POWER_OFF_HOLD_MS);

    // ================================================ power down
    uart_down();
    drive_out(BT_ON, !BT_ON_LV);
    drive_out(WL_ON, 0);
    t_note("end: BT_ON lev %d WL_ON lev %d; %d commands, %d completions (by design missing: Launch_RAM and the "
           "probe), %d line errors, %d ring drops, %d stray bytes, %d other events", host_gpio_read(BT_ON),
           host_gpio_read(WL_ON), n_cmds, n_cmds_ok, line_err, dropped, stray, other_evts);
    lpo_note("end");
    host_bulk_tx("r11_log", F.log, F.log_n * BSC_LOG_LEN);
    host_bulk_tx("r11_rec", F.rec, nrec * BSC_REC_LEN);
    host_bulk_tx("r11_table", F.tab, nadv * BSC_ADV_LEN);
    for(unsigned q = CTS0; q <= RXD0; q++)
        host_gpio_fsel(q, entry_fsel[q]);
    t_end();
}
