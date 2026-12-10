// R6: load our own Cortex-M3 image into the WLAN chip's RAM, run it, read back "hello world"
// and a running counter, then put the CPU back in reset and see the counter stop.
//
//   R6.image          the chip image (chip/hello-cm3.c, built in this make, embedded as
//                     hello_cm3_bin): size, vector word 0 (SP, in RAM), word 1 (reset, odd, in
//                     the image).  Control: the image bytes hold no "hello world" (nor "hello").
//   R6.load           CM3 held, SOCRAM prepared as in R5 (wsoc.cm3.passive_seq_whd); image at
//                     RAM 0 read back with 0 mismatching bytes
//   R6.zero           result area (include/hello-cm3.h) written with zeros, read back all zero
//   R6.release        wsoc.cm3.active_seq: SOCRAM core-up; ChipClockCSR; SDIO core intstatus
//                     read / write 0xFFFFFFFF / read; ARM_CM3 reset sequence; core-up
//   R6.ran            within 100 ms the reset-entry marker and the done word read as expected
//   R6.hello          the text buffer reads "hello world"
//   R6.counter_runs   counter read twice 100 ms apart grows
//   R6.counter_stops  ARM_CM3 disable (RESET_CTL bit 0 = 1), counter read twice 100 ms apart
//                     unchanged, text still "hello world" (control: counter_runs used the same
//                     delay and saw growth)
//
// Chip-side writes: CMD52 to FBR1 block size, CCCR IOEN, F1 SBADDR LOW/MID/HIGH, ChipClockCSR
// (wl_cmd52_write refuses the SPROM range); backplane writes only to the ARM_CM3 and SOCRAM
// wrapper IOCTL / RESET_CTL, SOCRAM bankidx / bankpda, the SDIO core intstatus, and chip RAM
// (wl_bp_bulk accepts RAM only).  wl_bp_write32 refuses all of ChipCommon (OTP/SROM).  Nothing
// touches the radio.  Ends with the ARM held, WL_ON low, the card clock off and the pins back.
#include "wl-sdio.h"
#include "dtest.h"
#include "hello-cm3.h"
#include "hello-cm3-image.h"    // generated: unsigned char hello_cm3_bin[], unsigned int hello_cm3_bin_len

#define OFF_MS        20        // our choice: WL_ON low time (>= wbrd.wl_reg_on.min_off_ms), as R3-R5
#define RUN_WAIT_MS   100       // R6.ran: the rung's limit
#define CNT_DELAY_MS  100       // R6.counter_runs / counter_stops: the rung's delay
#define IMG_MAX       4096      // our choice: buffer for the padded image (the image is far smaller)
#define BANK3         3         // wsoc.socram.bank3_remap_disable: bankidx = 3
#define BANKPDA_VAL   0         // ... bankpda = 0
#define LAST_WORD     (DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC - 4)      // wsoc.ram.nvram_tail

#define ARM_IOCTL     (DF_WSOC_ARM_WRAP + DF_WSOC_WRAP_IOCTL)
#define ARM_RESETCTL  (DF_WSOC_ARM_WRAP + DF_WSOC_WRAP_RESETCTL)
#define SR_BANKIDX    (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKIDX)
#define SR_BANKPDA    (DF_WSOC_SOCRAM_BASE + DF_WSOC_SOCRAM_BANKPDA)
#define SD_INTSTATUS  (DF_WSOC_SDIO_CORE_BASE + DF_WSOC_SDIO_INTSTATUS)

#define A_MARKER      (HELLO_AREA + HELLO_OFF_MARKER)
#define A_ENTRY_SP    (HELLO_AREA + HELLO_OFF_ENTRY_SP)
#define A_DONE        (HELLO_AREA + HELLO_OFF_DONE)
#define A_COUNTER     (HELLO_AREA + HELLO_OFF_COUNTER)
#define A_FAULT       (HELLO_AREA + HELLO_OFF_FAULT)
#define A_TEXT        (HELLO_AREA + HELLO_OFF_TEXT)

#define FIELD(w, m)   (((w) & (m)) >> __builtin_ctz(m))

static wl_bringup_t bu;
static wl_core_log_t sr_up, arm_l, sr_l, arm_rel, arm_stop;
static uint8_t img[IMG_MAX], rimg[IMG_MAX];
static uint8_t zbuf[HELLO_AREA_SIZE], zrb[HELLO_AREA_SIZE];
static uint8_t txt1[HELLO_TEXT_SIZE], txt2[HELLO_TEXT_SIZE];

static uint32_t le32(const uint8_t *b) { return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24); }
static unsigned mism(const uint8_t *a, const uint8_t *b, unsigned len, int *first) {
    unsigned n = 0;
    *first = -1;
    for(unsigned i = 0; i < len; i++)
        if(a[i] != b[i]) { if(*first < 0) *first = i; n++; }
    return n;
}
// number of places <s> (len n) occurs in b[0..len)
static unsigned count_str(const uint8_t *b, unsigned len, const char *s, unsigned n) {
    unsigned c = 0;
    for(unsigned i = 0; i + n <= len; i++) {
        unsigned j = 0;
        while(j < n && b[i + j] == (uint8_t)s[j])
            j++;
        if(j == n)
            c++;
    }
    return c;
}
static int text_ok(const uint8_t *t) {
    return count_str(t, HELLO_TEXT_LEN, HELLO_TEXT, HELLO_TEXT_LEN) == 1 && t[HELLO_TEXT_LEN] == 0;
}
static void print_text(const char *what, uint32_t a, const uint8_t *t, int rc) {
    char s[HELLO_TEXT_SIZE + 1];
    for(unsigned i = 0; i < HELLO_TEXT_SIZE; i++)
        s[i] = (t[i] >= 0x20 && t[i] < 0x7F) ? t[i] : '.';
    s[HELLO_TEXT_SIZE] = 0;
    t_note("%s @%x (rc %d): bytes %x %x %x %x  %x %x %x %x  %x %x %x %x  %x %x %x %x  text \"%s\"", what, a, rc,
           t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8], t[9], t[10], t[11], t[12], t[13], t[14], t[15], s);
}
static void print_log(const char *who, const wl_core_log_t *l) {
    t_note("%s wrapper %x: disable %s, set polls %d (ok %d), RESET_CTL=0 writes %d (ok %d)", who, l->wrap,
           l->skipped ? "skipped (RESET_CTL bit 0 already set)" : "run", l->set_polls, l->set_ok,
           l->clr_tries, l->clr_ok);
    for(unsigned i = 0; i < l->n; i++)
        t_note("%s   write %s @%x = %x rc=%d -> IOCTL=%x RESET_CTL=%x", who, l->e[i].what, l->e[i].addr,
               l->e[i].wr, l->e[i].rc, l->e[i].ioctl, l->e[i].rst);
}
static void print_bulk(const char *what, int rc, const wl_bulk_t *s, uint32_t a, unsigned len) {
    t_note("%s %x+%x: rc=%d windows %d cmds %d blocks %d tail %d (err @%x; last irq %x resp %x stage %d)",
           what, a, len, rc, s->windows, s->cmds, s->blocks, s->tail_bytes, s->err_addr, s->d.interrupt,
           s->d.resp0, s->d.stage);
}
// counter read with its Pi timestamp
static int read_cnt(uint32_t *v, uint32_t *t) {
    *v = 0xEEEEEEEE;
    int rc = wl_bp_read32(A_COUNTER, v, 0);
    *t = timer_get_usec();
    return rc;
}

void notmain(void) {
    t_begin("R6");
    unsigned fsel_entry[6];
    for(unsigned p = HOST_SDIO_PIN_FIRST; p <= HOST_SDIO_PIN_LAST; p++)
        fsel_entry[p - HOST_SDIO_PIN_FIRST] = host_gpio_fsel_get(p);
    t_note("entry: WL_ON fsel=%d level=%d; BT_ON fsel=%d level=%d", host_gpio_fsel_get(WL_ON_PIN),
           host_gpio_read(WL_ON_PIN), host_gpio_fsel_get(WL_BT_PIN), host_gpio_read(WL_BT_PIN));

    // ---------------------------------------------------------- R6.image (no hardware needed)
    unsigned ilen = hello_cm3_bin_len;
    unsigned plen = (ilen + 3) & ~3u;
    int img_fits = ilen >= 8 && plen <= IMG_MAX && plen <= HELLO_STACK_TOP && HELLO_STACK_TOP <= HELLO_AREA;
    if(img_fits) {
        memcpy(img, hello_cm3_bin, ilen);
        memset(img + ilen, 0, plen - ilen);
    }
    uint32_t vsp = img_fits ? le32(&img[0]) : 0, vrst = img_fits ? le32(&img[4]) : 0;
    unsigned n_hw = count_str(hello_cm3_bin, ilen, HELLO_TEXT, HELLO_TEXT_LEN);
    unsigned n_hello = count_str(hello_cm3_bin, ilen, "hello", 5);
    t_note("image: %d bytes (padded %d) built from chip/hello-cm3.c; word0 (initial SP) %x, word1 (reset) %x",
           ilen, plen, vsp, vrst);
    t_note("image: words 2-6 (NMI..UsageFault) %x %x %x %x %x", le32(&img[8]), le32(&img[12]), le32(&img[16]),
           le32(&img[20]), le32(&img[24]));
    t_note("image control: \"hello world\" occurs %d times, \"hello\" %d times in the %d image bytes", n_hw, n_hello,
           ilen);
    int sp_ok = vsp > DF_WSOC_RAM_BASE && vsp <= DF_WSOC_RAM_BASE + DF_WSOC_RAM_SIZE_DOC && !(vsp & 7)
             && vsp == HELLO_STACK_TOP;
    int rst_ok = (vrst & 1) && (vrst & ~1u) >= 4 * 7 && (vrst & ~1u) < ilen;
    t_note("image: SP inside RAM %d, reset handler odd and inside the image %d", sp_ok, rst_ok);
    int image_ok = img_fits && sp_ok && rst_ok;
    int image_ctl = n_hw == 0 && n_hello == 0;

    unsigned rel = host_sdio_alt_bank_release();
    int hr = host_sdio_init();
    t_note("host_sdio_init rc=%d; GPIO 48-53 released from ALT3 mask=%x", hr, rel);
    if(!t_check("R6.setup", hr == 0, "host SDIO init rc=%d", hr))
        goto out;
    if(!t_check("R6.setup", img_fits, "image fits: %d bytes", ilen))
        goto out;

    // ---------------------------------------------------------- bring-up (R1-R4 path)
    int br = wl_bringup(OFF_MS, &bu);
    t_note("bringup rc=%d: WL_ON low %d us; ident step %d OCR(R4) %x RCA %x; FBR1 blksize rb %x %x",
           br, bu.low_us, bu.c.step, bu.c.r4_ready, bu.c.rca, bu.blk_rd[0], bu.blk_rd[1]);
    t_note("bringup: IOEN rb %x; IORDY %x after %d us; ChipClockCSR pre %x req rb %x avail %x, final %x",
           bu.ioen_rb, bu.iordy, bu.iordy_us, bu.csr_pre, bu.csr_rb, bu.csr_avail, bu.csr_final);
    t_note("bringup: chipid rc=%d word=%x (chip %d rev %d)", bu.id_rc, bu.id, FIELD(bu.id, DF_WSOC_CHIPID_ID_MASK),
           FIELD(bu.id, DF_WSOC_CHIPID_REV_MASK));
    if(!t_check("R6.setup", br == 0, "bring-up to the backplane rc=%d", br))
        goto out;
    uint32_t sio0, srs0;
    wl_core_state(DF_WSOC_SOCRAM_WRAP, &sio0, &srs0);
    t_note("SOCRAM wrapper as found: IOCTL=%x RESET_CTL=%x core-up %s", sio0, srs0,
           wl_core_is_up(sio0, srs0) ? "PASSES" : "FAILS");
    if(!wl_core_is_up(sio0, srs0)) {
        wl_core_reset(DF_WSOC_SOCRAM_WRAP, 0, 0, 0, &sr_up);
        print_log("bringup SOCRAM reset", &sr_up);
    }

    // ---------------------------------------------------------- R6.load: hold + prepare (R5) + load
    uint32_t aio0, ars0;
    wl_core_state(DF_WSOC_ARM_WRAP, &aio0, &ars0);
    t_note("ARM_CM3 wrapper as found: IOCTL=%x RESET_CTL=%x core-up %s", aio0, ars0,
           wl_core_is_up(aio0, ars0) ? "PASSES" : "FAILS");
    wl_core_disable(DF_WSOC_ARM_WRAP, 0, 0, &arm_l);           // passive_seq_whd: disable ARM
    print_log("ARM_CM3 hold", &arm_l);
    uint32_t aio1, ars1;
    int arm_rc1 = wl_core_state(DF_WSOC_ARM_WRAP, &aio1, &ars1);
    int held = arm_rc1 == 0 && (ars1 & DF_WSOC_RESETCTL_RESET);
    wl_core_reset(DF_WSOC_SOCRAM_WRAP, 0, 0, 0, &sr_l);        // ... disable + reset SOCRAM
    print_log("SOCRAM reset (CM3 held)", &sr_l);
    uint32_t sio2, srs2;
    int sr_rc2 = wl_core_state(DF_WSOC_SOCRAM_WRAP, &sio2, &srs2);
    int sr_ok = sr_rc2 == 0 && wl_core_is_up(sio2, srs2);
    uint32_t bx_rb = 0xEEEEEEEE, pda_rb = 0xEEEEEEEE;
    int bx_rc = wl_bp_write32(SR_BANKIDX, BANK3, 0);           // ... bankidx = 3, bankpda = 0
    int bxr_rc = wl_bp_read32(SR_BANKIDX, &bx_rb, 0);
    int pda_rc = wl_bp_write32(SR_BANKPDA, BANKPDA_VAL, 0);
    int pdar_rc = wl_bp_read32(SR_BANKPDA, &pda_rb, 0);
    t_note("prep: ARM IOCTL=%x RESET_CTL=%x (held %d); SOCRAM IOCTL=%x RESET_CTL=%x (up %d); bankidx w%x rc %d rb %x (rc %d); bankpda w%x rc %d rb %x (rc %d)",
           aio1, ars1, held, sio2, srs2, sr_ok, BANK3, bx_rc, bx_rb, bxr_rc, BANKPDA_VAL, pda_rc, pda_rb, pdar_rc);
    int prep_ok = held && sr_ok && bx_rc == 0 && bxr_rc == 0 && bx_rb == BANK3 && pda_rc == 0 && pdar_rc == 0
               && pda_rb == BANKPDA_VAL;
    uint32_t lw_pre = 0xEEEEEEEE;
    int lw_rc0 = wl_bp_read32(LAST_WORD, &lw_pre, 0);

    wl_bulk_t s;
    uint32_t t0 = timer_get_usec();
    int w_rc = wl_bp_bulk(1, DF_WSOC_RAM_BASE, img, plen, &s);
    uint32_t w_us = t_since(t0);
    print_bulk("image write", w_rc, &s, DF_WSOC_RAM_BASE, plen);
    memset(rimg, 0, plen);
    int r_rc = wl_bp_bulk(0, DF_WSOC_RAM_BASE, rimg, plen, &s);
    print_bulk("image read-back", r_rc, &s, DF_WSOC_RAM_BASE, plen);
    int fi;
    unsigned mi = mism(img, rimg, plen, &fi);
    t_note("load: %d bytes written at %x in %d us; read back: mismatching bytes %d (first at %d); RAM word0 %x word1 %x",
           plen, DF_WSOC_RAM_BASE, w_us, mi, fi, le32(&rimg[0]), le32(&rimg[4]));
    int load_ok = prep_ok && w_rc == 0 && r_rc == 0 && mi == 0;

    // ---------------------------------------------------------- R6.zero
    memset(zbuf, 0, sizeof zbuf);
    // poison the read buffer so an all-zero read-back is data, not the buffer's initial state
    memset(zrb, 0xA5, sizeof zrb);
    int zw_rc = wl_bp_bulk(1, HELLO_AREA, zbuf, HELLO_AREA_SIZE, &s);
    int zr_rc = wl_bp_bulk(0, HELLO_AREA, zrb, HELLO_AREA_SIZE, &s);
    unsigned nz = 0;
    for(unsigned i = 0; i < HELLO_AREA_SIZE; i++)
        if(zrb[i]) nz++;
    int area_ok = HELLO_AREA >= plen && HELLO_AREA + HELLO_AREA_SIZE <= LAST_WORD;
    t_note("zero: result area %x size %x (marker +%x, entry SP +%x, done +%x, counter +%x, fault +%x, text +%x); end %x, last RAM word %x untouched by layout %d",
           HELLO_AREA, HELLO_AREA_SIZE, HELLO_OFF_MARKER, HELLO_OFF_ENTRY_SP, HELLO_OFF_DONE, HELLO_OFF_COUNTER,
           HELLO_OFF_FAULT, HELLO_OFF_TEXT, HELLO_AREA + HELLO_AREA_SIZE, LAST_WORD, area_ok);
    t_note("zero: write rc=%d, read-back rc=%d, non-zero bytes %d of %d -> %s (before the CPU is released)", zw_rc,
           zr_rc, nz, HELLO_AREA_SIZE, (zw_rc == 0 && zr_rc == 0 && nz == 0) ? "ALL ZERO" : "NOT ZERO");
    int zero_ok = zw_rc == 0 && zr_rc == 0 && nz == 0 && area_ok;

    // ---------------------------------------------------------- R6.release (wsoc.cm3.active_seq)
    uint32_t sio3, srs3;
    int sr_rc3 = wl_core_state(DF_WSOC_SOCRAM_WRAP, &sio3, &srs3);
    int sr_up3 = sr_rc3 == 0 && wl_core_is_up(sio3, srs3);
    t_note("release 1: SOCRAM IOCTL=%x RESET_CTL=%x (rc %d) core-up %s", sio3, srs3, sr_rc3,
           sr_up3 ? "PASSES" : "FAILS");
    uint8_t csr = 0;
    int csr_rc = wl_cmd52_read(1, DF_F1_CHIPCLKCSR, &csr, 0);
    int alp = csr_rc == 0 && (csr & DF_CLKCSR_ALP_AVAIL);
    t_note("release 2: ChipClockCSR @%x = %x (rc %d), ALP_AVAIL (%x) %s", DF_F1_CHIPCLKCSR, csr, csr_rc,
           DF_CLKCSR_ALP_AVAIL, alp ? "set" : "CLEAR");
    uint32_t is0 = 0xEEEEEEEE, is1 = 0xEEEEEEEE;
    int is_rc0 = wl_bp_read32(SD_INTSTATUS, &is0, 0);
    int is_wrc = wl_bp_write32(SD_INTSTATUS, DF_WSOC_SDIO_INTSTATUS_CLEAR_ALL, 0);
    int is_rc1 = wl_bp_read32(SD_INTSTATUS, &is1, 0);
    t_note("release 3: SDIO intstatus @%x = %x (rc %d); write %x rc=%d; then %x (rc %d)", SD_INTSTATUS, is0, is_rc0,
           DF_WSOC_SDIO_INTSTATUS_CLEAR_ALL, is_wrc, is1, is_rc1);
    int is_ok = is_rc0 == 0 && is_wrc == 0 && is_rc1 == 0;
    // ARM_CM3 out of reset: wl_core_reset with RESET_CTL already 1 skips the disable, writes
    // IOCTL=FGC|CLK, RESET_CTL=0 (the CPU starts here), IOCTL=CLK (wsoc.wrap.reset_seq).
    uint32_t t_rel = timer_get_usec();
    wl_core_reset(DF_WSOC_ARM_WRAP, 0, 0, 0, &arm_rel);
    // R6.ran: poll the marker and the done word for up to RUN_WAIT_MS after the release began
    uint32_t mk = 0, dn = 0, t_mk = 0, t_dn = 0;
    unsigned polls = 0;
    int poll_rc = 0;
    while(t_since(t_rel) < RUN_WAIT_MS * 1000u) {
        polls++;
        if(!t_mk) {
            poll_rc |= wl_bp_read32(A_MARKER, &mk, 0);
            if(mk == HELLO_MARKER) t_mk = t_since(t_rel);
        }
        if(!t_dn) {
            poll_rc |= wl_bp_read32(A_DONE, &dn, 0);
            if(dn == HELLO_DONE) t_dn = t_since(t_rel);
        }
        if(t_mk && t_dn)
            break;
    }
    uint32_t t_poll_end = t_since(t_rel);
    print_log("release 4: ARM_CM3 reset", &arm_rel);
    uint32_t aio4, ars4;
    int arm_rc4 = wl_core_state(DF_WSOC_ARM_WRAP, &aio4, &ars4);
    int arm_up = arm_rc4 == 0 && wl_core_is_up(aio4, ars4);
    t_note("release 5: ARM_CM3 IOCTL @%x = %x, RESET_CTL @%x = %x (rc %d); core-up %s", ARM_IOCTL, aio4,
           ARM_RESETCTL, ars4, arm_rc4, arm_up ? "PASSES" : "FAILS");
    const wl_wlog_t *e = arm_rel.e;     // e[i].addr is the full backplane address
    int seq_ok = arm_rel.skipped && arm_rel.n == 3
              && e[0].wr == (DF_WSOC_IOCTL_FGC | DF_WSOC_IOCTL_CLK) && e[0].addr == ARM_IOCTL
              && e[1].wr == 0 && e[1].addr == ARM_RESETCTL
              && e[2].wr == DF_WSOC_IOCTL_CLK && e[2].addr == ARM_IOCTL
              && e[0].rc == 0 && e[1].rc == 0 && e[2].rc == 0 && arm_rel.clr_ok;
    t_note("release: sequence IOCTL=FGC|CLK, RESET_CTL=0, IOCTL=CLK as written %d (log entries %d, RESET_CTL=0 writes %d)",
           seq_ok, arm_rel.n, arm_rel.clr_tries);

    // ---------------------------------------------------------- R6.ran
    uint32_t esp = 0xEEEEEEEE, flt = 0xEEEEEEEE;
    int esp_rc = wl_bp_read32(A_ENTRY_SP, &esp, 0);
    int flt_rc = wl_bp_read32(A_FAULT, &flt, 0);
    t_note("ran: %d polls in %d us after release start; marker @%x = %x (want %x) at %d us; done @%x = %x (want %x) at %d us; poll rc %d",
           polls, t_poll_end, A_MARKER, mk, HELLO_MARKER, t_mk, A_DONE, dn, HELLO_DONE, t_dn, poll_rc);
    t_note("ran: entry SP @%x = %x (rc %d; vector word 0 = %x); fault word @%x = %x (rc %d)", A_ENTRY_SP, esp, esp_rc,
           vsp, A_FAULT, flt, flt_rc);
    if(t_mk && !t_dn)
        t_note("ran: the program STARTED (marker set) but did NOT FINISH (no done word)");
    if(!t_mk)
        t_note("ran: no reset-entry marker: the program did not start (or wrote elsewhere)");
    int ran_ok = t_mk && t_dn && poll_rc == 0;

    // ---------------------------------------------------------- R6.hello
    memset(txt1, 0xEE, sizeof txt1);
    int t1_rc = wl_bp_bulk(0, A_TEXT, txt1, HELLO_TEXT_SIZE, 0);
    print_text("hello: text buffer", A_TEXT, txt1, t1_rc);
    int hello_ok = t1_rc == 0 && text_ok(txt1);

    // ---------------------------------------------------------- R6.counter_runs
    uint32_t c1, c2, tc1, tc2;
    int c1_rc = read_cnt(&c1, &tc1);
    while(t_since(tc1) < CNT_DELAY_MS * 1000u)
        ;
    int c2_rc = read_cnt(&c2, &tc2);
    t_note("counter_runs: @%x first %x (%d), second %x (%d), %d us apart (rc %d %d); delta %d", A_COUNTER, c1, c1, c2,
           c2, tc2 - tc1, c1_rc, c2_rc, c2 - c1);
    int runs_ok = c1_rc == 0 && c2_rc == 0 && c2 > c1;

    // ---------------------------------------------------------- R6.counter_stops
    wl_core_disable(DF_WSOC_ARM_WRAP, 0, 0, &arm_stop);
    print_log("counter_stops: ARM_CM3 disable", &arm_stop);
    uint32_t aio5, ars5;
    int arm_rc5 = wl_core_state(DF_WSOC_ARM_WRAP, &aio5, &ars5);
    int stopped_rst = arm_rc5 == 0 && (ars5 & DF_WSOC_RESETCTL_RESET);
    t_note("counter_stops: ARM_CM3 IOCTL=%x RESET_CTL=%x (rc %d), RESET_CTL bit 0 %s; disable skipped %d set_ok %d",
           aio5, ars5, arm_rc5, stopped_rst ? "SET" : "clear", arm_stop.skipped, arm_stop.set_ok);
    uint32_t c3, c4, tc3, tc4;
    int c3_rc = read_cnt(&c3, &tc3);
    while(t_since(tc3) < CNT_DELAY_MS * 1000u)
        ;
    int c4_rc = read_cnt(&c4, &tc4);
    memset(txt2, 0xEE, sizeof txt2);
    int t2_rc = wl_bp_bulk(0, A_TEXT, txt2, HELLO_TEXT_SIZE, 0);
    t_note("counter_stops: @%x first %x (%d), second %x (%d), %d us apart (rc %d %d); delta %d", A_COUNTER, c3, c3, c4,
           c4, tc4 - tc3, c3_rc, c4_rc, c4 - c3);
    print_text("counter_stops: text buffer", A_TEXT, txt2, t2_rc);
    uint32_t lw_post = 0xEEEEEEEE;
    int lw_rc1 = wl_bp_read32(LAST_WORD, &lw_post, 0);
    t_note("last RAM word %x: before load %x, at the end %x (rc %d %d)", LAST_WORD, lw_pre, lw_post, lw_rc0, lw_rc1);
    int stops_ok = stopped_rst && !arm_stop.skipped && arm_stop.set_ok && c3_rc == 0 && c4_rc == 0 && c3 == c4
                && t2_rc == 0 && text_ok(txt2);
    // control: the counter_runs reads used the same delay and saw growth
    int stops_ctl = runs_ok && (tc4 - tc3) + 1000 >= (tc2 - tc1) - 1000 && (tc4 - tc3) >= CNT_DELAY_MS * 1000u;

    // ---------------------------------------------------------- verdicts
    // image
    t_fact("wsoc.cpu.type", "R6.image", image_ok, image_ctl, "cortex-m3_thumb2_len%d", ilen);
    t_fact("wsoc.cpu.boot_from_ram0", "R6.image", image_ok, image_ctl, "sp%x_rst%x", vsp, vrst);
    // load
    t_fact("wsoc.cm3.passive_seq_whd", "R6.load", prep_ok && load_ok, 1, "held%d_srup%d_mism%d", held, sr_ok, mi);
    t_fact("wsoc.ram.base", "R6.load", load_ok, 1, "%x", DF_WSOC_RAM_BASE);
    t_fact("wsdio.backplane.bulk", "R6.load", load_ok, 1, "mism%d_len%d", mi, plen);
    // zero
    t_fact("wsoc.ram.size", "R6.zero", zero_ok, 1, "%x", DF_WSOC_RAM_SIZE_DOC);
    t_fact("wsoc.ram.nvram_tail", "R6.zero", zero_ok && lw_rc0 == 0 && lw_rc1 == 0 && lw_pre == lw_post, 1, "%x",
           LAST_WORD);
    // release
    t_fact("wsoc.cm3.active_seq", "R6.release", sr_up3 && alp && is_ok && seq_ok && arm_up, 1,
           "srup%d_alp%d_is%x_armup%d", sr_up3, alp, is1, arm_up);
    t_fact("wsoc.sdio_core.base", "R6.release", is_ok, 1, "%x", DF_WSOC_SDIO_CORE_BASE);
    t_fact("wsoc.sdio_core.intstatus", "R6.release", is_ok, 1, "%x", DF_WSOC_SDIO_INTSTATUS);
    t_fact("wsoc.wrap.reset_seq", "R6.release", seq_ok && arm_up, 1, "ioctl%x_rst%x", aio4, ars4);
    t_fact("wsoc.wrap.core_up", "R6.release", sr_up3 && arm_up && ran_ok, 1, "armup%d_srup%d", arm_up, sr_up3);
    t_fact("wsoc.arm.wrapper", "R6.release", seq_ok && arm_up && ran_ok, 1, "%x", DF_WSOC_ARM_WRAP);
    t_fact("wsoc.socram.wrapper", "R6.release", sr_up3, 1, "%x", DF_WSOC_SOCRAM_WRAP);
    t_fact("wsdio.f1.chipclkcsr", "R6.release", csr_rc == 0 && alp, 1, "%x", DF_F1_CHIPCLKCSR);
    t_fact("wsdio.clkcsr.alp_avail", "R6.release", alp, 1, "bit=%x,csr=%x", DF_CLKCSR_ALP_AVAIL, csr);
    // ran
    t_fact("wsoc.cpu.boot_from_ram0", "R6.ran", ran_ok, zero_ok, "marker_us%d_done_us%d", t_mk, t_dn);
    t_fact("wsoc.cpu.ram_view_base", "R6.ran", ran_ok, zero_ok, "%x", DF_WSOC_RAM_BASE);
    // hello
    t_fact("wsoc.cpu.ram_view_base", "R6.hello", hello_ok, zero_ok && image_ctl, "%x", DF_WSOC_RAM_BASE);
    t_fact("wsoc.cpu.boot_from_ram0", "R6.hello", hello_ok, zero_ok && image_ctl, "text_at_%x", A_TEXT);
    // counter_runs
    t_fact("wsoc.cpu.type", "R6.counter_runs", runs_ok, 1, "delta%d_us%d", c2 - c1, tc2 - tc1);
    // counter_stops
    t_fact("wsoc.wrap.disable_seq", "R6.counter_stops", stops_ok, stops_ctl, "rst%x_delta%d", ars5, c4 - c3);
    t_fact("wsoc.wrap.resetctl_reset", "R6.counter_stops", stops_ok, stops_ctl, "bit=%x,rst=%x,delta=%d",
           DF_WSOC_RESETCTL_RESET, ars5, c4 - c3);
    t_result("entry_sp", (int32_t)esp);
    t_result("counter_delta_run", (int32_t)(c2 - c1));
    t_result("counter_delta_stop", (int32_t)(c4 - c3));

out:
    wl_power(0);
    host_sdio_clock_off();
    for(unsigned p = HOST_SDIO_PIN_FIRST; p <= HOST_SDIO_PIN_LAST; p++)
        host_gpio_fsel(p, fsel_entry[p - HOST_SDIO_PIN_FIRST]);
    host_sdio_alt_bank_restore(rel);
    t_note("exit: WL_ON fsel=%d level=%d; BT_ON fsel=%d level=%d", host_gpio_fsel_get(WL_ON_PIN),
           host_gpio_read(WL_ON_PIN), host_gpio_fsel_get(WL_BT_PIN), host_gpio_read(WL_BT_PIN));
    t_end();
}
