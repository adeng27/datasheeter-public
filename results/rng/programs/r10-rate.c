// R10: timing mode rate.  Steady-state output rate and inter-word interval
// distribution at each rate setting, and an ARM-clock comparison.
// Mode clocks (src/timing.c) runs first and last (R10.clocks_same_run).
// Checks, in order:
//   rate / sample_count  for each of the 8 settings (CTRL 0x1, 0x3; JCLK_BYP_SEL=1
//                      SRC=1 DIV_CNT 0/1/3/7/15/255): CTRL <- 0x0, drain,
//                      STATUS warm <- 0xFFFFF, CTRL <- setting, first word,
//                      drain to an empty poll, then a poll loop (STATUS read,
//                      CCNT read, DATA reads) until 100000 resolved intervals
//                      or 1000000 words.  A word is "resolved" when the poll
//                      that sees it shows count 1 and the poll before showed
//                      count 0; an interval is resolved when two consecutive
//                      words are.  Polls with count > 1 are backlog events,
//                      count 1 after a non-empty poll are "unbracketed";
//                      both are counted and kept out of the histogram.
//                      Prints words/s over all words (system timer), the
//                      resolved-interval rate beside it (control: within
//                      1 percent), exact min/median/max and a 64-bin
//                      histogram from the minimum to the 99.9th percentile
//                      plus overflow.  Then SEL=1 SRC=0: words in 5 s.
//   arm_clock          at the entry ARM clock, after SET_CLOCK_RATE(ARM,
//                      600 MHz) and after the restore: CCNT-measured ARM
//                      rate (10 x 100 ms windows) and 5 one-second windows of
//                      words/s at CTRL=0x1 and SEL=1 SRC=1 DIV_CNT=15; CORE
//                      read after each SET.  Restored CCNT mean within the
//                      entry spread.
// Every RNG register write is printed "WR <where> +<off> <- <v> rb <rb>".
// Writes only to base+0x00..0x10; at exit STATUS, FF_THRES, INT_MASK and
// CTRL (last) get their entry values back and the FIFO is drained.
// Run: hwctl run code/tests/r10-rate.bin --tag R10 --timeout 900
#include "host.h"
#include "host-hw.h"
#include "host-ccnt.h"
#include "host-fwclk.h"
#include "dtest.h"
#include "device-facts.h"
#include "timing.h"

#define B           DF_RNG_ARM_BASE
#define O_CTRL      DF_RNG_CTRL_OFF
#define O_ST        DF_RNG_STATUS_OFF
#define O_DATA      DF_RNG_DATA_OFF
#define O_FF        DF_RNG_FF_THRES_OFF
#define O_IM        DF_RNG_INT_MASK_OFF
#define RD(o)       GET32(B + (o))
#define STATUS()    RD(O_ST)
#define CNT(s)      ((s) >> DF_RNG_STATUS_RND_VAL_SHIFT)
#define WARM(s)     ((s) & DF_RNG_STATUS_WARM_CNT_MASK)
#define EN          DF_RNG_CTRL_RBGEN
#define BYP         (DF_RNG_CTRL_JCLK_BYP_SEL | DF_RNG_CTRL_JCLK_BYP_SRC)
#define DIV(d)      ((uint32_t)(d) << __builtin_ctz(DF_RNG_CTRL_JCLK_BYP_DIV_CNT))
#define WSAT        DF_RNG_STATUS_WARM_CNT_MASK     // warm field saturated: no warm-up

#define NRES        100000      // the rung's: resolved intervals per setting
#define WCAP        1000000     // the rung's: word cap per setting
#define NBIN        64          // the rung's: histogram bins
#define NOSRC_US    5000000     // the rung's: SEL=1 SRC=0 window
#define WIN_US      1000000     // the rung's: arm_clock 1 s windows
#define NWIN        5           // the rung's: 5 windows per setting and clock
#define SET_HZ      600000000u  // our choice, as in H12: below this card's 700 MHz
#define FIRST_US    2000000     // our choice: wait for a first word (warm saturated)
#define GAP_S       2           // our choice: abort a loop after 2 s without a word
#define MAXDRAIN    64          // our choice: bound on a drain (depth 4)
// our choice: interval buffer, in the 0x01000000..0x06000000 region the host
// lessons found safe (128 MiB card), well above the program and below the stacks
#define IVBUF       ((uint32_t *)0x01000000)

static const uint32_t settings[8] = {
    EN, EN | DF_RNG_CTRL_RBG2X,
    EN | BYP | DIV(0), EN | BYP | DIV(1), EN | BYP | DIV(3),
    EN | BYP | DIV(7), EN | BYP | DIV(15), EN | BYP | DIV(255),
};

static uint32_t hz;             // cycle counter counts/s (mode clocks)

static inline uint32_t ccnt(void) {
    uint32_t c;
    asm volatile("mrc p15, 0, %0, c15, c12, 1" : "=r"(c) :: "memory");
    return c;
}

static void wr(const char *where, uint32_t off, uint32_t v) {
    PUT32(B + off, v);
    printk("WR %s +%x <- %x rb %x\n", where, off, v, RD(off));
}

static unsigned drain(void) {
    unsigned n = 0;
    while(CNT(STATUS()) && n < MAXDRAIN) {
        (void)RD(O_DATA);
        n++;
    }
    return n;
}

static void spin_us(uint32_t us) {
    uint32_t t0 = timer_get_usec();
    while(timer_get_usec() - t0 < us)
        ;
}

// stop, drain, warm saturated, enable <ctrl>; returns us to the first word or -1.
static int start(const char *where, uint32_t ctrl) {
    wr(where, O_CTRL, 0);
    unsigned n = drain();
    wr(where, O_ST, WSAT);
    wr(where, O_CTRL, ctrl);
    int us = T_WAIT_US(CNT(STATUS()) != 0, FIRST_US);
    printk("START %s ctrl=%x drained %d first word after %d us\n", where, ctrl, n, us);
    return us;
}

// in-place heapsort
static void sift(uint32_t *a, unsigned i, unsigned n) {
    uint32_t x = a[i];
    for(;;) {
        unsigned c = 2 * i + 1;
        if(c >= n) break;
        if(c + 1 < n && a[c + 1] > a[c]) c++;
        if(a[c] <= x) break;
        a[i] = a[c];
        i = c;
    }
    a[i] = x;
}

static void hsort(uint32_t *a, unsigned n) {
    for(unsigned i = n / 2; i-- > 0;)
        sift(a, i, n);
    for(unsigned e = n; e-- > 1;) {
        uint32_t t = a[0]; a[0] = a[e]; a[e] = t;
        sift(a, 0, e);
    }
}

// rate: one setting
static int rate_setting(unsigned idx, uint32_t ctrl) {
    char where[12] = "rate s0";
    where[6] = '0' + idx;
    printk("SET %d ctrl=%x\n", idx, ctrl);
    uint32_t rb;
    if(start(where, ctrl) < 0) {
        t_check("R10.rate", 0, "s%d ctrl %x: no first word in %d us", idx, ctrl, FIRST_US);
        t_check("R10.sample_count", 0, "s%d: no words", idx);
        return 0;
    }
    rb = RD(O_CTRL);
    // drain to an empty poll (words queued before the loop are not timed)
    unsigned pre = 0;
    uint32_t tp = ccnt();
    while(CNT(STATUS())) {
        (void)RD(O_DATA);
        pre++;
        if(ccnt() - tp > GAP_S * hz) break;
    }

    uint32_t *iv = IVBUF;
    unsigned n = 0, words = 0, polls = 0, bl_ev = 0, bl_words = 0, unbr = 0, gap = 0;
    uint32_t empty = 1, prev_res = 0, prev_t = 0, last_t = ccnt();
    uint64_t sum = 0;
    uint32_t c0 = timer_get_usec();
    for(;;) {
        uint32_t s = STATUS();
        uint32_t t = ccnt();
        uint32_t c = CNT(s);
        polls++;
        if(!c) {
            if(t - last_t > GAP_S * hz) { gap = 1; break; }
            empty = 1;
            continue;
        }
        if(c == 1 && empty) {
            (void)RD(O_DATA);
            words++;
            if(prev_res) {
                uint32_t d = t - prev_t;
                iv[n++] = d;
                sum += d;
            }
            prev_res = 1;
            prev_t = t;
        } else {
            if(c > 1) { bl_ev++; bl_words += c; }
            else unbr++;
            for(uint32_t k = 0; k < c; k++)
                (void)RD(O_DATA);
            words += c;
            prev_res = 0;
        }
        empty = 0;
        last_t = t;
        if(n >= NRES || words >= WCAP) break;
    }
    uint32_t dur = timer_get_usec() - c0;
    wr(where, O_CTRL, 0);
    unsigned left = drain();

    uint32_t wps_all = dur ? (uint32_t)(((uint64_t)words * 1000000u + dur / 2) / dur) : 0;
    uint32_t wps_res = sum ? (uint32_t)(((uint64_t)n * hz + sum / 2) / sum) : 0;
    printk("RATE s%d ctrl=%x ctrl_rb=%x words=%d dur_us=%d wps_all=%d pre_drained=%d left=%d\n",
           idx, ctrl, rb, words, dur, wps_all, pre, left);
    printk("RATE s%d resolved=%d backlog_events=%d backlog_words=%d unbracketed=%d polls=%d "
           "gap_abort=%d\n", idx, n, bl_ev, bl_words, unbr, polls, gap);

    int ok = !gap && n > 0;
    uint32_t mn = 0, med = 0, mx = 0;
    unsigned hsum = 0;
    if(n) {
        hsort(iv, n);
        mn = iv[0]; med = iv[n / 2]; mx = iv[n - 1];
        uint32_t top = iv[(unsigned)(((uint64_t)n * 999) / 1000)];
        uint32_t w = (top - mn) / NBIN + 1;
        unsigned bins[NBIN], over = 0;
        for(unsigned i = 0; i < NBIN; i++) bins[i] = 0;
        for(unsigned i = 0; i < n; i++) {
            uint32_t b = (iv[i] - mn) / w;
            if(b < NBIN) bins[b]++;
            else over++;
        }
        printk("IVL s%d cycles min/median/max %d/%d/%d ns %d/%d/%d\n", idx, mn, med, mx,
               timing_cyc_ns(mn, hz), timing_cyc_ns(med, hz), timing_cyc_ns(mx, hz));
        printk("HIST s%d origin_cyc=%d bin_width_cyc=%d bin_width_ns=%d bins=%d\n", idx, mn, w,
               timing_cyc_ns(w, hz), NBIN);
        for(unsigned i = 0; i < NBIN; i += 8) {
            printk("HIST s%d bin %d lo_cyc %d: %d %d %d %d %d %d %d %d\n", idx, i, mn + i * w,
                   bins[i], bins[i + 1], bins[i + 2], bins[i + 3], bins[i + 4], bins[i + 5],
                   bins[i + 6], bins[i + 7]);
            for(unsigned k = 0; k < 8; k++) hsum += bins[i + k];
        }
        hsum += over;
        printk("HIST s%d overflow %d (above %d cyc) sum %d\n", idx, over, mn + NBIN * w - 1, hsum);
    }
    uint32_t d = wps_all > wps_res ? wps_all - wps_res : wps_res - wps_all;
    uint32_t ppm = wps_all ? (uint32_t)(((uint64_t)d * 1000000u) / wps_all) : 0;
    int ctl = wps_all && (uint64_t)d * 100 <= wps_all;
    printk("RATE s%d wps_all=%d wps_resolved=%d diff_ppm=%d\n", idx, wps_all, wps_res, ppm);
    t_result("wps_all", (int32_t)wps_all);
    t_result("wps_resolved", (int32_t)wps_res);
    t_check("R10.rate", ok, "s%d ctrl %x rb %x: %d words in %d us = %d words/s, median %d ns",
            idx, ctrl, rb, words, dur, wps_all, timing_cyc_ns(med, hz));
    t_check("R10.sample_count", n >= NRES && hsum == n && ctl,
            "s%d: resolved %d (need %d), histogram sum %d; resolved rate %d vs all %d (%d ppm, "
            "limit 10000)", idx, n, NRES, hsum, wps_res, wps_all, ppm);
    return ok;
}

// SEL=1 SRC=0: words read in a 5 s window
static void nosrc(void) {
    uint32_t ctrl = EN | DF_RNG_CTRL_JCLK_BYP_SEL;
    wr("nosrc", O_CTRL, 0);
    unsigned n0 = drain();
    wr("nosrc", O_ST, WSAT);
    wr("nosrc", O_CTRL, ctrl);
    uint32_t words = 0, t0 = timer_get_usec();
    while(timer_get_usec() - t0 < NOSRC_US) {
        uint32_t c = CNT(STATUS());
        for(uint32_t k = 0; k < c; k++) (void)RD(O_DATA);
        words += c;
    }
    uint32_t st = STATUS();
    wr("nosrc", O_CTRL, 0);
    unsigned left = drain();
    printk("NOSRC ctrl=%x drained_before=%d words_in_5s=%d STATUS_end=%x left=%d\n", ctrl, n0,
           words, st, left);
    t_check("R10.rate", 1, "SEL=1 SRC=0 ctrl %x: %d words in %d us", ctrl, words, NOSRC_US);
}

// arm_clock: CCNT counts/s over 10 x 100 ms windows (H10/H12 method)
static void measure(const char *what, t_stats_t *s) {
    t_stats_t z = {0};
    *s = z;
    for(unsigned i = 0; i < 10; i++) {
        host_ccnt_window_t w;
        host_ccnt_window(100000, &w);
        t_stats_add(s, host_ccnt_window_hz(&w));
    }
    printk("ARMCLK %s ccnt_hz min/mean/max %d/%d/%d spread %d\n", what, s->min,
           t_stats_mean(s), s->max, t_stats_spread(s));
}

// arm_clock: 5 one-second words/s windows at <ctrl>
static void windows(const char *what, uint32_t ctrl) {
    uint32_t w[NWIN];
    if(start(what, ctrl) < 0) {
        printk("ARMWIN %s ctrl=%x no first word\n", what, ctrl);
        wr(what, O_CTRL, 0);
        return;
    }
    drain();
    for(unsigned i = 0; i < NWIN; i++) {
        uint32_t words = 0, t0 = timer_get_usec();
        while(timer_get_usec() - t0 < WIN_US) {
            uint32_t c = CNT(STATUS());
            for(uint32_t k = 0; k < c; k++) (void)RD(O_DATA);
            words += c;
        }
        w[i] = words;
    }
    wr(what, O_CTRL, 0);
    drain();
    printk("ARMWIN %s ctrl=%x words/s %d %d %d %d %d\n", what, ctrl, w[0], w[1], w[2], w[3],
           w[4]);
}

static uint32_t get_core(const char *what) {
    uint32_t core = 0;
    host_mbox_status_t sc = host_fw_clock_get(HF_BCM_MBOX_TAG_GET_CLK_RATE, HW_FW_CLK_CORE, 0,
                                              &core);
    printk("ARMCLK %s CORE %d Hz (%s)\n", what, core, host_mbox_strerror(sc));
    return core;
}

static void arm_clock(uint32_t arm0, uint32_t core0) {
    const uint32_t c15 = EN | BYP | DIV(15);
    t_stats_t e, s, r;
    printk("ARMCLK entry GET ARM %d Hz CORE %d Hz\n", arm0, core0);
    measure("entry", &e);
    windows("entry", EN);
    windows("entry", c15);

    uint32_t reply = 0;
    host_mbox_status_t ss = host_fw_clock_set_rate(HW_FW_CLK_ARM, SET_HZ, HF_FWCLK_SKIP_TURBO,
                                                   &reply);
    printk("ARMCLK SET ARM %d: %s reply %d Hz\n", SET_HZ, host_mbox_strerror(ss), reply);
    spin_us(HF_FWCLK_ARM_SETTLE_US);
    uint32_t core1 = get_core("after set");
    measure("set", &s);
    windows("set", EN);
    windows("set", c15);

    uint32_t rreply = 0;
    host_mbox_status_t rs = host_fw_clock_set_rate(HW_FW_CLK_ARM, arm0, HF_FWCLK_SKIP_TURBO,
                                                   &rreply);
    printk("ARMCLK SET ARM %d (restore): %s reply %d Hz\n", arm0, host_mbox_strerror(rs), rreply);
    spin_us(HF_FWCLK_ARM_SETTLE_US);
    uint32_t core2 = get_core("after restore");
    measure("restored", &r);

    uint32_t me = t_stats_mean(&e), mr = t_stats_mean(&r), spe = t_stats_spread(&e);
    uint32_t dr = me > mr ? me - mr : mr - me;
    t_result("arm_entry_ccnt_hz", (int32_t)me);
    t_result("arm_set_ccnt_hz", (int32_t)t_stats_mean(&s));
    t_result("arm_restored_ccnt_hz", (int32_t)mr);
    t_check("R10.arm_clock", ss == HOST_MBOX_OK && rs == HOST_MBOX_OK && dr <= spe,
            "set reply %d, CCNT entry %d set %d restored %d (|diff| %d, entry spread %d); "
            "CORE %d/%d/%d", reply, me, t_stats_mean(&s), mr, dr, spe, core0, core1, core2);
}

void notmain(void) {
    t_begin("R10");
    uint32_t e_ctrl = RD(O_CTRL), e_st = RD(O_ST), e_ff = RD(O_FF), e_im = RD(O_IM);
    t_note("entry: CTRL=%x STATUS=%x DATA=%x FF_THRES=%x INT_MASK=%x", e_ctrl, e_st, RD(O_DATA),
           e_ff, e_im);
    uint32_t arm0, core0, arm9, core9;
    hz = timing_clocks_rates(&arm0, &core0);
    if(!hz || !arm0) {
        t_check("R10.clocks_same_run", 0, "entry clocks failed: ccnt %d arm %d", hz, arm0);
        timing_ccnt_restore();
        t_end();
        return;
    }

    for(unsigned i = 0; i < 8; i++)
        rate_setting(i, settings[i]);
    nosrc();
    arm_clock(arm0, core0);

    wr("exit", O_CTRL, 0);
    unsigned n = drain();
    wr("exit", O_ST, WARM(e_st));
    wr("exit", O_FF, e_ff);
    wr("exit", O_IM, e_im);
    wr("exit", O_CTRL, e_ctrl);
    t_note("exit: drained %d; CTRL=%x STATUS=%x FF_THRES=%x INT_MASK=%x", n, RD(O_CTRL),
           RD(O_ST), RD(O_FF), RD(O_IM));
    uint32_t hz9 = timing_clocks_rates(&arm9, &core9);
    t_check("R10.clocks_same_run", arm9 == arm0 && core9 == core0 && hz9,
            "ARM %d/%d CORE %d/%d ccnt mean %d/%d", arm0, arm9, core0, core9, hz, hz9);
    timing_ccnt_restore();
    t_end();
}
