// R11: start-up latency vs the written warm-up count, from re-enable (timing
// mode startup).  Soft boot is enough; the cold trials are R12/R13.
//
// W = {0x0, 0x40000, 0x80000, 0xC0000, 0xFFFFF}, NROUND rounds, each round one
// trial per value in round-robin order rotated by one each round.  A trial:
//   CTRL <- 0x0, drain to count 0, STATUS <- w (read back), CTRL <- 0x1, poll
//   STATUS to the first nonzero count, timed by the 1 MHz system timer and
//   the cycle counter (calibrated in the CLK line, mode clocks):
//   "LAT reenable warm=<w> us=<t> cycles=<c> ns=<n> status_after=<s>"
// then per value "SUMMARY reenable warm=<w> n=<n> min/median/max us=...".
// CLK line at start and end.  Writes only CTRL and STATUS, each logged with
// its read-back ("WR"); at exit CTRL <- 0x0, drain, STATUS <- its entry warm
// value.  Fit: code/tools/fit-startup.py.
// Run: hwctl run code/tests/r11-startup.bin --tag R11 --timeout 300
#include "host.h"
#include "host-ccnt.h"
#include "dtest.h"
#include "device-facts.h"
#include "timing.h"

#define B           DF_RNG_ARM_BASE
#define O_CTRL      DF_RNG_CTRL_OFF
#define O_ST        DF_RNG_STATUS_OFF
#define O_DATA      DF_RNG_DATA_OFF
#define RD(o)       GET32(B + (o))
#define STATUS()    RD(O_ST)
#define CNT(s)      ((s) >> DF_RNG_STATUS_RND_VAL_SHIFT)
#define WARM(s)     ((s) & DF_RNG_STATUS_WARM_CNT_MASK)
#define EN          DF_RNG_CTRL_RBGEN

#define NVAL        5
#define NROUND      20          // the rung's: 20 trials per value
#define WAIT_US     5000000     // our choice: 5 s per first-word wait (0x0: ~1.23 s, R6)
#define MAXDRAIN    64          // our choice: bound on a drain (depth 4)

static const uint32_t warm[NVAL] = { 0x0, 0x40000, 0x80000, 0xC0000, 0xFFFFF };

typedef struct { uint32_t rb, us, cyc, st, ok; } trial_t;
static trial_t tr[NVAL][NROUND];

static void wr(const char *tag, uint32_t off, uint32_t v) {
    PUT32(B + off, v);
    printk("WR %s +%x <- %x rb %x\n", tag, off, v, RD(off));
}

static unsigned drain(void) {
    unsigned n = 0;
    while(CNT(STATUS()) && n < MAXDRAIN) {
        (void)RD(O_DATA);
        n++;
    }
    return n;
}

// generator stopped and drained by the caller.  Nothing printed while timing.
static void trial(uint32_t w, trial_t *t) {
    PUT32(B + O_ST, w);
    t->rb = STATUS();
    PUT32(B + O_CTRL, EN);
    uint32_t c0 = host_ccnt_rd(), t0 = timer_get_usec();
    uint32_t s, c1, t1;
    for(;;) {
        s = STATUS();
        c1 = host_ccnt_rd();
        t1 = timer_get_usec();
        if(CNT(s) || t1 - t0 > WAIT_US) break;
    }
    t->us = t1 - t0;
    t->cyc = c1 - c0;
    t->st = s;
    t->ok = CNT(s) != 0;
}

static void sort(uint32_t *a, unsigned n) {
    for(unsigned i = 1; i < n; i++)
        for(unsigned j = i; j && a[j - 1] > a[j]; j--) {
            uint32_t x = a[j]; a[j] = a[j - 1]; a[j - 1] = x;
        }
}

void notmain(void) {
    uint32_t s_ctrl = RD(O_CTRL), s_st = STATUS();
    t_begin("R11");
    uint32_t hz = timing_clocks();
    printk("START CTRL=%x STATUS=%x RBGEN=%d count=%d warm=%x\n", s_ctrl, s_st, s_ctrl & EN,
           CNT(s_st), WARM(s_st));

    unsigned bad_rb = 0, bad_ctrl = 0, timeouts = 0;
    for(unsigned r = 0; r < NROUND; r++) {
        for(unsigned k = 0; k < NVAL; k++) {
            unsigned v = (r + k) % NVAL;
            trial_t *t = &tr[v][r];
            PUT32(B + O_CTRL, 0);
            uint32_t c_off = RD(O_CTRL);
            unsigned d = drain();
            trial(warm[v], t);
            uint32_t c_on = RD(O_CTRL);
            PUT32(B + O_CTRL, 0);
            if(WARM(t->rb) != warm[v]) bad_rb++;
            if(c_off != 0 || c_on != EN) bad_ctrl++;
            if(!t->ok) timeouts++;
            if(t->ok)
                printk("LAT reenable warm=%x us=%d cycles=%d ns=%d status_after=%x round=%d "
                       "drained=%d rb=%x ctrl=%x/%x\n", warm[v], t->us, t->cyc,
                       timing_cyc_ns(t->cyc, hz), t->st, r, d, t->rb, c_off, c_on);
            else
                printk("NOLAT reenable warm=%x timeout us=%d status_after=%x round=%d\n",
                       warm[v], t->us, t->st, r);
        }
    }

    unsigned full = 0;
    uint32_t med40 = 0;
    for(unsigned v = 0; v < NVAL; v++) {
        uint32_t us[NROUND], ns[NROUND];
        unsigned n = 0;
        for(unsigned r = 0; r < NROUND; r++)
            if(tr[v][r].ok) {
                us[n] = tr[v][r].us;
                ns[n] = timing_cyc_ns(tr[v][r].cyc, hz);
                n++;
            }
        if(n == NROUND) full++;
        if(!n) { printk("SUMMARY reenable warm=%x n=0\n", warm[v]); continue; }
        sort(us, n);
        sort(ns, n);
        // median of an even count: mean of the two middle values
        uint32_t mus = n & 1 ? us[n / 2] : (us[n / 2 - 1] + us[n / 2]) / 2;
        uint32_t mns = n & 1 ? ns[n / 2] : (ns[n / 2 - 1] + ns[n / 2]) / 2;
        printk("SUMMARY reenable warm=%x n=%d us=%d/%d/%d ns=%d/%d/%d (min/median/max)\n",
               warm[v], n, us[0], mus, us[n - 1], ns[0], mns, ns[n - 1]);
        if(warm[v] == 0x40000 && n == NROUND) med40 = mus;
    }

    wr("exit", O_CTRL, 0);
    unsigned d = drain();
    wr("exit", O_ST, WARM(s_st));
    t_note("exit: drained %d; CTRL=%x STATUS=%x", d, RD(O_CTRL), STATUS());
    uint32_t hz9 = timing_clocks();
    t_note("cycle counter %d counts/s at start, %d at end", hz, hz9);

    int ok = full == NVAL && !bad_rb && !bad_ctrl && !timeouts && hz && hz9;
    t_check("R11.reenable", ok,
            "%d/%d values with %d trials; %d warm read-backs wrong, %d CTRL read-backs wrong, "
            "%d timeouts; CLK start %d end %d counts/s", full, NVAL, NROUND, bad_rb, bad_ctrl,
            timeouts, hz, hz9);
    if(med40) {
        uint32_t sec = (med40 + 500000) / 1000000;
        t_fact("rng.warmup.first_word_latency", "R11.linux_latency", sec == 1, 1, "%ds", sec);
        t_note("warm 0x40000 median %d us rounds to %d s", med40, sec);
    }
    timing_ccnt_restore();
    t_end();
}
