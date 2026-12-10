// Timing mode startup-cold, shared by R12..R15 (r12-cold-w00000.c, ...).
// Each including file defines COLD_RUNG ("R12"), COLD_WARM (0x0) and
// COLD_WARM_STR ("0x0", printed as given), so its binary pins one warm value.
// One run = one cold trial; it must be the first hardware run after a logged
// full power cycle (code/tools/cold-receipt.py).
//
// In order:
//   1. read CTRL and STATUS (the start state, before any print or write)
//   2. mode clocks (src/timing.c): CLK line, ARM/CORE from GET_CLOCK_RATE and
//      the cycle counter calibrated against the 1 MHz system timer
//   3. print the start state: control = RBGEN clear and count 0
//   4. STATUS <- COLD_WARM, read back; CTRL <- 0x1; poll STATUS to the first
//      nonzero count, timed by the system timer and the cycle counter:
//      "LAT cold warm=<w> us=<t> cycles=<c> status_after=<s>"
//   5. 5 x (CTRL <- 0x0, drain, STATUS <- COLD_WARM, read back, CTRL <- 0x1,
//      time): "LAT reenable-cold warm=<w> ..."
//   6. CTRL <- 0x0, drain, STATUS <- its start warm value; mode clocks again.
// Every RNG write is read back and printed as
// "WR <cold|reenable-cold|exit> +<off> <- <v> rb <rb>" after its timed
// section.  Writes only CTRL and STATUS.
// <COLD_RUNG>.cold_runs here is the per-log part of the check (the receipt is
// the other part).  Run: hwctl run code/tests/<prog>.bin --tag <COLD_RUNG>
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

#define NREEN       5           // the rung's: 5 re-enable trials
#define WAIT_US     5000000     // our choice: 5 s per first-word wait (0x0: ~1.23 s, R6)
#define MAXDRAIN    64          // our choice: bound on a drain (depth 4)

#define NW 32
static struct { uint32_t off, v, rb; } wl[NW];
static unsigned nw, nw_lost;

static void wlog(uint32_t off, uint32_t v, uint32_t rb) {
    if(nw < NW) { wl[nw].off = off; wl[nw].v = v; wl[nw].rb = rb; nw++; }
    else nw_lost++;
}

static uint32_t wr(uint32_t off, uint32_t v) {
    PUT32(B + off, v);
    uint32_t rb = RD(off);
    wlog(off, v, rb);
    return rb;
}

static void wflush(const char *tag) {
    for(unsigned i = 0; i < nw; i++)
        printk("WR %s +%x <- %x rb %x\n", tag, wl[i].off, wl[i].v, wl[i].rb);
    if(nw_lost) printk("WR %s %d writes not listed\n", tag, nw_lost);
    nw = nw_lost = 0;
}

static unsigned drain(void) {
    unsigned n = 0;
    while(CNT(STATUS()) && n < MAXDRAIN) {
        (void)RD(O_DATA);
        n++;
    }
    return n;
}

// STATUS <- COLD_WARM, CTRL <- 0x1, first nonzero count.  1 if a word came.
typedef struct { uint32_t rb, us, cyc, st; } trial_t;

static int trial(trial_t *t) {
    t->rb = wr(O_ST, COLD_WARM);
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
    wlog(O_CTRL, EN, RD(O_CTRL));
    return CNT(s) != 0;
}

static void print_lat(const char *kind, const trial_t *t, int ok) {
    if(ok)
        printk("LAT %s warm=%s us=%d cycles=%d status_after=%x\n", kind, COLD_WARM_STR, t->us,
               t->cyc, t->st);
    else
        printk("NOLAT %s warm=%s timeout us=%d status_after=%x\n", kind, COLD_WARM_STR, t->us,
               t->st);
}

void notmain(void) {
    uint32_t s_ctrl = RD(O_CTRL), s_st = STATUS();
    t_begin(COLD_RUNG);
    uint32_t hz = timing_clocks();
    printk("START CTRL=%x STATUS=%x RBGEN=%d count=%d warm=%x\n", s_ctrl, s_st, s_ctrl & EN,
           CNT(s_st), WARM(s_st));
    int ctl = !(s_ctrl & EN) && CNT(s_st) == 0;

    trial_t c;
    int c_ok = trial(&c);
    print_lat("cold", &c, c_ok);
    wflush("cold");
    int rb_ok = WARM(c.rb) == COLD_WARM;
    printk("READBACK cold STATUS=%x warm=%x (want %s)\n", c.rb, WARM(c.rb), COLD_WARM_STR);

    unsigned n_re = 0, rb_re = 0;
    for(unsigned i = 0; i < NREEN; i++) {
        wr(O_CTRL, 0);
        unsigned d = drain();
        trial_t r;
        int ok = trial(&r);
        print_lat("reenable-cold", &r, ok);
        printk("TRIAL reenable-cold %d drained %d STATUS readback %x\n", i, d, r.rb);
        wflush("reenable-cold");
        n_re += ok;
        rb_re += WARM(r.rb) == COLD_WARM;
    }

    wr(O_CTRL, 0);
    unsigned d = drain();
    wr(O_ST, WARM(s_st));
    wflush("exit");
    t_note("exit: drained %d; CTRL=%x STATUS=%x", d, RD(O_CTRL), STATUS());
    uint32_t hz9 = timing_clocks();
    t_note("cycle counter %d counts/s at start, %d at end", hz, hz9);
    t_check(COLD_RUNG ".cold_runs", ctl && c_ok && rb_ok && n_re == NREEN && rb_re == NREEN && hz,
            "start CTRL=%x STATUS=%x (control RBGEN clear, count 0: %s); cold readback warm %x "
            "%s; cold word %s; reenable-cold %d/%d words, %d/%d readbacks",
            s_ctrl, s_st, ctl ? "yes" : "no", WARM(c.rb), rb_ok ? "ok" : "wrong",
            c_ok ? "yes" : "timeout", n_re, NREEN, rb_re, NREEN);
    timing_ccnt_restore();
    t_end();
}
