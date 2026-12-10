// R9: timing mode fifo.  FIFO depth, empty-FIFO DATA reads, and what
// disable, re-enable and STATUS writes do to words already queued.
// Mode clocks (src/timing.c) runs first and last; mode fifo is this file
// (R9.facts_present asks for its t_fact calls here).  Checks, in order:
//   depth              CTRL=0x1, then JCLK_BYP_SEL=1 SRC=1 DIV_CNT=0, warm
//                      0xFFFFF, no DATA read for 2 s, STATUS every 1 ms.
//   drain              after each hold: CTRL <- 0x0 (RBGEN and JCLK_BYP_SEL
//                      clear), STATUS/DATA pairs to 0.
//   empty_read         RBGEN clear, count 0: 1000 timed DATA reads, with
//                      1000 timed FF_THRES reads and 1000 timed non-empty
//                      DATA reads (4 per refill, RBGEN clear) as reference.
//   empty_read_warmup  1000 timed DATA reads during a warm-up from warm 0x0.
//   disable_queued     full FIFO, CTRL=0x0, 1 s trace, drain, 1 s trace;
//                      control: 1 s trace with CTRL=0x1 after a drain.
//   reenable_queued    full FIFO, CTRL=0x0, CTRL=0x1 (STATUS not rewritten,
//                      then with STATUS warm 0x40000 written in between).
//   status_write_queued  full FIFO, RBGEN clear: four STATUS writes; then a
//                      STATUS warm 0x40000 write while running.
// Timed single reads: ARM cycle counter (H10, D clear), one asm block
// "mrc CCNT; ldr; use; mrc CCNT", so the second stamp waits for the data.
// Every RNG register write goes through wr() (read back, buffered, printed
// as "WR <check> +<off> <- <v> rb <rb>") except the 250 refill cycles of
// empty_read, which print a count of read-back mismatches.  Writes only to
// base+0x00..0x10; at exit STATUS, FF_THRES, INT_MASK and CTRL (last) get
// their entry values back and the FIFO is drained.
// Run: hwctl run code/tests/r9-fifo.bin --tag R9 --timeout 300
#include "host.h"
#include "host-ccnt.h"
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
#define FAST        (EN | DF_RNG_CTRL_JCLK_BYP_SEL | DF_RNG_CTRL_JCLK_BYP_SRC)  // DIV_CNT 0
#define WSAT        DF_RNG_STATUS_WARM_CNT_MASK     // warm field saturated
#define WLINUX      DF_RNG_WARMUP_COUNT_LINUX       // 0x40000
#define DEPTH       DF_RNG_FIFO_DEPTH

#define HOLD_MS     2000        // the rung's: 2 s hold, 1 ms polls
#define TAIL        1000        // the rung's: last 1000 polls
#define TRACE_MS    1000        // the rung's: 1 s traces
#define ST_TRACE_MS 2000        // the rung's: status_write trace
#define NREAD       1000        // the rung's: 1000 timed reads per kind
#define WAIT_US     5000000     // our choice: 5 s per first-word wait
#define MAXDRAIN    64          // our choice: bound on a drain (depth 4)
#define NDIST       16          // our choice: distinct values listed
#define MAXRUNS     48          // our choice: trace runs printed

static uint32_t hz;             // cycle counter counts/s (mode clocks)

// ------------------------------------------------------------ helpers
#define NW 32
static struct { uint32_t off, v, rb; } wl[NW];
static unsigned nw, nw_lost;

static void wlog(uint32_t off, uint32_t v, uint32_t rb) {
    if(nw < NW) { wl[nw].off = off; wl[nw].v = v; wl[nw].rb = rb; nw++; }
    else nw_lost++;
}

static void wr(uint32_t off, uint32_t v) {
    PUT32(B + off, v);
    wlog(off, v, RD(off));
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

// STATUS, DATA pairs until the count reads 0: st[0..n], w[0..n-1].
typedef struct { unsigned n; uint32_t st[MAXDRAIN + 1], w[MAXDRAIN]; } drain_t;

static void drain_pairs(drain_t *d) {
    d->n = 0;
    for(;;) {
        uint32_t s = STATUS();
        d->st[d->n] = s;
        if(!CNT(s) || d->n >= MAXDRAIN) break;
        d->w[d->n++] = RD(O_DATA);
    }
}

// n == start, counts start, start-1, ..., 0, no two consecutive words equal.
static int pops_ok(const drain_t *d, unsigned start) {
    if(d->n != start) return 0;
    for(unsigned i = 0; i <= d->n; i++)
        if(CNT(d->st[i]) != start - i) return 0;
    for(unsigned i = 1; i < d->n; i++)
        if(d->w[i] == d->w[i - 1]) return 0;
    return 1;
}

static void print_drain(const char *tag, const drain_t *d) {
    for(unsigned i = 0; i < d->n; i++)
        printk("DRAIN %s %d STATUS=%x count=%d DATA=%x\n", tag, i, d->st[i], CNT(d->st[i]),
               d->w[i]);
    printk("DRAIN %s end STATUS=%x count=%d words=%d\n", tag, d->st[d->n], CNT(d->st[d->n]),
           d->n);
}

// count of STATUS every 1 ms after t0, n polls.
static void poll_trace(uint8_t *c, unsigned n, uint32_t t0) {
    for(unsigned i = 0; i < n; i++) {
        while(timer_get_usec() - t0 < (i + 1) * 1000u)
            ;
        c[i] = CNT(STATUS());
    }
}

// run-length print: "TRACE <tag> count <c> polls <from>..<to>" (poll i at
// (i+1) ms).
static void print_trace(const char *tag, const uint8_t *c, unsigned n) {
    unsigned runs = 0, i = 0;
    while(i < n) {
        unsigned j = i;
        while(j + 1 < n && c[j + 1] == c[i]) j++;
        if(runs++ < MAXRUNS)
            printk("TRACE %s count %d polls %d..%d (ms %d..%d)\n", tag, c[i], i, j, i + 1, j + 1);
        i = j + 1;
    }
    if(runs > MAXRUNS) printk("TRACE %s %d runs, %d not listed\n", tag, runs, runs - MAXRUNS);
}

static unsigned tmax(const uint8_t *c, unsigned n) {
    unsigned m = 0;
    for(unsigned i = 0; i < n; i++) if(c[i] > m) m = c[i];
    return m;
}

// one timed load: cycles from before the load to after its data is used.
static inline uint32_t tread(uint32_t addr, uint32_t *cyc) {
    uint32_t c0, c1, d, u;
    asm volatile("mrc p15, 0, %[c0], c15, c12, 1\n\t"
                 "ldr %[d], [%[a]]\n\t"
                 "add %[u], %[d], #0\n\t"
                 "mrc p15, 0, %[c1], c15, c12, 1\n\t"
                 : [c0] "=&r"(c0), [c1] "=&r"(c1), [d] "=&r"(d), [u] "=&r"(u)
                 : [a] "r"(addr) : "memory");
    *cyc = c1 - c0;
    return d;
}

static uint32_t sortbuf[NREAD];

typedef struct { uint32_t min, med, max; } mmm_t;

static mmm_t mmm(const uint32_t *v, unsigned n) {
    for(unsigned i = 0; i < n; i++) {
        uint32_t x = v[i];
        unsigned j = i;
        while(j && sortbuf[j - 1] > x) { sortbuf[j] = sortbuf[j - 1]; j--; }
        sortbuf[j] = x;
    }
    mmm_t r = { sortbuf[0], sortbuf[n / 2], sortbuf[n - 1] };
    return r;
}

static void print_mmm(const char *what, mmm_t m) {
    printk("TIME %s cycles min/median/max %d/%d/%d ns %d/%d/%d\n", what, m.min, m.med, m.max,
           timing_cyc_ns(m.min, hz), timing_cyc_ns(m.med, hz), timing_cyc_ns(m.max, hz));
}

// distinct values with counts
typedef struct { unsigned n, other; uint32_t v[NDIST], k[NDIST]; } dist_t;

static void dist_add(dist_t *h, uint32_t v) {
    for(unsigned i = 0; i < h->n; i++)
        if(h->v[i] == v) { h->k[i]++; return; }
    if(h->n < NDIST) { h->v[h->n] = v; h->k[h->n] = 1; h->n++; }
    else h->other++;
}

static void print_dist(const char *what, const dist_t *h) {
    for(unsigned i = 0; i < h->n; i++)
        printk("DIST %s value %x x%d\n", what, h->v[i], h->k[i]);
    printk("DIST %s distinct %d (+%d reads of further values)\n", what,
           h->n + (h->other ? 1 : 0), h->other);
}

static uint32_t sb[NREAD], sa[NREAD], vv[NREAD], cy[NREAD], cf[NREAD], cn[NREAD];
static uint8_t tr[HOLD_MS], tr2[HOLD_MS];
static drain_t dr[2];

// empty-read series: s0, DATA (timed), s1 per read.
static void empty_series(void) {
    for(unsigned i = 0; i < NREAD; i++) {
        sb[i] = STATUS();
        vv[i] = tread(B + O_DATA, &cy[i]);
        sa[i] = STATUS();
    }
}

// distinct STATUS values before and after the reads of an empty series.
static void print_status_pairs(const char *before, const char *after) {
    dist_t p = {0}, q = {0};
    for(unsigned i = 0; i < NREAD; i++) { dist_add(&p, sb[i]); dist_add(&q, sa[i]); }
    print_dist(before, &p);
    print_dist(after, &q);
}

// fill the FIFO with RBGEN set from warm 0xFFFFF; returns the count (DEPTH
// unless the wait timed out).  Leaves RBGEN set.
static unsigned fill(void) {
    wr(O_ST, WSAT);
    wr(O_CTRL, EN);
    (void)T_WAIT_US(CNT(STATUS()) >= DEPTH, WAIT_US);
    return CNT(STATUS());
}

// ------------------------------------------------------------ depth + drain
static unsigned dmax[2], dfirst_ms[2];
static int dtail_ok[2];

// RBGEN is cleared by CTRL <- 0x0, not CTRL <- ctrl & ~RBGEN: with
// JCLK_BYP_SEL=1 the generator keeps delivering words with RBGEN clear
// (XBYPSTOP-20261205-080804: CTRL 0x30/0xFF30 kept filling the FIFO, 0x0
// stopped it), which made the first run's fast drain pop 6 words from 4.
static void depth_one(int k, const char *name, uint32_t ctrl) {
    wr(O_CTRL, 0);
    unsigned n0 = drain();
    wr(O_ST, WSAT);
    uint32_t s_pre = STATUS();
    uint32_t t0 = timer_get_usec();
    PUT32(B + O_CTRL, ctrl);
    poll_trace(tr, HOLD_MS, t0);
    wlog(O_CTRL, ctrl, RD(O_CTRL));     // the CTRL write above, read back after the hold
    unsigned m = tmax(tr, HOLD_MS), first = 0;
    for(unsigned i = 0; i < HOLD_MS; i++) if(tr[i] == m) { first = i + 1; break; }
    int tail = 1;
    for(unsigned i = HOLD_MS - TAIL; i < HOLD_MS; i++) if(tr[i] != DEPTH) tail = 0;
    uint32_t s_end = STATUS();
    wr(O_CTRL, 0);
    drain_pairs(&dr[k]);

    wflush(name);
    t_note("depth %s: CTRL %x, drained %d before; STATUS before enable %x; at end of hold %x",
           name, ctrl, n0, s_pre, s_end);
    print_trace(name, tr, HOLD_MS);
    t_note("depth %s: max count %d, first poll with it at %d ms after the enable; last %d polls "
           "all %d: %s", name, m, first, TAIL, DEPTH, tail ? "yes" : "no");
    print_drain(name, &dr[k]);
    dmax[k] = m;
    dfirst_ms[k] = first;
    dtail_ok[k] = tail;
}

static void check_depth(void) {
    depth_one(0, "depth_ctrl1", EN);
    depth_one(1, "depth_fast", FAST);
    wr(O_CTRL, 0);
    wflush("depth");
    int pos = dmax[0] == DEPTH && dmax[1] == DEPTH && dtail_ok[0] && dtail_ok[1];
    int ctl = dfirst_ms[0] && dfirst_ms[0] < 1000 && dfirst_ms[1] && dfirst_ms[1] < 1000;
    t_note("depth control: time to max %d ms and %d ms (must be under 1000)", dfirst_ms[0],
           dfirst_ms[1]);
    t_fact("rng.fifo.depth", "R9.depth", pos, ctl, "max%d_%d_tail%s", dmax[0], dmax[1],
           dtail_ok[0] && dtail_ok[1] ? "full" : "notfull");

    int p0 = pops_ok(&dr[0], dmax[0]), p1 = pops_ok(&dr[1], dmax[1]);
    t_note("drain: ctrl1 %d words from %d, one per read %s; fast %d words from %d, %s",
           dr[0].n, dmax[0], p0 ? "yes" : "no", dr[1].n, dmax[1], p1 ? "yes" : "no");
    t_fact("rng.data.read_pops_fifo", "R9.drain", p0 && p1 && dmax[0] && dmax[1], 1,
           "pops%d_%d", dr[0].n, dr[1].n);
}

// ------------------------------------------------------------ empty_read
static void check_empty_read(void) {
    wr(O_CTRL, 0);
    drain_pairs(&dr[0]);
    uint32_t last = dr[0].n ? dr[0].w[dr[0].n - 1] : dr[1].n ? dr[1].w[dr[1].n - 1] : 0;
    wflush("empty_read");
    t_note("empty_read: CTRL %x, STATUS %x, drained %d now; last word popped before %x",
           RD(O_CTRL), STATUS(), dr[0].n, last);

    empty_series();
    for(unsigned i = 0; i < NREAD; i++) (void)tread(B + O_FF, &cf[i]);

    // non-empty reference: refill (RBGEN set, warm 0xFFFFF), RBGEN clear, 4 reads.
    wr(O_ST, WSAT);
    wflush("empty_read_ref");
    unsigned bad_rb = 0, tmo = 0, nonempty_bad = 0;
    for(unsigned r = 0; r < NREAD / DEPTH; r++) {
        PUT32(B + O_CTRL, EN);
        if(RD(O_CTRL) != EN) bad_rb++;
        if(T_WAIT_US(CNT(STATUS()) >= DEPTH, WAIT_US) < 0) tmo++;
        PUT32(B + O_CTRL, 0);
        if(RD(O_CTRL) != 0) bad_rb++;
        for(unsigned k = 0; k < DEPTH; k++) {
            if(!CNT(STATUS())) nonempty_bad++;
            (void)tread(B + O_DATA, &cn[r * DEPTH + k]);
        }
    }
    unsigned left = drain();
    t_note("empty_read reference: %d refills (CTRL <- 0x1, wait count %d, CTRL <- 0x0, %d "
           "reads): CTRL read-back mismatches %d, wait timeouts %d, reads made with count 0 %d; "
           "%d left after", NREAD / DEPTH, DEPTH, DEPTH, bad_rb, tmo, nonempty_bad, left);

    dist_t h = {0};
    int count_ok = 1;
    for(unsigned i = 0; i < NREAD; i++) {
        dist_add(&h, vv[i]);
        if(CNT(sb[i]) || CNT(sa[i])) count_ok = 0;
    }
    print_dist("empty_read", &h);
    print_status_pairs("empty_read_status_before", "empty_read_status_after");
    t_note("empty_read: value equals the last word popped before: %s",
           h.n == 1 && !h.other && h.v[0] == last ? "yes" : "no");
    mmm_t me = mmm(cy, NREAD), mf = mmm(cf, NREAD), mn = mmm(cn, NREAD);
    print_mmm("empty_DATA", me);
    print_mmm("FF_THRES", mf);
    print_mmm("nonempty_DATA", mn);
    t_check("R9.empty_read_count", count_ok, "count 0 before and after every empty read");

    int one = h.n == 1 && !h.other;
    if(one)
        t_fact("rng.data.empty_read.value", "R9.empty_read", 1, 1, "%x", h.v[0]);
    else
        t_fact("rng.data.empty_read.value", "R9.empty_read", 0, 1, "distinct%d",
               h.n + (h.other ? 1 : 0));
    uint32_t ref = mn.max > mf.max ? mn.max : mf.max;
    int ctl = !bad_rb && !tmo && !nonempty_bad;
    t_note("no_stall: empty max %d cycles vs reference max %d (nonempty %d, FF_THRES %d); "
           "reference valid %s", me.max, ref, mn.max, mf.max, ctl ? "yes" : "no");
    t_fact("rng.data.empty_read.no_stall", "R9.empty_read", me.max <= ref, ctl, "%dcyc_vs_%dcyc",
           me.max, ref);
}

// ------------------------------------------------------------ empty_read_warmup
static void check_empty_read_warmup(void) {
    wr(O_CTRL, 0);
    unsigned n0 = drain();
    wr(O_ST, 0);
    wr(O_CTRL, EN);
    uint32_t t0 = timer_get_usec();
    empty_series();
    uint32_t t1 = timer_get_usec();
    int w = T_WAIT_US(CNT(STATUS()) > 0, WAIT_US);
    uint32_t t2 = timer_get_usec();
    uint32_t s_first = STATUS();
    wr(O_CTRL, 0);
    unsigned n1 = drain();
    wflush("empty_read_warmup");
    t_note("empty_read_warmup: drained %d before; 1000 reads from %d to %d us after CTRL <- 0x1; "
           "first word %d us after the enable (wait %d), STATUS then %x; drained %d after",
           n0, 0, t1 - t0, t2 - t0, w, s_first, n1);
    t_note("empty_read_warmup: STATUS before read 0 %x, after read 999 %x", sb[0], sa[NREAD - 1]);

    dist_t h = {0}, all = {0};
    unsigned nz = 0;
    for(unsigned i = 0; i < NREAD; i++) {
        dist_add(&all, vv[i]);
        if(!CNT(sb[i]) && !CNT(sa[i])) { nz++; dist_add(&h, vv[i]); }
    }
    print_dist("warmup_count0", &h);
    print_dist("warmup_all", &all);
    print_status_pairs("warmup_status_before", "warmup_status_after");
    print_mmm("warmup_DATA", mmm(cy, NREAD));
    t_note("empty_read_warmup: %d reads with count 0 at both brackets (control needs >= 100)", nz);
    int one = h.n == 1 && !h.other;
    if(one)
        t_fact("rng.warmup.output_during_warmup", "R9.empty_read_warmup", 1, nz >= 100, "%x",
               h.v[0]);
    else
        t_fact("rng.warmup.output_during_warmup", "R9.empty_read_warmup", 0, nz >= 100,
               "distinct%d", h.n + (h.other ? 1 : 0));
}

// ------------------------------------------------------------ disable_queued
static void check_disable_queued(void) {
    // control: CTRL left at 0x1, FIFO drained while running, 1 s trace.
    unsigned c_fill = fill();
    unsigned n_ctl = drain();
    uint32_t s_ctl = STATUS();
    uint32_t t0 = timer_get_usec();
    poll_trace(tr2, TRACE_MS, t0);
    int ctl = tmax(tr2, TRACE_MS) > CNT(s_ctl);

    // positive: the FIFO is full again after the control second.
    uint32_t sbef = STATUS();
    PUT32(B + O_CTRL, 0);
    uint32_t saft = STATUS();
    wlog(O_CTRL, 0, RD(O_CTRL));
    t0 = timer_get_usec();
    poll_trace(tr, TRACE_MS, t0);
    drain_pairs(&dr[0]);
    t0 = timer_get_usec();
    uint8_t *tr3 = tr + TRACE_MS;
    poll_trace(tr3, TRACE_MS, t0);

    wflush("disable_queued");
    t_note("disable_queued control: filled to %d, drained %d while running, STATUS %x", c_fill,
           n_ctl, s_ctl);
    print_trace("disable_control_ctrl1", tr2, TRACE_MS);
    t_note("disable_queued: STATUS before CTRL <- 0x0 %x (count %d), right after %x (count %d)",
           sbef, CNT(sbef), saft, CNT(saft));
    print_trace("disable_after_write", tr, TRACE_MS);
    print_drain("disable", &dr[0]);
    print_trace("disable_after_drain", tr3, TRACE_MS);

    unsigned ca = CNT(saft), cb = CNT(sbef);
    int no_rise = tmax(tr, TRACE_MS) <= ca, stays0 = tmax(tr3, TRACE_MS) == 0 && !CNT(dr[0].st[dr[0].n]);
    int no_fall = 1;
    for(unsigned i = 0; i < TRACE_MS; i++) if(tr[i] != ca) no_fall = 0;
    t_check("R9.disable_queued_full", cb == DEPTH, "FIFO full before the disable: count %d", cb);
    t_note("disable_queued: count never above %d after the write: %s; 0 for 1 s after the drain: "
           "%s; unchanged for 1 s without reads: %s; control rose: %s", ca,
           no_rise ? "yes" : "no", stays0 ? "yes" : "no", no_fall ? "yes" : "no",
           ctl ? "yes" : "no");
    t_fact("rng.disable.sequence", "R9.disable_queued", no_rise && stays0, ctl, "%s",
           no_rise && stays0 ? "stops" : "continues");
    int keep = ca == cb && no_fall && pops_ok(&dr[0], ca);
    t_fact("rng.ctrl.rbgen.clear_keeps_fifo", "R9.disable_queued", keep, 1, "kept%d_of%d_drained%d",
           ca, cb, dr[0].n);
}

// ------------------------------------------------------------ reenable_queued
static void check_reenable_queued(void) {
    int ok = 1;
    for(int k = 0; k < 2; k++) {
        const char *name = k ? "reenable_warm40000" : "reenable_nowrite";
        unsigned c_fill = fill();
        uint32_t s_b = STATUS();
        PUT32(B + O_CTRL, 0);
        uint32_t s_a = STATUS();
        wlog(O_CTRL, 0, RD(O_CTRL));
        uint32_t s_w = 0;
        if(k) { PUT32(B + O_ST, WLINUX); s_w = STATUS(); wlog(O_ST, WLINUX, s_w); }
        uint32_t t_re = timer_get_usec();
        PUT32(B + O_CTRL, EN);
        uint32_t s_r = STATUS();
        wlog(O_CTRL, EN, RD(O_CTRL));
        drain_pairs(&dr[k]);
        int w = T_WAIT_US(CNT(STATUS()) > 0, WAIT_US);
        uint32_t t_next = timer_get_usec() - t_re;
        uint32_t s_n = STATUS();
        wr(O_CTRL, 0);
        unsigned n_after = drain();
        wflush(name);
        t_note("%s: filled to %d; STATUS before CTRL <- 0x0 %x (count %d), after %x (count %d)",
               name, c_fill, s_b, CNT(s_b), s_a, CNT(s_a));
        if(k) t_note("%s: STATUS <- %x, read back %x", name, WLINUX, s_w);
        t_note("%s: right after CTRL <- 0x1: STATUS %x (count %d)", name, s_r, CNT(s_r));
        print_drain(name, &dr[k]);
        t_note("%s: next word (count > 0 after the drain) %d us after the re-enable (wait %d), "
               "STATUS then %x; drained %d after CTRL <- 0x0", name, t_next, w, s_n, n_after);
        int c_ok = CNT(s_r) == CNT(s_b) && pops_ok(&dr[k], CNT(s_b)) && CNT(s_b) == DEPTH;
        t_note("%s: count after re-enable equals count before disable and drain returns that "
               "many: %s", name, c_ok ? "yes" : "no");
        ok = ok && c_ok;
    }
    t_fact("rng.ctrl.rbgen.reenable_keeps_fifo", "R9.reenable_queued", ok, 1, "drained%d_%d",
           dr[0].n, dr[1].n);
}

// ------------------------------------------------------------ status_write_queued
static void check_status_write_queued(uint32_t entry_status) {
    unsigned c_fill = fill();
    wr(O_CTRL, 0);
    uint32_t s0 = STATUS();
    uint32_t warm = WARM(s0);
    uint32_t wv[4] = { (CNT(s0) << DF_RNG_STATUS_RND_VAL_SHIFT) | warm,
                       DF_RNG_STATUS_RND_VAL_MASK | warm, warm, entry_status };
    uint32_t b4[4], af[4];
    for(int i = 0; i < 4; i++) {
        b4[i] = STATUS();
        PUT32(B + O_ST, wv[i]);
        af[i] = STATUS();
        wlog(O_ST, wv[i], af[i]);
    }
    drain_pairs(&dr[0]);
    wflush("status_write_queued");
    t_note("status_write_queued: filled to %d, CTRL <- 0x0, STATUS %x", c_fill, s0);
    int pos = 1;
    for(int i = 0; i < 4; i++) {
        printk("STW %d STATUS before %x <- %x after %x (count %d -> %d)\n", i, b4[i], wv[i],
               af[i], CNT(b4[i]), CNT(af[i]));
        if(CNT(af[i]) != CNT(b4[i])) pos = 0;
    }
    print_drain("status_write", &dr[0]);
    t_fact("rng.status.rnd_val.access", "R9.status_write_queued", pos, 1, "%s",
           pos ? "count_unchanged" : "count_changed");

    // running: warm 0xFFFFF, RBGEN set, FIFO full, two words drained, then
    // STATUS <- 0x40000 while running.
    unsigned c2 = fill();
    uint32_t d0 = STATUS(); uint32_t w0 = RD(O_DATA);
    uint32_t d1 = STATUS(); uint32_t w1 = RD(O_DATA);
    uint32_t sb4 = STATUS();
    uint32_t c_0 = host_ccnt_rd();
    PUT32(B + O_ST, WLINUX);
    uint32_t saf = STATUS();
    uint32_t c_1 = host_ccnt_rd();
    wlog(O_ST, WLINUX, saf);
    uint32_t t0 = timer_get_usec();
    int first = -1;
    unsigned i = 0;
    while(i < ST_TRACE_MS) {
        uint32_t s = STATUS();
        uint32_t dt = timer_get_usec() - t0;
        if(first < 0 && CNT(s) > CNT(saf)) first = (int)dt;
        if(dt >= (i + 1) * 1000u) tr[i++] = CNT(s);
    }
    uint32_t s_end = STATUS();
    wr(O_CTRL, 0);
    unsigned n_after = drain();
    wflush("status_write_running");
    t_note("status_write running: filled to %d; STATUS %x DATA %x, STATUS %x DATA %x", c2, d0, w0,
           d1, w1);
    uint32_t el_ns = timing_cyc_ns(c_1 - c_0, hz);
    t_note("status_write running: STATUS before %x (count %d) <- %x, read back %x (count %d, "
           "warm %x) %d ns later", sb4, CNT(sb4), WLINUX, saf, CNT(saf), WARM(saf), el_ns);
    print_trace("status_write_running", tr, ST_TRACE_MS);
    t_note("status_write running: first count increase %d us after the write; STATUS at end %x; "
           "drained %d", first, s_end, n_after);
    // warm counts up at ~852 kHz (R6), under one count per us: allow
    // (elapsed us + 1) counts above the written value.
    uint32_t up = WARM(saf) - WLINUX;
    int warm_ok = WARM(saf) >= WLINUX && up <= el_ns / 1000 + 1;
    int cnt_ok = CNT(saf) == CNT(sb4);
    t_note("status_write running: warm read back is the written value or counted up from it: %s "
           "(+%d); count unchanged by the write: %s", warm_ok ? "yes" : "no", up,
           cnt_ok ? "yes" : "no");
    t_fact("rng.status.access", "R9.status_write_queued", warm_ok && cnt_ok, 1, "warm%x_cnt%d_%d",
           WARM(saf), CNT(sb4), CNT(saf));
}

void notmain(void) {
    t_begin("R9");
    uint32_t e_ctrl = RD(O_CTRL), e_st = RD(O_ST), e_ff = RD(O_FF), e_im = RD(O_IM);
    t_note("entry: CTRL=%x STATUS=%x DATA=%x FF_THRES=%x INT_MASK=%x", e_ctrl, e_st, RD(O_DATA),
           e_ff, e_im);
    hz = timing_clocks();

    check_depth();
    check_empty_read();
    check_empty_read_warmup();
    check_disable_queued();
    check_reenable_queued();
    check_status_write_queued(e_st);

    wr(O_CTRL, 0);
    unsigned n = drain();
    wr(O_ST, WARM(e_st));
    wr(O_FF, e_ff);
    wr(O_IM, e_im);
    wr(O_CTRL, e_ctrl);
    wflush("exit");
    t_note("exit: drained %d; CTRL=%x STATUS=%x FF_THRES=%x INT_MASK=%x", n, RD(O_CTRL),
           RD(O_ST), RD(O_FF), RD(O_IM));
    (void)timing_clocks();
    timing_ccnt_restore();
    t_end();
}
