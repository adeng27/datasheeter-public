// RNG field tests, by mode (see include/fields.h).
//
// mode masks (R5):
//   start  every offset +0x00..+0x1C read and printed before any write.
//   then, per register, 34 writes: 0x0, 0xFFFFFFFF, 1<<0 .. 1<<31.  Each
//   write is read back and immediately followed by a write of the value the
//   register held before the test (its "entry" value), so no two patterns
//   combine.  Results are buffered and printed after the register's writes.
//   A bit is writable when it reads back 1 after the single-bit write of it
//   and 0 after the all-zero write.
//   CTRL first (the generator may start for microseconds while bit 0 is set);
//   then CTRL <- 0 and the FIFO drained, so STATUS and DATA are tested with
//   the count at 0; then FF_THRES, INT_MASK and the tail +0x14..+0x1C, each
//   tail write bracketed by reads of CTRL/STATUS/FF_THRES/INT_MASK.
//   Writes go only to base+0x00..0x1C; every register ends at its entry value.
#include "host.h"
#include "dtest.h"
#include "device-facts.h"
#include "fields.h"

// All modes in one program (R8): fields_set_test() renames the test id of
// every check and fact that follows (NULL: the mode's own R5/R6/R7 ids), and
// every t_fact verdict is recorded for fields_verdict().  The macro keeps the
// t_fact("<fact>", ...) spelling that facts.py cross-checks; (t_fact) is the
// harness function.
static const char *test_override;
void fields_set_test(const char *test) { test_override = test; }
static const char *TID(const char *t) { return test_override ? test_override : t; }

#define NREC        48          // our choice: > the 31 rng + 4 bcm facts the modes report
static struct { const char *id; t_verdict_t v; } rec[NREC];
static int nrec;

static int same(const char *a, const char *b) {
    while(*a && *a == *b) a++, b++;
    return *a == *b;
}

static void record(const char *id, t_verdict_t v) {
    for(int i = 0; i < nrec; i++)
        if(same(rec[i].id, id)) { rec[i].v = v; return; }
    if(nrec < NREC) { rec[nrec].id = id; rec[nrec].v = v; nrec++; }
}

int fields_verdict(const char *id) {
    for(int i = 0; i < nrec; i++)
        if(same(rec[i].id, id)) return rec[i].v;
    return -1;
}

#define t_fact(id, test, pos, neg, ...) \
    ({ t_verdict_t v_ = (t_fact)(id, TID(test), pos, neg, __VA_ARGS__); record(id, v_); v_; })

#define B           DF_RNG_ARM_BASE
#define RD(off)     GET32(B + (off))
#define CNT(st)     ((st) >> DF_RNG_STATUS_RND_VAL_SHIFT)
#define NCNT()      CNT(RD(DF_RNG_STATUS_OFF))

#define NPAT        34          // from the check: 0, ~0, 32 single bits
#define MAXDRAIN    1024        // our choice: bound on the drain loop
#define TAIL_LO     0x14        // from R2.extent: offsets past INT_MASK
#define TAIL_HI     0x1C

static uint32_t pat(int i) {
    return i == 0 ? 0 : i == 1 ? 0xFFFFFFFFu : 1u << (i - 2);
}

static const char *pname(int i) {
    static char buf[8];
    if(i == 0) return "zero";
    if(i == 1) return "ones";
    buf[0] = 'b';
    int b = i - 2;
    buf[1] = '0' + b / 10;
    buf[2] = '0' + b % 10;
    buf[3] = 0;
    return buf;
}

// the four named registers other than the one under test, for the tail.
static const uint32_t named[4] = {
    DF_RNG_CTRL_OFF, DF_RNG_STATUS_OFF, DF_RNG_FF_THRES_OFF, DF_RNG_INT_MASK_OFF
};

typedef struct {
    uint32_t entry, restored;
    uint32_t rb[NPAT];          // read-back of the register after each write
    uint32_t st_before[NPAT];   // STATUS just before each write
    uint32_t st_after[NPAT];    // STATUS after the write (DATA test: count check)
    uint32_t d_after[NPAT];     // DATA read after the write (DATA test only)
    uint32_t k0[NPAT][4], k1[NPAT][4];  // named registers before/after (tail)
    uint32_t wmask, ones_rb;
} mres_t;

static mres_t res;

static uint32_t writable(const mres_t *r) {
    uint32_t m = 0;
    for(int b = 0; b < 32; b++)
        if(((r->rb[b + 2] >> b) & 1) && !((r->rb[0] >> b) & 1))
            m |= 1u << b;
    return m;
}

// write every pattern to <off>, read back, restore the entry value.
// data=1: after each write read STATUS then DATA (and STATUS before).
// tail=1: read the named registers before and after each write.
static void run_writes(uint32_t off, int data, int tail) {
    mres_t *r = &res;
    r->entry = RD(off);
    for(int i = 0; i < NPAT; i++) {
        if(tail)
            for(int k = 0; k < 4; k++) r->k0[i][k] = RD(named[k]);
        r->st_before[i] = RD(DF_RNG_STATUS_OFF);
        PUT32(B + off, pat(i));
        r->rb[i] = RD(off);
        if(data) {
            r->st_after[i] = RD(DF_RNG_STATUS_OFF);
            r->d_after[i] = RD(DF_RNG_DATA_OFF);
        }
        if(tail)
            for(int k = 0; k < 4; k++) r->k1[i][k] = RD(named[k]);
        PUT32(B + off, r->entry);
    }
    r->restored = RD(off);
    r->wmask = writable(r);
    r->ones_rb = r->rb[1];
}

static void print_writes(const char *name, uint32_t off, int data, int tail) {
    mres_t *r = &res;
    t_note("%s(+%x) entry %x", name, off, r->entry);
    for(int i = 0; i < NPAT; i++) {
        if(data)
            printk("MASK %s %s w=%x rb=%x st_before=%x st_after=%x data=%x\n", name,
                   pname(i), pat(i), r->rb[i], r->st_before[i], r->st_after[i],
                   r->d_after[i]);
        else if(tail)
            printk("MASK %s %s w=%x rb=%x before C=%x S=%x F=%x I=%x after C=%x S=%x F=%x "
                   "I=%x\n", name, pname(i), pat(i), r->rb[i], r->k0[i][0], r->k0[i][1],
                   r->k0[i][2], r->k0[i][3], r->k1[i][0], r->k1[i][1], r->k1[i][2],
                   r->k1[i][3]);
        else
            printk("MASK %s %s w=%x rb=%x st_before=%x\n", name, pname(i), pat(i), r->rb[i],
                   r->st_before[i]);
    }
    t_note("%s(+%x) entry %x restored-readback %x%s; zero-readback %x ones-readback %x "
           "WRITABLE_MASK %x", name, off, r->entry, r->restored,
           r->restored == r->entry ? "" : " RESTORE-MISMATCH", r->rb[0], r->ones_rb,
           r->wmask);
}

static unsigned drain(void) {
    unsigned n = 0;
    while(NCNT() && n < MAXDRAIN) {
        (void)RD(DF_RNG_DATA_OFF);
        n++;
    }
    return n;
}

static void show(const char *tag) {
    t_note("%s CTRL=%x STATUS=%x FF_THRES=%x INT_MASK=%x", tag, RD(DF_RNG_CTRL_OFF),
           RD(DF_RNG_STATUS_OFF), RD(DF_RNG_FF_THRES_OFF), RD(DF_RNG_INT_MASK_OFF));
}

// a CTRL field fact: SUPPORTS when every bit of <f> is writable.
static void ctrl_field(const char *id, uint32_t f, uint32_t wm, int restore_ok) {
    t_fact(id, "R5.ctrl_mask", (wm & f) == f, restore_ok, "%x", wm & f);
}

void fields_masks(void) {
    // ------------------------------------------------------------ start
    uint32_t start[8];
    for(int i = 0; i < 8; i++)
        start[i] = RD(4 * i);
    for(int i = 0; i < 8; i++)
        t_note("START +%x = %x", 4 * i, start[i]);
    t_check(TID("R5.start"), 1, "CTRL=%x STATUS=%x DATA=%x FF_THRES=%x INT_MASK=%x +14=%x +18=%x "
            "+1C=%x", start[0], start[1], start[2], start[3], start[4], start[5], start[6],
            start[7]);

    // ------------------------------------------------------------ CTRL
    run_writes(DF_RNG_CTRL_OFF, 0, 0);
    print_writes("CTRL", DF_RNG_CTRL_OFF, 0, 0);
    uint32_t wm = res.wmask;
    int rok = res.restored == res.entry;
    show("after CTRL writes:");
    t_result("ctrl_wmask", wm);
    ctrl_field("rng.ctrl.rbg2x.mask", DF_RNG_CTRL_RBG2X, wm, rok);
    ctrl_field("rng.ctrl.comblk1_osc_dis.mask", DF_RNG_CTRL_COMBLK1_OSC_DIS, wm, rok);
    ctrl_field("rng.ctrl.comblk2_osc_dis.mask", DF_RNG_CTRL_COMBLK2_OSC_DIS, wm, rok);
    ctrl_field("rng.ctrl.jclk_byp_div_cnt.mask", DF_RNG_CTRL_JCLK_BYP_DIV_CNT, wm, rok);
    ctrl_field("rng.ctrl.jclk_byp_src.mask", DF_RNG_CTRL_JCLK_BYP_SRC, wm, rok);
    ctrl_field("rng.ctrl.jclk_byp_sel.mask", DF_RNG_CTRL_JCLK_BYP_SEL, wm, rok);
    t_fact("rng.ctrl.reserved_mask", "R5.ctrl_mask", (wm & DF_RNG_CTRL_RESERVED) == 0, rok,
           "%x", wm & DF_RNG_CTRL_RESERVED);
    t_fact("rng.ctrl.access", "R5.ctrl_mask", wm != 0, rok, "%s", wm ? "RW" : "RO");
    t_check(TID("R5.ctrl_mask"), rok, "writable mask %x, ones read back %x, entry %x restored %x",
            wm, res.ones_rb, res.entry, res.restored);

    // ------------------------------------------------------------ quiesce
    PUT32(B + DF_RNG_CTRL_OFF, 0);
    unsigned dr = drain();
    t_note("CTRL <- 0 (readback %x); drained %d words; STATUS %x", RD(DF_RNG_CTRL_OFF), dr,
           RD(DF_RNG_STATUS_OFF));

    // ------------------------------------------------------------ STATUS
    run_writes(DF_RNG_STATUS_OFF, 0, 0);
    print_writes("STATUS", DF_RNG_STATUS_OFF, 0, 0);
    wm = res.wmask;
    rok = res.restored == res.entry;
    unsigned cnt_echo = 0, cnt_max = 0;
    for(int i = 0; i < NPAT; i++) {
        uint32_t wc = CNT(pat(i)), rc = CNT(res.rb[i]), bc = CNT(res.st_before[i]);
        if(rc == wc && wc != bc) {
            cnt_echo++;
            t_note("  STATUS %s: count field reads back the written %x (count before %d)",
                   pname(i), wc, bc);
        }
        if(rc > cnt_max) cnt_max = rc;
    }
    t_result("status_wmask", wm);
    t_result("status_count_echoes", cnt_echo);
    t_fact("rng.status.warm_cnt.mask", "R5.status_mask",
           (wm & DF_RNG_STATUS_WARM_CNT_MASK) == DF_RNG_STATUS_WARM_CNT_MASK, rok, "%x",
           wm & DF_RNG_STATUS_WARM_CNT_MASK);
    t_fact("rng.status.reserved_mask", "R5.status_mask", (wm & DF_RNG_STATUS_RESERVED) == 0,
           rok, "%x", wm & DF_RNG_STATUS_RESERVED);
    t_fact("rng.status.access", "R5.status_mask", wm != 0, rok, "%s", wm ? "RW" : "RO");
    t_fact("rng.status.rnd_val.access", "R5.status_mask", cnt_echo == 0, rok, "%s",
           cnt_echo ? "RW" : "RO");
    t_check(TID("R5.status_mask"), rok, "writable mask %x, ones read back %x, %d count echoes, max "
            "count read %d, entry %x restored %x", wm, res.ones_rb, cnt_echo, cnt_max,
            res.entry, res.restored);

    // ------------------------------------------------------------ DATA
    run_writes(DF_RNG_DATA_OFF, 1, 0);
    print_writes("DATA", DF_RNG_DATA_OFF, 1, 0);
    unsigned echo = 0, cnt_nz = 0;
    for(int i = 0; i < NPAT; i++) {
        uint32_t p = pat(i);
        if(p && (res.rb[i] == p || res.d_after[i] == p)) {
            echo++;
            t_note("  DATA %s: a read returned the written %x", pname(i), p);
        }
        cnt_nz += CNT(res.st_before[i]) != 0 || CNT(res.st_after[i]) != 0;
    }
    cnt_nz += NCNT() != 0;
    t_result("data_echoes", echo);
    t_result("data_count_nonzero", cnt_nz);
    t_fact("rng.data.access", "R5.data_mask", echo == 0 && cnt_nz == 0, 1, "%s",
           echo ? "RW" : cnt_nz ? "COUNT" : "RO");
    t_check(TID("R5.data_mask"), echo == 0 && cnt_nz == 0, "%d reads returned a written nonzero "
            "pattern; %d writes with a nonzero count around them; readback-derived mask %x",
            echo, cnt_nz, res.wmask);

    // ------------------------------------------------------------ FF_THRES
    run_writes(DF_RNG_FF_THRES_OFF, 0, 0);
    print_writes("FF_THRES", DF_RNG_FF_THRES_OFF, 0, 0);
    wm = res.wmask;
    rok = res.restored == res.entry;
    t_result("ff_thres_wmask", wm);
    t_fact("rng.ff_thres.thresh.mask", "R5.ff_thres_mask", wm == DF_RNG_FF_THRES_THRESH, rok,
           "%x", wm);
    t_check(TID("R5.ff_thres_mask"), rok, "writable mask %x, ones read back %x, entry %x restored "
            "%x", wm, res.ones_rb, res.entry, res.restored);

    // ------------------------------------------------------------ INT_MASK
    run_writes(DF_RNG_INT_MASK_OFF, 0, 0);
    print_writes("INT_MASK", DF_RNG_INT_MASK_OFF, 0, 0);
    wm = res.wmask;
    rok = res.restored == res.entry;
    t_result("int_mask_wmask", wm);
    t_fact("rng.int_mask.reserved_mask", "R5.int_mask_mask",
           (wm & DF_RNG_INT_MASK_RESERVED) == 0, rok, "%x", wm & DF_RNG_INT_MASK_RESERVED);
    t_check(TID("R5.int_mask_mask"), rok, "writable mask %x, ones read back %x, entry %x restored "
            "%x", wm, res.ones_rb, res.entry, res.restored);

    // ------------------------------------------------------------ tail
    int tail_ok = 1;
    for(uint32_t off = TAIL_LO; off <= TAIL_HI; off += 4) {
        char nm[8] = { '+', '0' + off / 16, "0123456789ABCDEF"[off % 16], 0 };
        run_writes(off, 0, 1);
        print_writes(nm, off, 0, 1);
        unsigned moved = 0;
        for(int i = 0; i < NPAT; i++)
            for(int k = 0; k < 4; k++)
                if(named[k] != DF_RNG_STATUS_OFF && res.k0[i][k] != res.k1[i][k])
                    moved++;
        t_note("%s: writable mask %x; %d CTRL/FF_THRES/INT_MASK changes across its writes",
               nm, res.wmask, moved);
        t_result(off == 0x14 ? "tail14_wmask" : off == 0x18 ? "tail18_wmask" : "tail1c_wmask",
                 res.wmask);
        tail_ok &= res.restored == res.entry;
    }
    t_check(TID("R5.tail_mask"), tail_ok, "+14..+1C written, read back and restored");

    // ------------------------------------------------------------ restore
    PUT32(B + DF_RNG_CTRL_OFF, 0);
    t_note("drained %d", drain());
    for(int i = 0; i < 8; i++)
        if(i != 2 && RD(4 * i) != start[i]) {
            PUT32(B + 4 * i, start[i]);
            t_note("restore +%x <- %x readback %x", 4 * i, start[i], RD(4 * i));
        }
    show("exit");
}

// ======================================================================
// modes ctrl and status (R6): before/after measurements.
//
// A rate is the number of status-checked DATA reads (STATUS read, then as many
// DATA reads as its count) per second over a 1 s system-timer window
// (timer_get_usec, 1 MHz).  Each trial: CTRL written, FIFO drained, first
// word waited for (5 s bound, printed), then one window.  No first word
// within 5 s: rate 0 for that trial (a measured result).  The settings of a
// check are interleaved: RTRIALS rounds, one trial of each setting per round,
// because the generator's rate in its default clocking drifts by ~0.3 percent
// over tens of seconds (R6 first run).  "Differs" means non-overlapping trial
// ranges.  Results are buffered and printed after all rounds.

#define RTRIALS     5           // from R6: 5 trials per setting
#define WIN_US      1000000     // from R6: 1 s windows
#define FIRST_US    5000000     // from R6.rbgen: 5 s bound for a first word
#define QUIET_US    2000000     // from R6.rbgen: count must stay 0 for 2 s
#define NWORDS      4096        // from R6.data_bits / comblk_osc_dis
#define WORDS_US    10000000    // our choice: bound on collecting NWORDS words
#define WTRIALS     3           // from R6.warm_cnt: 3 trials per value
#define WARM_TOL_US 6000        // from R11 fit: max |re-enable residual| 5711.7 us
                                // (ladder/results/R11-fit-startup.txt); the drift
                                // control allows the repeat sets this much apart
#define GROW_US     200000      // our choice: STATUS sampled 200 ms with no reads

typedef struct {
    uint32_t ctrl, rb;          // written and read-back CTRL
    int first_us[RTRIALS];      // -1: no word within FIRST_US
    uint32_t r[RTRIALS];        // words/s
    uint32_t maxc[RTRIALS];     // largest count seen in a window poll
    uint32_t backlog[RTRIALS];  // window polls that saw a count above 1
    uint32_t polls[RTRIALS];
    uint32_t min, max, sum;
} rate_t;

static int overlap(const rate_t *a, const rate_t *b) {
    return a->min <= b->max && b->min <= a->max;
}

static void set_ctrl(uint32_t v) {
    PUT32(B + DF_RNG_CTRL_OFF, v);
}

// trial <t> of one setting: write CTRL, drain, wait for the first word, then
// one window.  The window reads STATUS and then as many DATA words as its
// count says (all were queued at the STATUS read), checking the timer every
// 16 polls; words/s = words * 1e6 / elapsed us.
static void rate_trial(rate_t *s, uint32_t ctrl, int t) {
    s->ctrl = ctrl;
    set_ctrl(ctrl);
    s->rb = RD(DF_RNG_CTRL_OFF);
    drain();
    s->first_us[t] = T_WAIT_US(NCNT() != 0, FIRST_US);
    uint32_t n = 0, maxc = 0, bl = 0, polls = 0, dt = 0;
    if(s->first_us[t] >= 0) {
        (void)RD(DF_RNG_DATA_OFF);
        uint32_t t0 = timer_get_usec();
        while(1) {
            uint32_t c = NCNT();
            for(uint32_t k = 0; k < c; k++)
                (void)RD(DF_RNG_DATA_OFF);
            n += c;
            if(c > maxc) maxc = c;
            bl += c > 1;
            if((++polls & 15) == 0 && (dt = t_since(t0)) >= WIN_US)
                break;
        }
        n = (uint32_t)((uint64_t)n * 1000000 / dt);
    }
    s->r[t] = n;
    s->maxc[t] = maxc;
    s->backlog[t] = bl;
    s->polls[t] = polls;
}

static void rate_stats(rate_t *s) {
    s->min = 0xFFFFFFFFu;
    s->max = s->sum = 0;
    for(int t = 0; t < RTRIALS; t++) {
        s->sum += s->r[t];
        if(s->r[t] < s->min) s->min = s->r[t];
        if(s->r[t] > s->max) s->max = s->r[t];
    }
}

// RTRIALS rounds; each round runs one trial of every setting in order, so a
// slow drift of the generator's rate reaches every setting alike.
static void measure_rates(rate_t *s, const uint32_t *ctrl, int n) {
    for(int t = 0; t < RTRIALS; t++)
        for(int i = 0; i < n; i++)
            rate_trial(&s[i], ctrl[i], t);
    for(int i = 0; i < n; i++)
        rate_stats(&s[i]);
}

static void print_rate(const char *label, const rate_t *s) {
    printk("RATE %s CTRL=%x readback %x words/s %d %d %d %d %d min %d max %d mean %d\n", label,
           s->ctrl, s->rb, s->r[0], s->r[1], s->r[2], s->r[3], s->r[4], s->min, s->max,
           s->sum / RTRIALS);
    printk("  first_word_us %d %d %d %d %d; max count %d %d %d %d %d; polls with count>1 "
           "%d %d %d %d %d of %d %d %d %d %d\n", s->first_us[0], s->first_us[1], s->first_us[2],
           s->first_us[3], s->first_us[4], s->maxc[0], s->maxc[1], s->maxc[2], s->maxc[3],
           s->maxc[4], s->backlog[0], s->backlog[1], s->backlog[2], s->backlog[3],
           s->backlog[4], s->polls[0], s->polls[1], s->polls[2], s->polls[3], s->polls[4]);
}

// word statistics over up to NWORDS status-checked words at the current CTRL.
typedef struct {
    uint32_t n, eq, or_, and_, ones, w[4];
    uint32_t us;
} wstat_t;

static void collect_words(wstat_t *w) {
    w->n = w->eq = w->or_ = w->ones = 0;
    w->and_ = 0xFFFFFFFFu;
    uint32_t prev = 0, t0 = timer_get_usec();
    while(w->n < NWORDS && t_since(t0) < WORDS_US) {
        if(!NCNT()) continue;
        uint32_t d = RD(DF_RNG_DATA_OFF);
        if(w->n && d == prev) w->eq++;
        if(w->n < 4) w->w[w->n] = d;
        w->or_ |= d;
        w->and_ &= d;
        for(uint32_t x = d; x; x &= x - 1) w->ones++;
        prev = d;
        w->n++;
    }
    w->us = t_since(t0);
}

static void print_words(const char *label, const wstat_t *w) {
    uint32_t bits = w->n * 32;
    printk("WORDS %s n=%d in %d us consecutive_equal=%d OR=%x AND=%x ones=%d of %d bits "
           "(ppm %d) first %x %x %x %x\n", label, w->n, w->us, w->eq, w->or_, w->and_, w->ones,
           bits, bits ? (uint32_t)((uint64_t)w->ones * 1000000 / bits) : 0, w->w[0], w->w[1],
           w->w[2], w->w[3]);
}

static uint32_t entry_ctrl, entry_status;

static void mode_enter(const char *mode) {
    entry_ctrl = RD(DF_RNG_CTRL_OFF);
    entry_status = RD(DF_RNG_STATUS_OFF);
    show(mode);
}

// CTRL <- 0, drain, STATUS and CTRL back to their entry values.
static void mode_exit(const char *mode) {
    set_ctrl(0);
    unsigned n = drain();
    PUT32(B + DF_RNG_STATUS_OFF, entry_status & DF_RNG_STATUS_WARM_CNT_MASK);
    set_ctrl(entry_ctrl);
    t_note("%s exit: drained %d; wrote STATUS <- %x, CTRL <- %x", mode, n,
           entry_status & DF_RNG_STATUS_WARM_CNT_MASK, entry_ctrl);
    show("exit:");
}

#define DIVSH       __builtin_ctz(DF_RNG_CTRL_JCLK_BYP_DIV_CNT)
#define EN          DF_RNG_CTRL_RBGEN

static const uint32_t divs[] = { 0, 1, 3, 7, 15, 255 };   // from R6.jclk_bypass
#define NDIV        (sizeof divs / sizeof divs[0])

// ------------------------------------------------------------ rbg2x_increase (R8)
// x-rbg2x.c's bracket method: NBRK brackets of three status-checked 1 s windows
// at CTRL 0x1, 0x3, 0x1 (real) interleaved with NBRK sham brackets at 0x1, 0x1,
// 0x1.  Each window: CTRL written and read back, FIFO drained, first word
// waited for (5 s bound), then words counted over WIN_US as rate_trial does.
// PASS: every read-back equals the value written, every window delivers at
// least one word, and in every real bracket the middle rate exceeds both
// outer rates.  Control: the largest sham ratio (middle / mean of outer) is
// below the smallest real ratio.  No numeric tolerance (R8 escalation 1).
#define NBRK        10          // from the check: 10 real and 10 sham brackets

typedef struct {
    uint32_t ctrl[3], rb[3], n[3], r[3], ppm;
    int first_us[3];
} brk_t;

static int rbg2x_increase;
void fields_rbg2x_increase(int on) { rbg2x_increase = on; }

static void brk_window(brk_t *b, int w, uint32_t ctrl) {
    b->ctrl[w] = ctrl;
    set_ctrl(ctrl);
    b->rb[w] = RD(DF_RNG_CTRL_OFF);
    drain();
    b->first_us[w] = T_WAIT_US(NCNT() != 0, FIRST_US);
    uint32_t n = 0, polls = 0, dt = 0;
    if(b->first_us[w] >= 0) {
        (void)RD(DF_RNG_DATA_OFF);
        uint32_t t0 = timer_get_usec();
        while(1) {
            uint32_t c = NCNT();
            for(uint32_t k = 0; k < c; k++)
                (void)RD(DF_RNG_DATA_OFF);
            n += c;
            if((++polls & 15) == 0 && (dt = t_since(t0)) >= WIN_US)
                break;
        }
    }
    b->n[w] = n;
    b->r[w] = n ? (uint32_t)((uint64_t)n * 1000000 / dt) : 0;
}

static void print_brk(const char *kind, int i, const brk_t *b) {
    printk("BRACKET %s %d: CTRL %x/%x/%x readback %x/%x/%x words %d/%d/%d words/s %d %d %d "
           "first_us %d %d %d ratio %d ppm\n", kind, i, b->ctrl[0], b->ctrl[1], b->ctrl[2],
           b->rb[0], b->rb[1], b->rb[2], b->n[0], b->n[1], b->n[2], b->r[0], b->r[1], b->r[2],
           b->first_us[0], b->first_us[1], b->first_us[2], b->ppm);
}

static void rbg2x_brackets(void) {
    static brk_t real[NBRK], sham[NBRK];
    static const uint32_t rc[3] = { EN, EN | DF_RNG_CTRL_RBG2X, EN };
    for(int i = 0; i < NBRK; i++) {
        for(int w = 0; w < 3; w++)
            brk_window(&real[i], w, rc[w]);
        for(int w = 0; w < 3; w++)
            brk_window(&sham[i], w, EN);
    }
    int ok = 1;
    uint32_t real_lo = 0xFFFFFFFFu, real_hi = 0, sham_lo = 0xFFFFFFFFu, sham_hi = 0;
    for(int k = 0; k < 2; k++)
        for(int i = 0; i < NBRK; i++) {
            brk_t *b = k ? &sham[i] : &real[i];
            uint32_t off2 = b->r[0] + b->r[2];
            b->ppm = off2 ? (uint32_t)((uint64_t)b->r[1] * 2000000 / off2) : 0;
            for(int w = 0; w < 3; w++)
                ok &= b->rb[w] == b->ctrl[w] && b->n[w] >= 1;
            if(!k) {
                ok &= b->r[1] > b->r[0] && b->r[1] > b->r[2];
                if(b->ppm < real_lo) real_lo = b->ppm;
                if(b->ppm > real_hi) real_hi = b->ppm;
            } else {
                if(b->ppm < sham_lo) sham_lo = b->ppm;
                if(b->ppm > sham_hi) sham_hi = b->ppm;
            }
            print_brk(k ? "sham" : "real", i, b);
        }
    int ctl = sham_hi < real_lo;
    t_note("rbg2x_increase: real ratio %d..%d ppm, sham ratio %d..%d ppm; control (max sham < "
           "min real) %s", real_lo, real_hi, sham_lo, sham_hi, ctl ? "ok" : "FAILED");
    printk("CHECK rbg2x_increase %s\n", ok ? "PASS" : "FAIL");
    t_check("R8.rbg2x_increase", ok, "every real on-rate above both offs, read-backs and "
            "words ok: %d", ok);
    t_check("R8.rbg2x_increase_control", ctl, "max sham %d ppm < min real %d ppm", sham_hi,
            real_lo);
}

void fields_ctrl(void) {
    mode_enter("ctrl entry:");

    // ------------------------------------------------------------ rbgen
    set_ctrl(0);
    unsigned dr = drain();
    uint32_t st0 = RD(DF_RNG_STATUS_OFF);
    set_ctrl(EN);
    int grow_us = T_WAIT_US(NCNT() != 0, FIRST_US);
    uint32_t st1 = RD(DF_RNG_STATUS_OFF);
    set_ctrl(0);
    unsigned dr2 = drain();
    uint32_t st2 = RD(DF_RNG_STATUS_OFF), maxc = 0, nrd = 0;
    uint32_t t0 = timer_get_usec();
    while(t_since(t0) < QUIET_US) {
        uint32_t c = NCNT();
        if(c > maxc) maxc = c;
        nrd++;
    }
    uint32_t st3 = RD(DF_RNG_STATUS_OFF);
    t_note("rbgen: CTRL <- 0, drained %d, STATUS %x; CTRL <- 1: first nonzero count after %d "
           "us, STATUS %x", dr, st0, grow_us, st1);
    t_note("rbgen: CTRL <- 0, drained %d, STATUS %x; %d STATUS reads over 2 s, max count %d, "
           "STATUS at end %x", dr2, st2, nrd, maxc, st3);
    int grew = CNT(st0) == 0 && grow_us >= 0;
    t_fact("rng.ctrl.rbgen.mask", "R6.rbgen", grew && CNT(st2) == 0 && maxc == 0, grew,
           "grow%dus_quietmax%d", grow_us, maxc);

    // ------------------------------------------------------------ rbg2x
    if(rbg2x_increase) {
        rbg2x_brackets();
    } else {
        static rate_t rx[3];
        static const uint32_t rxc[3] = { EN, EN | DF_RNG_CTRL_RBG2X, EN };
        measure_rates(rx, rxc, 3);
        rate_t *r1a = &rx[0], *r3 = &rx[1], *r1b = &rx[2];
        print_rate("rbg2x CTRL=1 first", r1a);
        print_rate("rbg2x CTRL=3", r3);
        print_rate("rbg2x CTRL=1 second", r1b);
        uint32_t m1 = r1a->sum / RTRIALS, m3 = r3->sum / RTRIALS;
        uint32_t ratio_milli = m1 ? (uint32_t)((uint64_t)m3 * 1000 / m1) : 0;
        // 2 lies between min(0x3)/max(0x1) and max(0x3)/min(0x1)
        int two_in = r3->min <= 2 * r1a->max && r3->max >= 2 * r1a->min;
        t_note("rbg2x: mean 0x3 %d / mean 0x1 %d = %d/1000; range ratio %d..%d /1000", m3, m1,
               ratio_milli, r1a->max ? (uint32_t)((uint64_t)r3->min * 1000 / r1a->max) : 0,
               r1a->min ? (uint32_t)((uint64_t)r3->max * 1000 / r1a->min) : 0);
        t_fact("rng.ctrl.rbg2x.effect", "R6.rbg2x", two_in, overlap(r1a, r1b),
               "ratio%dmilli", ratio_milli);
    }

    // ------------------------------------------------------------ jclk bypass
    static rate_t jr[2 * NDIV + 2];
    static uint32_t jc[2 * NDIV + 2];
    for(unsigned i = 0; i < NDIV; i++) {
        jc[i] = EN | DF_RNG_CTRL_JCLK_BYP_SEL | DF_RNG_CTRL_JCLK_BYP_SRC | (divs[i] << DIVSH);
        jc[NDIV + i] = EN | DF_RNG_CTRL_JCLK_BYP_SEL | (divs[i] << DIVSH);
    }
    jc[2 * NDIV] = EN;
    jc[2 * NDIV + 1] = EN | (255u << DIVSH);
    measure_rates(jr, jc, 2 * NDIV + 2);
    rate_t *rs_sel1src1 = jr, *rs_sel1src0 = jr + NDIV, *rs_sel0 = jr + 2 * NDIV;
    int sel_differs = 0, src0_differs = 0, src1_differs = 0;
    for(unsigned i = 0; i < NDIV; i++) {
        printk("jclk SEL=1 SRC=1 DIV=%d: ", divs[i]);
        print_rate("", &rs_sel1src1[i]);
        sel_differs |= !overlap(&rs_sel1src1[i], &rs_sel0[0]) &&
                       !overlap(&rs_sel1src1[i], &rs_sel0[1]);
        src1_differs |= i && !overlap(&rs_sel1src1[i], &rs_sel1src1[0]);
    }
    for(unsigned i = 0; i < NDIV; i++) {
        printk("jclk SEL=1 SRC=0 DIV=%d: ", divs[i]);
        print_rate("", &rs_sel1src0[i]);
        sel_differs |= !overlap(&rs_sel1src0[i], &rs_sel0[0]) &&
                       !overlap(&rs_sel1src0[i], &rs_sel0[1]);
        src0_differs |= i && !overlap(&rs_sel1src0[i], &rs_sel1src0[0]);
    }
    print_rate("jclk SEL=0 DIV=0", &rs_sel0[0]);
    print_rate("jclk SEL=0 DIV=255", &rs_sel0[1]);
    int ctl = overlap(&rs_sel0[0], &rs_sel0[1]);
    // products rate*2*(n+1) at SEL=1 SRC=1: every pair of ranges overlaps
    int prod_ok = 1;
    for(unsigned i = 0; i < NDIV; i++) {
        uint32_t k = 2 * (divs[i] + 1);
        printk("jclk SEL=1 SRC=1 DIV=%d product rate*2(n+1) %d..%d\n", divs[i],
               rs_sel1src1[i].min * k, rs_sel1src1[i].max * k);
        for(unsigned j = 0; j < NDIV; j++) {
            uint32_t kj = 2 * (divs[j] + 1);
            if(rs_sel1src1[i].min * k > rs_sel1src1[j].max * kj ||
               rs_sel1src1[j].min * kj > rs_sel1src1[i].max * k)
                prod_ok = 0;
        }
    }
    t_note("jclk: sel_differs %d src1_differs %d src0_differs %d products_overlap %d "
           "SEL=0 control overlap %d", sel_differs, src1_differs, src0_differs, prod_ok, ctl);
    t_fact("rng.ctrl.jclk_byp_sel.effect", "R6.jclk_bypass", sel_differs, ctl, "%s",
           sel_differs ? "differs" : "same");
    t_fact("rng.ctrl.jclk_byp_src.effect", "R6.jclk_bypass", !src0_differs && src1_differs,
           ctl, "src0%d_src1%d", src0_differs, src1_differs);
    t_fact("rng.ctrl.jclk_byp_div_cnt.effect", "R6.jclk_bypass", prod_ok, ctl, "%s",
           prod_ok ? "products_overlap" : "products_differ");

    // ------------------------------------------------------------ comblk osc dis
    static const struct { const char *name; uint32_t bits; } cb[] = {
        { "neither-before", 0 },
        { "comblk1", DF_RNG_CTRL_COMBLK1_OSC_DIS },
        { "comblk2", DF_RNG_CTRL_COMBLK2_OSC_DIS },
        { "both", DF_RNG_CTRL_COMBLK1_OSC_DIS | DF_RNG_CTRL_COMBLK2_OSC_DIS },
        { "neither-after", 0 },
    };
    static rate_t cr[5];
    static wstat_t cw[5];
    static uint32_t cc[5];
    for(int i = 0; i < 5; i++)
        cc[i] = EN | cb[i].bits;
    measure_rates(cr, cc, 5);
    for(int i = 0; i < 5; i++) {
        set_ctrl(cc[i]);
        drain();
        collect_words(&cw[i]);
    }
    for(int i = 0; i < 5; i++) {
        printk("comblk %s: ", cb[i].name);
        print_rate("", &cr[i]);
        print_words(cb[i].name, &cw[i]);
    }
    int ctl_cb = overlap(&cr[0], &cr[4]) && (cw[0].eq == 0) == (cw[4].eq == 0);
    int both_rate = !overlap(&cr[3], &cr[0]) && !overlap(&cr[3], &cr[4]);
    int both_eq = cw[3].eq > 0 && cw[0].eq == 0 && cw[4].eq == 0;
    t_fact("rng.ctrl.comblk_osc_dis.effect", "R6.comblk_osc_dis", both_rate || both_eq, ctl_cb,
           "rate%s_eq%d", both_rate ? "differs" : "same", cw[3].eq);

    mode_exit("ctrl");
}

static const uint32_t warm_vals[] = { 0x0, 0x1000, 0x10000, 0x40000, 0x1000 };  // from R6
#define NWARM       (sizeof warm_vals / sizeof warm_vals[0])

void fields_status(void) {
    mode_enter("status entry:");

    // ------------------------------------------------------------ status_count
    set_ctrl(0);
    unsigned dr = drain();
    uint32_t st0 = RD(DF_RNG_STATUS_OFF);
    set_ctrl(EN);
    int first = T_WAIT_US(NCNT() != 0, FIRST_US);
    uint32_t maxc = 0, minc = 0xFF, ns = 0, t0 = timer_get_usec();
    while(first >= 0 && t_since(t0) < GROW_US) {
        uint32_t c = NCNT();
        if(c > maxc) maxc = c;
        if(c < minc) minc = c;
        ns++;
    }
    set_ctrl(0);
    static uint32_t dec[260];
    uint32_t c0 = NCNT(), nd = 0;
    dec[0] = c0;
    while(nd < 256 && dec[nd]) {
        (void)RD(DF_RNG_DATA_OFF);
        nd++;
        dec[nd] = NCNT();
    }
    t_note("status_count: drained %d, STATUS before enable %x; first nonzero count after %d us; "
           "%d samples over 200 ms with no reads: count min %d max %d", dr, st0, first, ns,
           minc, maxc);
    int steps_ok = c0 > 0;
    for(uint32_t i = 0; i < nd; i++) {
        printk("status_count: RBGEN clear, DATA read %d: count %d -> %d\n", i + 1, dec[i],
               dec[i + 1]);
        steps_ok &= dec[i + 1] == dec[i] - 1;
    }
    steps_ok &= dec[nd] == 0;
    int grow_ok = CNT(st0) == 0 && first >= 0 && maxc > 0 && maxc <= 255;
    t_fact("rng.status.rnd_val.mask", "R6.status_count", grow_ok && steps_ok, 1,
           "max%d_steps%d", maxc, nd);

    // ------------------------------------------------------------ data_bits
    static wstat_t w;
    set_ctrl(EN);
    collect_words(&w);
    set_ctrl(0);
    drain();
    print_words("data_bits", &w);
    t_fact("rng.data.rng_num.mask", "R6.data_bits",
           w.n == NWORDS && w.or_ == 0xFFFFFFFFu && w.and_ == 0, 1, "OR%x_AND%x_n%d", w.or_,
           w.and_, w.n);

    // ------------------------------------------------------------ warm_cnt
    static int lat[NWARM][WTRIALS];
    static uint32_t stw[NWARM][WTRIALS], sta[NWARM][WTRIALS];
    // WTRIALS rounds of the five values in order (as the rates: drift reaches
    // every value alike); in each round the second 0x1000 follows 0x40000.
    for(int t = 0; t < WTRIALS; t++)
        for(unsigned v = 0; v < NWARM; v++) {
            set_ctrl(0);
            drain();
            PUT32(B + DF_RNG_STATUS_OFF, warm_vals[v]);
            stw[v][t] = RD(DF_RNG_STATUS_OFF);
            set_ctrl(EN);
            lat[v][t] = T_WAIT_US(NCNT() != 0, FIRST_US);
            sta[v][t] = RD(DF_RNG_STATUS_OFF);
        }
    set_ctrl(0);
    drain();
    for(unsigned v = 0; v < NWARM; v++)
        for(int t = 0; t < WTRIALS; t++)
            printk("warm_cnt: set %d STATUS <- %x (readback %x), CTRL <- 1: first word after "
                   "%d us, STATUS then %x\n", v, warm_vals[v], stw[v][t], lat[v][t], sta[v][t]);
    // set 1 = first 0x1000, set 3 = 0x40000, set 4 = second 0x1000
    int lo1 = 0x7FFFFFFF, hi1 = -1, lo4 = 0x7FFFFFFF, hi4 = -1, lo3 = 0x7FFFFFFF, hi3 = -1;
    int timeouts = 0;
    for(int t = 0; t < WTRIALS; t++) {
        for(unsigned v = 0; v < NWARM; v++) timeouts += lat[v][t] < 0;
        if(lat[1][t] < lo1) lo1 = lat[1][t];
        if(lat[1][t] > hi1) hi1 = lat[1][t];
        if(lat[3][t] < lo3) lo3 = lat[3][t];
        if(lat[3][t] > hi3) hi3 = lat[3][t];
        if(lat[4][t] < lo4) lo4 = lat[4][t];
        if(lat[4][t] > hi4) hi4 = lat[4][t];
    }
    // Drift control: the two 0x1000 sets agree within the known re-enable jitter
    // (exact range overlap of 3 trials failed on 0.3 ms in R15-20261206-165352).
    int ctl = lo1 <= hi4 + WARM_TOL_US && lo4 <= hi1 + WARM_TOL_US && lo1 >= 0 && lo4 >= 0;
    t_note("warm_cnt: 0x1000 first set %d..%d us, 0x40000 %d..%d us, 0x1000 second set "
           "%d..%d us; %d timeouts", lo1, hi1, lo3, hi3, lo4, hi4, timeouts);
    t_fact("rng.warmup.purpose", "R6.warm_cnt", lo3 > hi1 && lo3 >= 0, ctl,
           "w40000_%d..%dus_w1000_%d..%dus", lo3, hi3, lo1, hi1);

    mode_exit("status");
}

// ================================================================ mode irq (R7)
//
// The RNG's interrupt observed polled in the ARM interrupt controller: GPU IRQ
// rng.irq.gpu_number enabled and disabled only through host-intc.h (one bit of
// enable 2 / disable 2, write-logged); CPSR.I stays set, so nothing vectors.
//
//   irq_line / pending_read  phases A (IRQ enabled, FF_THRES 1, RBGEN clear, FIFO
//       drained), B (as A after RBGEN set until the count is nonzero, then
//       cleared) and C (as B, IRQ disabled), NPOLL polls each.  A poll reads
//       STATUS, enable 2, raw pending 2 and basic, host_intc_read_pending, then
//       raw pending 2 and basic again.
//   threshold  for each FF_THRES value, TTRIALS trials from RBGEN clear and the
//       FIFO drained: STATUS / pending 2 / STATUS polled with RBGEN set until
//       the count has not changed for 1 s (bound THR_US).  The count of a poll
//       is the one read after the pending read (a word can arrive during a
//       poll, so the read before it may be one lower).  Every change of
//       (count, bit 29) is logged with its time.  Then RBGEN cleared and the
//       FIFO read one word at a time, count and bit 29 after each (notes only).
//   int_mask   FIFO filled, RBGEN cleared, FF_THRES 1: INT_MASK <- 1, 0, 0x10000,
//       0, each read back with bit 29 polled after it.
// Exit: FF_THRES and INT_MASK to entry, CTRL/STATUS to entry (mode_exit), the
// IRQ's enable bit to its entry state.  Results buffered, printed after.
#include "host-intc.h"

#define IRQN        DF_RNG_IRQ_GPU_NUM
#define IRQB        (1u << DF_RNG_IRQ_BANK_BIT)
#define BASIC2      (1u << HF_BCM_INTC_BASIC_PENDING2_BIT)
#define NPOLL       5           // from R7.irq_line: 5 polls per phase
#define TTRIALS     3           // our choice: trials per FF_THRES value
#define STABLE_US   1000000     // from R7.threshold: 'never' = 1 s after the count stops
#define THR_US      5000000     // our choice: bound on one threshold trial
#define NEV         24          // our choice: logged (count, bit) changes per trial
#define MASK_POLLS  5           // our choice: pending reads after each INT_MASK write
#define VC_INT_ENABLE 0x10000   // vc-rnghw-h L32-38 (rng.int_mask.int_off.mask evidence)

static uint32_t P2(void) { return host_intc_rd(HF_BCM_INTC_PENDING2); }
static uint32_t PB(void) { return host_intc_rd(HF_BCM_INTC_BASIC_PENDING); }

typedef struct {
    uint32_t st, en2, r2a, rba, r2b, rbb;
    host_intc_pending_t p;
} poll_t;

static poll_t ph[3][NPOLL];

static void poll_phase(poll_t *q) {
    for(int i = 0; i < NPOLL; i++) {
        q[i].st = RD(DF_RNG_STATUS_OFF);
        q[i].en2 = host_intc_rd(HF_BCM_INTC_ENABLE2);
        q[i].r2a = P2();
        q[i].rba = PB();
        host_intc_read_pending(&q[i].p);
        q[i].r2b = P2();
        q[i].rbb = PB();
    }
}

static const uint32_t thr_vals[] = { 0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x8, 0x10 };  // R7.threshold
#define NTHR        (sizeof thr_vals / sizeof thr_vals[0])

typedef struct { uint32_t us; uint8_t cnt, bit; } ev_t;

typedef struct {
    uint32_t fb;                // FF_THRES read-back
    int pre_bit, pre_cnt;       // RBGEN clear, drained, after the FF_THRES write
    int first_cnt;              // count (post read) at first poll with bit 29 set; -1 never
    int first_pre;              // count read just before that pending read
    int maxc_clear;             // largest count seen with bit 29 clear; -1 none
    uint32_t first_us, maxc, end_us;
    int nev;
    ev_t ev[NEV];
    int nrd;                    // words read after RBGEN cleared
    uint8_t rd_cnt[8], rd_bit[8];
} thr_t;

static thr_t thr[NTHR][TTRIALS];

static void thr_trial(thr_t *r, uint32_t v) {
    set_ctrl(0);
    drain();
    PUT32(B + DF_RNG_FF_THRES_OFF, v);
    r->fb = RD(DF_RNG_FF_THRES_OFF);
    r->pre_cnt = NCNT();
    r->pre_bit = (P2() & IRQB) != 0;
    r->first_cnt = r->first_pre = r->maxc_clear = -1;
    r->first_us = 0;
    r->maxc = 0;
    r->nev = 0;
    int lc = -1, lb = -1;
    uint32_t t0 = timer_get_usec(), tchg = t0;
    set_ctrl(EN);
    while(1) {
        uint32_t c0 = NCNT();
        int bit = (P2() & IRQB) != 0;
        uint32_t c = NCNT();
        uint32_t now = timer_get_usec();
        if(bit && r->first_cnt < 0) {
            r->first_cnt = c;
            r->first_pre = c0;
            r->first_us = now - t0;
        }
        if((int)c != lc || bit != lb) {
            if(r->nev < NEV) {
                r->ev[r->nev].us = now - t0;
                r->ev[r->nev].cnt = c;
                r->ev[r->nev].bit = bit;
            }
            r->nev++;
            if((int)c != lc) tchg = now;
            lc = c;
            lb = bit;
        }
        if(c > r->maxc) r->maxc = c;
        if(!bit && (int)c > r->maxc_clear) r->maxc_clear = c;
        if(now - tchg >= STABLE_US || now - t0 >= THR_US) {
            r->end_us = now - t0;
            break;
        }
    }
    set_ctrl(0);
    r->nrd = 0;
    while(NCNT() && r->nrd < 8) {
        (void)RD(DF_RNG_DATA_OFF);
        r->rd_cnt[r->nrd] = NCNT();
        r->rd_bit[r->nrd] = (P2() & IRQB) != 0;
        r->nrd++;
    }
}

typedef struct { uint32_t w, rb, p2[MASK_POLLS], st; } mw_t;

static void mask_write(mw_t *m, uint32_t v) {
    PUT32(B + DF_RNG_INT_MASK_OFF, v);
    m->w = v;
    m->rb = RD(DF_RNG_INT_MASK_OFF);
    for(int i = 0; i < MASK_POLLS; i++)
        m->p2[i] = P2();
    m->st = RD(DF_RNG_STATUS_OFF);
}

static int all_bit(const mw_t *m, int want) {
    for(int i = 0; i < MASK_POLLS; i++)
        if(((m->p2[i] & IRQB) != 0) != want) return 0;
    return 1;
}

void fields_irq(void) {
    mode_enter("irq entry:");
    uint32_t e_thr = RD(DF_RNG_FF_THRES_OFF), e_im = RD(DF_RNG_INT_MASK_OFF);
    int e_en = host_intc_gpu_enabled(IRQN);
    uint32_t cpsr;
    asm volatile("mrs %0, cpsr" : "=r"(cpsr));
    t_note("irq entry: FF_THRES %x INT_MASK %x; GPU IRQ %d enabled %d; enable2 %x pending2 %x "
           "basic %x; CPSR %x (I=%d)", e_thr, e_im, IRQN, e_en,
           host_intc_rd(HF_BCM_INTC_ENABLE2), P2(), PB(), cpsr, (cpsr >> 7) & 1);
    if(!(cpsr & (1u << 7))) {   // ARM ARM: CPSR bit 7 = I (bcm.intc.polled_safe)
        t_check(TID("R7.precondition"), 0, "CPSR.I clear: refusing to enable an IRQ");
        return;
    }
    host_intc_write_log_clear();

    // ------------------------------------------------------------ phases A, B, C
    PUT32(B + DF_RNG_INT_MASK_OFF, 0);
    PUT32(B + DF_RNG_FF_THRES_OFF, 1);
    set_ctrl(0);
    unsigned dr = drain();
    host_intc_gpu_enable(IRQN);
    poll_phase(ph[0]);
    set_ctrl(EN);
    int first = T_WAIT_US(NCNT() != 0, FIRST_US);
    set_ctrl(0);
    poll_phase(ph[1]);
    host_intc_gpu_disable(IRQN);
    poll_phase(ph[2]);
    t_note("phases: drained %d before A; FF_THRES %x INT_MASK %x; B: first word %d us after "
           "RBGEN set", dr, RD(DF_RNG_FF_THRES_OFF), RD(DF_RNG_INT_MASK_OFF), first);

    static const char pn[3] = { 'A', 'B', 'C' };
    int line_pos = 1, line_ctl = 1, rd_pos = 1, rd_raw = 1;
    uint32_t other = ph[0][0].r2a & ~IRQB;
    for(int k = 0; k < 3; k++)
        for(int i = 0; i < NPOLL; i++) {
            poll_t *q = &ph[k][i];
            int want = k == 1;
            uint32_t cnt = CNT(q->st);
            printk("POLL %c%d STATUS=%x count=%d enable2=%x raw p2=%x basic=%x | read_pending "
                   "basic=%x p1=%x p2=%x | raw p2=%x basic=%x\n", pn[k], i, q->st, cnt, q->en2,
                   q->r2a, q->rba, q->p.basic, q->p.pend1, q->p.pend2, q->r2b, q->rbb);
            // irq_line
            int b29 = (q->r2a & IRQB) != 0, b9 = (q->rba & BASIC2) != 0;
            line_pos &= b29 == want && b9 == want && (q->r2a & ~IRQB) == other;
            line_ctl &= (k == 0 ? cnt == 0 : cnt != 0)
                     && ((q->en2 & IRQB) != 0) == (k != 2);
            rd_raw &= b29 == want && b9 == want;
            // pending_read
            int ok = q->r2a == q->r2b && q->rba == q->rbb && q->p.pend2 == q->r2a
                  && q->p.basic == q->rba;
            if(k == 1)
                ok &= (q->p.pend2 & IRQB) && !(q->p.pend2 & BASIC2) && (q->p.basic & BASIC2)
                   && !(q->p.basic & IRQB);
            if(k == 0)
                ok &= !(q->p.pend2 & IRQB) && (q->en2 & IRQB);
            rd_pos &= ok;
        }
    uint32_t bp2 = ph[1][0].p.pend2, bb = ph[1][0].p.basic;
    t_fact("rng.irq.bank", "R7.irq_line", line_pos, line_ctl, "pending%d", DF_RNG_IRQ_BANK);
    t_fact("rng.irq.bit", "R7.irq_line", line_pos, line_ctl, "bit%d", DF_RNG_IRQ_BANK_BIT);
    t_fact("rng.irq.gpu_number", "R7.irq_line", line_pos, line_ctl, "%d", IRQN);
    t_fact("bcm.intc.basic_pending.bank2_bit", "R7.irq_line", line_pos, line_ctl, "B%x_A%x_C%x",
           ph[1][0].rba, ph[0][0].rba, ph[2][0].rba);
    t_fact("bcm.intc.pending.masked_by_enable", "R7.irq_line", line_pos, line_ctl,
           "B%x_C%x", ph[1][0].r2a, ph[2][0].r2a);
    t_fact("bcm.intc.pending2", "R7.pending_read", rd_pos, rd_raw, "%x", bp2);
    t_fact("bcm.intc.basic_pending", "R7.pending_read", rd_pos, rd_raw, "%x", bb);

    // ------------------------------------------------------------ threshold
    host_intc_gpu_enable(IRQN);
    for(int t = 0; t < TTRIALS; t++)
        for(unsigned v = 0; v < NTHR; v++)
            thr_trial(&thr[v][t], thr_vals[v]);
    int trig = 1, ctl_thr = 1;
    for(unsigned v = 0; v < NTHR; v++)
        for(int t = 0; t < TTRIALS; t++) {
            thr_t *r = &thr[v][t];
            printk("THR FF_THRES=%x (rb %x) trial %d: before enable count %d bit29 %d; first "
                   "bit29 at count %d (pre-read %d) %d us; max count %d, max with bit29 clear "
                   "%d; stopped %d us\n", thr_vals[v], r->fb, t, r->pre_cnt, r->pre_bit,
                   r->first_cnt, r->first_pre, r->first_us, r->maxc, r->maxc_clear, r->end_us);
            for(int e = 0; e < r->nev && e < NEV; e++)
                printk("  ev %d us count %d bit29 %d\n", r->ev[e].us, r->ev[e].cnt,
                       r->ev[e].bit);
            if(r->nev > NEV)
                printk("  (%d changes, first %d shown)\n", r->nev, NEV);
            for(int i = 0; i < r->nrd; i++)
                printk("  RBGEN clear, DATA read %d: count %d bit29 %d\n", i + 1, r->rd_cnt[i],
                       r->rd_bit[i]);
            if(thr_vals[v] >= 1 && thr_vals[v] <= 4) {
                trig &= r->first_cnt == (int)thr_vals[v];
                // control: the count reached the value, so 'never' or a later count
                // is a result, not a generator that stopped early
                ctl_thr &= r->maxc >= thr_vals[v];
            }
        }
    char fc[4][TTRIALS];
    for(int v = 1; v <= 4; v++)
        for(int t = 0; t < TTRIALS; t++) {
            int c = thr[v][t].first_cnt;
            fc[v - 1][t] = c < 0 ? 'n' : '0' + c;
        }
    t_fact("rng.irq.trigger", "R7.threshold", trig, ctl_thr,
           "t1:%c%c%c_t2:%c%c%c_t3:%c%c%c_t4:%c%c%c", fc[0][0], fc[0][1], fc[0][2], fc[1][0],
           fc[1][1], fc[1][2], fc[2][0], fc[2][1], fc[2][2], fc[3][0], fc[3][1], fc[3][2]);
    t_fact("rng.ff_thres.unit", "R7.threshold", trig, ctl_thr, "%s",
           trig ? "words" : "not_words");

    // ------------------------------------------------------------ int_mask
    static mw_t mw[4];
    PUT32(B + DF_RNG_FF_THRES_OFF, 1);
    set_ctrl(0);
    drain();
    set_ctrl(EN);
    uint32_t t0 = timer_get_usec(), tchg = t0, lc = 0;
    while(t_since(t0) < THR_US) {      // fill: count unchanged for 1 s
        uint32_t c = NCNT();
        if(c != lc) { lc = c; tchg = timer_get_usec(); }
        if(t_since(tchg) >= STABLE_US) break;
    }
    set_ctrl(0);
    uint32_t st_full = RD(DF_RNG_STATUS_OFF), p2_full = P2();
    mask_write(&mw[0], DF_RNG_INT_MASK_INT_OFF);
    mask_write(&mw[1], 0);
    mask_write(&mw[2], VC_INT_ENABLE);
    mask_write(&mw[3], 0);
    t_note("int_mask: FIFO filled (STATUS %x), RBGEN cleared, FF_THRES %x; pending2 %x",
           st_full, RD(DF_RNG_FF_THRES_OFF), p2_full);
    for(int i = 0; i < 4; i++)
        t_note("int_mask: INT_MASK <- %x readback %x; pending2 %x %x %x %x %x; STATUS %x",
               mw[i].w, mw[i].rb, mw[i].p2[0], mw[i].p2[1], mw[i].p2[2], mw[i].p2[3],
               mw[i].p2[4], mw[i].st);
    int m_pos = all_bit(&mw[0], 0) && all_bit(&mw[1], 1);
    int m_ctl = all_bit(&mw[1], 1) && all_bit(&mw[3], 1) && (p2_full & IRQB);
    int vc_masks = all_bit(&mw[2], 0), vc_none = all_bit(&mw[2], 1);
    t_note("int_mask: INT_MASK <- 0x10000: bit29 %s", vc_masks ? "cleared (masks)" :
           vc_none ? "stays set (no effect)" : "mixed");
    t_fact("rng.int_mask.int_off.mask", "R7.int_mask", m_pos, m_ctl, "b0%s_b16%s",
           all_bit(&mw[0], 0) ? "masks" : "nomask", vc_masks ? "masks" : vc_none ? "none" : "mixed");
    t_fact("rng.int_mask.int_off.polarity", "R7.int_mask", m_pos, m_ctl, "%s",
           m_pos ? "1_masks" : "not_1_masks");

    // ------------------------------------------------------------ exit
    PUT32(B + DF_RNG_INT_MASK_OFF, e_im);
    PUT32(B + DF_RNG_FF_THRES_OFF, e_thr);
    mode_exit("irq");
    uint32_t p2x = P2();
    if(host_intc_gpu_enabled(IRQN) != e_en)
        e_en ? host_intc_gpu_enable(IRQN) : host_intc_gpu_disable(IRQN);
    unsigned wn, wt;
    const host_intc_write_t *w = host_intc_write_log(&wn, &wt);
    for(unsigned i = 0; i < wn; i++)
        t_note("intc write %d: intc+%x <- %x", i, w[i].off, w[i].val);
    t_note("irq exit: FF_THRES %x INT_MASK %x (entry %x %x); pending2 after mode_exit %x; GPU "
           "IRQ %d enabled %d (entry %d); enable2 %x; %d intc writes", RD(DF_RNG_FF_THRES_OFF),
           RD(DF_RNG_INT_MASK_OFF), e_thr, e_im, p2x, IRQN, host_intc_gpu_enabled(IRQN), e_en,
           host_intc_rd(HF_BCM_INTC_ENABLE2), wt);
}
