// R8: every field test in one program (fields modes masks, ctrl, status, irq,
// all in src/fields.c), then one line per claimed field:
//   FIELD <reg>.<field> PASS|FAIL <fact> <mode> verdict=<this run> expected=<R5-R7>
// Mode ctrl runs the rbg2x_increase brackets in place of R6's exact-doubling
// check (rng.ctrl.rbg2x.effect is not reported; R8 escalation 1): it prints
// "CHECK rbg2x_increase PASS|FAIL" and has no fact, so no FIELD line.
// PASS when this run's verdict for the fact equals the one the accepted R5,
// R6 and R7 logs gave (R5-20261205-030223, R6-20261205-031542,
// R7-20261205-032542).  An expected REFUTES is a hardware finding the
// datasheet states (the source's claim is wrong); it still has to recur.
// Run: hwctl run code/tests/r8-fields-all.bin --tag R8 --timeout 600
#include "host.h"
#include "dtest.h"
#include "fields.h"

#define S T_SUPPORTS
#define R T_REFUTES

static const struct {
    const char *field, *fact, *mode;
    int expect;
} fields[] = {
    // mode masks (R5)
    { "CTRL.access",             "rng.ctrl.access",                   "masks",  S },
    { "CTRL.reserved",           "rng.ctrl.reserved_mask",            "masks",  R },
    { "CTRL.RBG2X.mask",         "rng.ctrl.rbg2x.mask",               "masks",  S },
    { "CTRL.COMBLK1_OSC_DIS",    "rng.ctrl.comblk1_osc_dis.mask",     "masks",  S },
    { "CTRL.COMBLK2_OSC_DIS",    "rng.ctrl.comblk2_osc_dis.mask",     "masks",  S },
    { "CTRL.JCLK_BYP_DIV_CNT",   "rng.ctrl.jclk_byp_div_cnt.mask",    "masks",  S },
    { "CTRL.JCLK_BYP_SRC",       "rng.ctrl.jclk_byp_src.mask",        "masks",  S },
    { "CTRL.JCLK_BYP_SEL",       "rng.ctrl.jclk_byp_sel.mask",        "masks",  S },
    { "STATUS.access",           "rng.status.access",                 "masks",  S },
    { "STATUS.RND_VAL.access",   "rng.status.rnd_val.access",         "masks",  S },
    { "STATUS.WARM_CNT.mask",    "rng.status.warm_cnt.mask",          "masks",  S },
    { "STATUS.reserved",         "rng.status.reserved_mask",          "masks",  S },
    { "DATA.access",             "rng.data.access",                   "masks",  S },
    { "FF_THRES.THRESH.mask",    "rng.ff_thres.thresh.mask",          "masks",  S },
    { "INT_MASK.reserved",       "rng.int_mask.reserved_mask",        "masks",  S },
    // mode ctrl (R6)
    { "CTRL.RBGEN",              "rng.ctrl.rbgen.mask",               "ctrl",   S },
    { "CTRL.JCLK_BYP_SEL.effect", "rng.ctrl.jclk_byp_sel.effect",     "ctrl",   S },
    { "CTRL.JCLK_BYP_SRC.effect", "rng.ctrl.jclk_byp_src.effect",     "ctrl",   S },
    { "CTRL.JCLK_BYP_DIV_CNT.effect", "rng.ctrl.jclk_byp_div_cnt.effect", "ctrl", R },
    { "CTRL.COMBLK_OSC_DIS.effect", "rng.ctrl.comblk_osc_dis.effect", "ctrl",   R },
    // mode status (R6)
    { "STATUS.RND_VAL",          "rng.status.rnd_val.mask",           "status", S },
    { "DATA.RNG_NUM",            "rng.data.rng_num.mask",             "status", S },
    { "STATUS.WARM_CNT.effect",  "rng.warmup.purpose",                "status", R },
    // mode irq (R7)
    { "IRQ.bank",                "rng.irq.bank",                      "irq",    S },
    { "IRQ.bit",                 "rng.irq.bit",                       "irq",    S },
    { "IRQ.gpu_number",          "rng.irq.gpu_number",                "irq",    S },
    { "FF_THRES.THRESH.trigger", "rng.irq.trigger",                   "irq",    S },
    { "FF_THRES.THRESH.unit",    "rng.ff_thres.unit",                 "irq",    S },
    { "INT_MASK.INT_OFF",        "rng.int_mask.int_off.mask",         "irq",    S },
    { "INT_MASK.INT_OFF.polarity", "rng.int_mask.int_off.polarity",   "irq",    S },
};
#define NFIELDS     (sizeof fields / sizeof fields[0])

static const char *vname(int v) {
    return v == T_SUPPORTS ? "SUPPORTS" : v == T_REFUTES ? "REFUTES" :
           v == T_INCONCLUSIVE ? "INCONCLUSIVE" : "none";
}

void notmain(void) {
    t_begin("R8");
    fields_set_test("R8.masks");
    fields_masks();
    fields_set_test("R8.effects");
    fields_rbg2x_increase(1);
    fields_ctrl();
    fields_status();
    fields_irq();
    fields_set_test(0);

    unsigned pass = 0;
    for(unsigned i = 0; i < NFIELDS; i++) {
        int v = fields_verdict(fields[i].fact);
        int ok = v == fields[i].expect;
        pass += ok;
        printk("FIELD %s %s %s %s verdict=%s expected=%s\n", fields[i].field, ok ? "PASS" : "FAIL",
               fields[i].fact, fields[i].mode, vname(v), vname(fields[i].expect));
    }
    t_note("FIELD summary: %d of %d PASS", pass, NFIELDS);
    t_result("fields_pass", pass);
    t_result("fields_total", NFIELDS);
    t_end();
}
