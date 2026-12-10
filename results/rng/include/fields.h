#ifndef __FIELDS_H__
#define __FIELDS_H__
// Field tests of the RNG block, one function per named mode.  Each rung
// program (r5-masks, ...) calls one mode between t_begin and t_end; the
// all-fields program calls them in turn.

// mode "masks" (R5): start value of every offset +0x00..+0x1C, then for each
// offset writes of 0, all ones and each single bit, read back, restore.
void fields_masks(void);

// mode "ctrl" (R6): before/after effects of CTRL fields: RBGEN on/off,
// RBG2X rate ratio, JCLK_BYP_SEL/SRC/DIV_CNT rates, COMBLK1/2_OSC_DIS rate
// and word statistics.  Restores CTRL and STATUS to their entry values.
void fields_ctrl(void);

// R8: with on set, fields_ctrl runs the rbg2x_increase brackets (10 real
// CTRL 0x1/0x3/0x1 and 10 sham 0x1/0x1/0x1 brackets of 1 s windows, test ids
// R8.rbg2x_increase and R8.rbg2x_increase_control, line
// "CHECK rbg2x_increase PASS|FAIL") instead of R6.rbg2x's exact-ratio fact.
void fields_rbg2x_increase(int on);

// mode "status" (R6): RND_VAL count growth and decrement per DATA read,
// DATA bit coverage over 4096 words, warm-up value vs time to first word.
// Restores CTRL and STATUS to their entry values.
void fields_status(void);

// mode "irq" (R7): the RNG interrupt in the ARM controller, polled (GPU IRQ
// enabled only through host-intc.h): pending 2 / basic pending across
// inactive, asserting and disabled phases, host_intc_read_pending against raw
// reads, the count at which it asserts for 8 FF_THRES values, INT_MASK writes.
// Restores FF_THRES, INT_MASK, CTRL, STATUS and the IRQ enable.
void fields_irq(void);

// all modes in one program (R8): every later check and fact uses test id
// <test> (NULL: each mode's own id); fields_verdict(<fact>) is the last
// verdict reported for it (T_SUPPORTS, T_REFUTES, T_INCONCLUSIVE) or -1.
void fields_set_test(const char *test);
int fields_verdict(const char *fact_id);

#endif
