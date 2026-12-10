// R13: cold start-up latency at warm 0x40000, the Linux default (timing mode
// startup-cold, code/tests/startup-cold.inc).  First hardware run after each
// logged full power cycle; receipts R13 1..3 (code/tools/cold-receipt.py).
// Run: hwctl run code/tests/r13-cold-w40000.bin --tag R13
#define COLD_RUNG     "R13"
#define COLD_WARM     0x40000u
#define COLD_WARM_STR "0x40000"
#include "startup-cold.inc"
