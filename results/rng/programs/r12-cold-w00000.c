// R12: cold start-up latency at warm 0x0 (timing mode startup-cold,
// code/tests/startup-cold.inc).  First hardware run after each logged full
// power cycle; receipts R12 1..20 (code/tools/cold-receipt.py).
// Run: hwctl run code/tests/r12-cold-w00000.bin --tag R12
#define COLD_RUNG     "R12"
#define COLD_WARM     0x0u
#define COLD_WARM_STR "0x0"
#include "startup-cold.inc"
