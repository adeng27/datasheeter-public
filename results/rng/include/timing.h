#ifndef __TIMING_H__
#define __TIMING_H__
// Timing tests of the RNG block, by named mode (ladder.toml, timing-fifo
// rungs).  Every timing program calls mode clocks first and last.
//   clocks  (src/timing.c)      firmware ARM/CORE rates and the cycle counter
//                                calibration, one CLK line.
//   fifo    (tests/r9-fifo.c)    FIFO depth, empty reads, disable/re-enable/
//                                STATUS writes on queued words (R9).
//   rate    (tests/r10-rate.c)   steady-state rate and inter-word interval
//                                histograms per rate setting, ARM-clock
//                                comparison (R10).
#include "rpi.h"

// mode clocks: enables the cycle counter (PMNC = E, D clear), reads
// GET_CLOCK_RATE for ARM and CORE, runs 10 calibration windows of 100000
// system-timer us (H10) and prints
//   CLK arm_hz=<a> core_hz=<c> ccnt_per_us=<min>/<mean>/<max>
// Returns the mean cycle-counter rate in counts/s (0 if the calibration
// failed).  Leaves PMNC = E.
uint32_t timing_clocks(void);
// the same, also returning the GET_CLOCK_RATE values (0 if the GET failed).
uint32_t timing_clocks_rates(uint32_t *arm, uint32_t *core);

// PMNC as found by the first timing_clocks() call; timing_ccnt_restore()
// writes its E/D bits back.
void timing_ccnt_restore(void);

// cycles -> ns at <hz> counts/s.
static inline uint32_t timing_cyc_ns(uint32_t cyc, uint32_t hz) {
    return hz ? (uint32_t)(((uint64_t)cyc * 1000000000u + hz / 2) / hz) : 0;
}

#endif
