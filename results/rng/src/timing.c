// RNG timing modes shared by the timing-fifo rungs (include/timing.h).
// mode clocks: the clocks and timers a timing log was measured with.
#include "host.h"
#include "host-hw.h"
#include "host-ccnt.h"
#include "dtest.h"
#include "timing.h"

#define CAL_WINDOW_US   100000u     // H10.calibrate's window
#define CAL_WINDOWS     10          // H10.calibrate's count

static int have_pmnc0;
static uint32_t pmnc0;

// counts/s -> "<int>.<3 decimals>" counts per us, into <buf>.
static const char *per_us(char *buf, uint32_t hz) {
    uint32_t m = (hz + 500) / 1000;     // counts per ms = milli-counts per us
    uint32_t i = m / 1000, f = m % 1000;
    char *p = buf, tmp[12];
    int n = 0;
    do { tmp[n++] = '0' + i % 10; i /= 10; } while(i);
    while(n) *p++ = tmp[--n];
    *p++ = '.';
    *p++ = '0' + f / 100;
    *p++ = '0' + (f / 10) % 10;
    *p++ = '0' + f % 10;
    *p = 0;
    return buf;
}

uint32_t timing_clocks_rates(uint32_t *arm_out, uint32_t *core_out) {
    if(!have_pmnc0) {
        pmnc0 = host_pmnc_rd();
        have_pmnc0 = 1;
    }
    host_pmnc_wr(HF_ARMPMU_PMNC_E);

    uint32_t arm = 0, core = 0;
    host_mbox_status_t sa = host_fw_clock_rate(HW_FW_CLK_ARM, &arm);
    host_mbox_status_t sc = host_fw_clock_rate(HW_FW_CLK_CORE, &core);
    if(sa != HOST_MBOX_OK || sc != HOST_MBOX_OK)
        t_note("clocks: GET_CLOCK_RATE ARM %s, CORE %s", host_mbox_strerror(sa),
               host_mbox_strerror(sc));

    t_stats_t s = {0};
    for(unsigned i = 0; i < CAL_WINDOWS; i++) {
        host_ccnt_window_t w;
        host_ccnt_window(CAL_WINDOW_US, &w);
        t_stats_add(&s, host_ccnt_window_hz(&w));
    }
    uint32_t mean = t_stats_mean(&s);
    char b0[16], b1[16], b2[16];
    printk("CLK arm_hz=%d core_hz=%d ccnt_per_us=%s/%s/%s\n", arm, core, per_us(b0, s.min),
           per_us(b1, mean), per_us(b2, s.max));
    if(arm_out) *arm_out = arm;
    if(core_out) *core_out = core;
    return mean;
}

uint32_t timing_clocks(void) {
    return timing_clocks_rates(0, 0);
}

void timing_ccnt_restore(void) {
    if(have_pmnc0)
        host_pmnc_wr(pmnc0 & (HF_ARMPMU_PMNC_E | HF_ARMPMU_PMNC_D));
}
