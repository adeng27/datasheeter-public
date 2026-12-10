// Codec power-on/off without the firmware (R2: soc.h264.power_on_sequence,
// soc.h264.power_off_sequence, Linux bcm2835-power asb_power_on/off).
#include "host.h"
#include "host-hw.h"
#include "host-pmasb.h"
#include "dtest.h"
#include "device-facts.h"
#include "h264-power.h"

#define CM_ENAB (1u << HF_BCM_CM_ENAB_BIT)
#define CM_GATE (1u << HF_BCM_CM_GATE_BIT)
#define CM_BUSY (1u << HF_BCM_CM_BUSY_BIT)
#define PM_POWUP (1u << HF_PMASB_PM_POWUP_BIT)
#define PM_ISFUNC (1u << HF_PMASB_PM_ISFUNC_BIT)
#define CM_BUSY_TIMEOUT_US (HF_BCM_CM_BUSY_TIMEOUT_NS / 1000)
// our choice: Linux asb_power_on's udelay(1) clocked-in-reset pulse.
#define RESET_PULSE_US 1

void h264_pwr_snap(h264_pwr_snap_t *x) {
    x->pm = host_pm_rd(HF_BCM_PM_IMAGE);
    x->ctl = host_cm_rd(DF_SOC_CM_H264CTL);
    x->div = host_cm_rd(DF_SOC_CM_H264DIV);
    x->s = host_asb_rd(DF_SOC_ASB_H264_S_CTRL);
    x->m = host_asb_rd(DF_SOC_ASB_H264_M_CTRL);
}

void h264_pwr_note(const char *tag, const h264_pwr_snap_t *x) {
    t_note("%s: PM_IMAGE=%x (H264RSTN=%d) CM_H264CTL=%x (ENAB=%d BUSY=%d) CM_H264DIV=%x "
           "ASB_S=%x ASB_M=%x", tag, x->pm, (x->pm & DF_SOC_PM_IMAGE_H264RSTN) != 0, x->ctl,
           (x->ctl & CM_ENAB) != 0, (x->ctl & CM_BUSY) != 0, x->div, x->s, x->m);
}

int h264_image_up(void) {
    uint32_t pm = host_pm_rd(HF_BCM_PM_IMAGE);
    return (pm & PM_POWUP) && (pm & PM_ISFUNC);
}

static int ack(unsigned off) { return (host_asb_rd(off) & DF_SOC_ASB_ACK) != 0; }

static void clk_on(void) {
    host_cm_wr(DF_SOC_CM_H264CTL, host_cm_rd(DF_SOC_CM_H264CTL) | CM_ENAB | CM_GATE);
}
static int clk_off(void) {
    host_cm_wr(DF_SOC_CM_H264CTL, host_cm_rd(DF_SOC_CM_H264CTL) & ~CM_ENAB);
    return host_cm_wait(DF_SOC_CM_H264CTL, CM_BUSY, 0, CM_BUSY_TIMEOUT_US);
}

int h264_power_on(void) {
    int bad = 0;
    if(!ack(DF_SOC_ASB_H264_S_CTRL))
        bad |= host_asb_disable(DF_SOC_ASB_H264_S_CTRL) < 0;
    if(!ack(DF_SOC_ASB_H264_M_CTRL))
        bad |= host_asb_disable(DF_SOC_ASB_H264_M_CTRL) < 0;
    if(!(host_pm_rd(HF_BCM_PM_IMAGE) & DF_SOC_PM_IMAGE_H264RSTN)) {
        clk_on();
        delay_us(RESET_PULSE_US);
        bad |= clk_off() < 0;
        bad |= host_pm_rmw(HF_BCM_PM_IMAGE, 0, DF_SOC_PM_IMAGE_H264RSTN) != 0;
    }
    clk_on();
    bad |= host_cm_wait(DF_SOC_CM_H264CTL, CM_BUSY, CM_BUSY, CM_BUSY_TIMEOUT_US) < 0;
    bad |= host_asb_enable(DF_SOC_ASB_H264_M_CTRL) < 0;
    bad |= host_asb_enable(DF_SOC_ASB_H264_S_CTRL) < 0;
    h264_pwr_snap_t x;
    h264_pwr_snap(&x);
    int up = (x.pm & DF_SOC_PM_IMAGE_H264RSTN) && (x.ctl & CM_ENAB) && (x.ctl & CM_BUSY)
          && !(x.s & DF_SOC_ASB_ACK) && !(x.m & DF_SOC_ASB_ACK);
    return bad || !up ? -1 : 0;
}

int h264_power_off(void) {
    int bad = 0;
    bad |= host_asb_disable(DF_SOC_ASB_H264_S_CTRL) < 0;
    bad |= host_asb_disable(DF_SOC_ASB_H264_M_CTRL) < 0;
    bad |= clk_off() < 0;
    bad |= host_pm_rmw(HF_BCM_PM_IMAGE, DF_SOC_PM_IMAGE_H264RSTN, 0) != 0;
    h264_pwr_snap_t x;
    h264_pwr_snap(&x);
    int down = !(x.pm & DF_SOC_PM_IMAGE_H264RSTN) && !(x.ctl & CM_BUSY)
            && (x.s & DF_SOC_ASB_ACK) && (x.m & DF_SOC_ASB_ACK);
    return bad || !down ? -1 : 0;
}
