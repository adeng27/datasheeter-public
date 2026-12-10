#ifndef __H264_POWER_H__
#define __H264_POWER_H__
// Codec power, clock, reset and bridges (Linux bcm2835-power IMAGE_H264
// sequences, soc.h264.power_on_sequence / power_off_sequence; hardware
// checked in R2).  No firmware call: domain 10 is left as it is.
#include "host.h"

typedef struct { uint32_t pm, ctl, div, s, m; } h264_pwr_snap_t;

// read PM_IMAGE, CM_H264CTL/DIV and both ASB_H264 control words.
void h264_pwr_snap(h264_pwr_snap_t *x);
// print a snapshot as a NOTE line headed <tag>.
void h264_pwr_note(const char *tag, const h264_pwr_snap_t *x);
// 1 if the IMAGE parent domain is up (POWUP and ISFUNC set).
int  h264_image_up(void);
// from any state: stop open bridges, then clock pulse in reset, H264RSTN,
// clock on (wait BUSY), ASB master then slave open.  0 if every wait
// finished and the end state is H264RSTN set, ENAB+BUSY, both ACK = 0.
int  h264_power_on(void);
// ASB slave then master stop, clock off (wait BUSY low), H264RSTN clear.
// 0 if every wait finished and the end state is that.
int  h264_power_off(void);

#endif
