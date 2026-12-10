#ifndef __CAM_GRAB_H__
#define __CAM_GRAB_H__
// Grabbing frames out of a running stream (R7).
//
// The receiver writes every frame to a "park" buffer.  cam_grab() aims the
// image buffer (host_unicam_set_next_buffer, loaded at the next frame start;
// cam-rx.h hook) at caller buffers for exactly the frames it wants, then back
// at park, and returns once those frames are closed (next FSI): the caller's
// buffers then hold complete frames that nothing writes to any more, while
// the sensor keeps streaming into park.  No restart (which needs a reset,
// LESSONS R5) between captures, so exposure/gain can be changed in between.
#include "cam-rx.h"

#define CAM_GRAB_MAX 2          // our choice: frames one grab can place (2: a consecutive pair)

typedef struct {
    uint32_t park_bus;          // bus address of the park buffer
    uint32_t buf_size;          // IBEA - IBSA for every buffer (frame + slack)
    uint32_t img_bytes;         // exact frame size (stride x height)
    uint32_t base_bus;          // lowest bus address of any buffer (wp offsets)
} cam_grab_t;

// Place frames skip .. skip+n-1 (counted from the first FSI seen) into
// bus[0..n-1] (n <= CAM_GRAB_MAX); every other frame goes to park.
// Returns the number of placed frames whose peak write pointer is exactly
// the frame size (complete); *L (may be NULL) gets the event log.
unsigned cam_grab(const cam_grab_t *g, const uint32_t *bus, unsigned n, unsigned skip,
                  uint32_t timeout_us, cam_rx_log_t *L);

#endif
