#ifndef __CAM_RX_H__
#define __CAM_RX_H__
// Frame events from the Unicam receiver, polled (HOST-LESSONS: the CSI1 IRQ
// pending bit is masked by its enable; poll ISTA/STA).  Frame start =
// ISTA.FSI, frame end = STA.PI0 (packet compare; ISTA.FEI never sets).
// Status bits are cleared by writing back what was read, as the Linux
// driver's ISR does.
//
// Frame size: with the IMX708, PI0 / FEI become visible only together with
// the next frame's FSI, when IBWP has already been reloaded with IBSA
// (x-restart, R5 notes).  So a frame's size is its peak write pointer: the
// largest IBWP read between its FSI and the next one (closed at that next
// FSI; the read in the iteration that sees the FSI is not counted).
#include "rpi.h"
#include "host.h"

#define CAM_RX_MAX_FRAMES 40    // our choice: events kept per poll (>= the longest R5 run, 16 frames, with margin)

typedef struct {
    uint32_t t0;                // timer_get_usec() origin of the t_* below (set by the caller)
    uint32_t buf_bus;           // image buffer start (IBSA0), for wp_fe offsets
    unsigned n_fs, n_fe;        // events seen (may exceed CAM_RX_MAX_FRAMES; only that many kept)
    uint32_t t_fs[CAM_RX_MAX_FRAMES];   // usec since t0 at each frame start
    uint32_t t_fe[CAM_RX_MAX_FRAMES];   // ... at each frame end
    unsigned n_end;             // frames closed by a following FSI
    uint32_t wp_end[CAM_RX_MAX_FRAMES]; // peak IBWP - buf_bus of frame k (k < n_end)
    uint32_t dbwp_end[CAM_RX_MAX_FRAMES]; // peak DBWP of frame k
    uint32_t wp_max, dbwp_max;  // running peaks of the open frame
    uint32_t ista_or, sta_or;   // every ISTA / STA bit seen while polling
} cam_rx_log_t;

// called at each frame start with its index (0 = first in this log), e.g.
// to aim the next frame's buffers (they load at the next frame start).
typedef void (*cam_rx_fs_hook_t)(unsigned idx, void *arg);

// clear pending ISTA/STA events (write back what is set)
void cam_rx_clear(void);
// poll until <dur_us> has passed since r->t0, or until n_end (frames
// closed) reaches <max_frames> (0 = run for the whole duration).  Appends to *r.
void cam_rx_poll(cam_rx_log_t *r, uint32_t dur_us, unsigned max_frames,
                 cam_rx_fs_hook_t hook, void *arg);

#endif
