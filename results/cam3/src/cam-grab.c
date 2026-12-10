// Frame grabbing out of a running stream.  See include/cam-grab.h.
#include "cam-grab.h"

#define GRAB_ZERO 0             // our choice: zero / first index
#define GRAB_ONE 1              // our choice: one / next index

typedef struct {
    const cam_grab_t *g;
    const uint32_t *bus;
    unsigned n, skip;
} grab_arg_t;

// at FSI <idx> the buffers for frame idx are loaded: aim frame idx+1
static void hook(unsigned idx, void *arg) {
    grab_arg_t *a = arg;
    unsigned next = idx + GRAB_ONE;
    if(next >= a->skip && next < a->skip + a->n)
        host_unicam_set_next_buffer(a->bus[next - a->skip], a->g->buf_size);
    else
        host_unicam_set_next_buffer(a->g->park_bus, a->g->buf_size);
}

unsigned cam_grab(const cam_grab_t *g, const uint32_t *bus, unsigned n, unsigned skip,
                  uint32_t timeout_us, cam_rx_log_t *L) {
    static cam_rx_log_t local;
    if(!L) L = &local;
    if(n > CAM_GRAB_MAX) n = CAM_GRAB_MAX;
    grab_arg_t a = { g, bus, n, skip };
    cam_rx_log_t z = { GRAB_ZERO };
    *L = z;
    L->buf_bus = g->base_bus;
    // the frame in flight (and any before the first FSI below) goes to park
    host_unicam_set_next_buffer(g->park_bus, g->buf_size);
    cam_rx_clear();
    L->t0 = timer_get_usec();
    cam_rx_poll(L, timeout_us, skip + n, hook, &a);
    unsigned ok = GRAB_ZERO;
    for(unsigned i = GRAB_ZERO; i < n; i++) {
        unsigned k = skip + i;
        if(k < L->n_end && k < CAM_RX_MAX_FRAMES
           && L->wp_end[k] == bus[i] - g->base_bus + g->img_bytes)
            ok++;
    }
    return ok;
}
