// Unicam frame-event polling.  See include/cam-rx.h.
#include "cam-rx.h"
#include "host-hw.h"

#define RX_NONE 0               // our choice: "no bits" / zero

void cam_rx_clear(void) {
    uint32_t i = host_unicam_rd(HF_UNICAM_ISTA);
    if(i != RX_NONE) host_unicam_wr(HF_UNICAM_ISTA, i);
    uint32_t s = host_unicam_rd(HF_UNICAM_STA) & HF_UNICAM_STA_MASK_ALL;
    if(s != RX_NONE) host_unicam_wr(HF_UNICAM_STA, s);
}

void cam_rx_poll(cam_rx_log_t *r, uint32_t dur_us, unsigned max_frames,
                 cam_rx_fs_hook_t hook, void *arg) {
    for(;;) {
        uint32_t now = timer_get_usec() - r->t0;
        if(now > dur_us) break;
        if(max_frames && r->n_end >= max_frames) break;
        uint32_t wp = host_unicam_image_wp() - r->buf_bus, dwp = host_unicam_meta_wp();
        uint32_t ista = host_unicam_rd(HF_UNICAM_ISTA);
        int fs = (ista & HF_UNICAM_ISTA_FSI) != RX_NONE;
        if(!fs) {
            if(wp > r->wp_max) r->wp_max = wp;
            if(dwp > r->dbwp_max) r->dbwp_max = dwp;
        }
        if(ista != RX_NONE) {
            host_unicam_wr(HF_UNICAM_ISTA, ista);
            r->ista_or |= ista;
            if(fs) {
                if(r->n_fs > RX_NONE) {         // close the previous frame
                    if(r->n_end < CAM_RX_MAX_FRAMES) {
                        r->wp_end[r->n_end] = r->wp_max;
                        r->dbwp_end[r->n_end] = r->dbwp_max;
                    }
                    r->n_end++;
                }
                r->wp_max = RX_NONE; r->dbwp_max = RX_NONE;
                if(r->n_fs < CAM_RX_MAX_FRAMES) r->t_fs[r->n_fs] = now;
                if(hook) hook(r->n_fs, arg);
                r->n_fs++;
            }
        }
        uint32_t sta = host_unicam_rd(HF_UNICAM_STA);
        r->sta_or |= sta;
        if(sta & HF_UNICAM_STA_PI0) {
            if(r->n_fe < CAM_RX_MAX_FRAMES) r->t_fe[r->n_fe] = now;
            r->n_fe++;
        }
        if(sta & HF_UNICAM_STA_MASK_ALL)
            host_unicam_wr(HF_UNICAM_STA, sta & HF_UNICAM_STA_MASK_ALL);
    }
}
