// D11 object memory access (ucode memory, SHM).  See wl-psm.h.
#include "wl-psm.h"

#define D11 DF_WSOC_D11_BASE

// objaddr low bits are a 32-bit word index (wd11.objaddr.word_index); brcmsmac reads objaddr back before
// touching objdata (wd11.psm.ucm_write, linux-brcmsmac-main-c L2212-2228)
static int objsel(uint32_t sel, uint32_t *rb) {
    uint32_t v = 0;
    int r = wl_wr32c(D11 + DF_WD11_OBJADDR, sel);
    if(!r) r = wl_rd32c(D11 + DF_WD11_OBJADDR, &v);
    if(rb) *rb = v;
    return r;
}

int wl_ucode_write(const unsigned *w, unsigned n, uint32_t *oa_rb) {
    int r = objsel(DF_WD11_OBJADDR_AUTO_INC | DF_WD11_OBJADDR_UCM_SEL, oa_rb);
    for(unsigned i = 0; !r && i < n; i++)
        r = wl_wr32c(D11 + DF_WD11_OBJDATA, w[i]);
    return r;
}

int wl_ucode_read(unsigned *buf, unsigned n) {
    int r = objsel(DF_WD11_OBJADDR_AUTO_INC | DF_WD11_OBJADDR_UCM_SEL, 0);
    for(unsigned i = 0; !r && i < n; i++) {
        uint32_t v = 0;
        r = wl_rd32c(D11 + DF_WD11_OBJDATA, &v);
        buf[i] = v;
    }
    return r;
}

int wl_shm_rd32(unsigned off, uint32_t *v) {
    int r = objsel(DF_WD11_OBJADDR_SHM_SEL | (off >> 2), 0);
    if(!r) r = wl_rd32c(D11 + DF_WD11_OBJDATA, v);
    return r;
}

int wl_shm_wr32(unsigned off, uint32_t v) {
    int r = objsel(DF_WD11_OBJADDR_SHM_SEL | (off >> 2), 0);
    if(!r) r = wl_wr32c(D11 + DF_WD11_OBJDATA, v);
    return r;
}

int wl_shm_rd16(unsigned off, uint16_t *v) {
    uint32_t w = 0;
    int r = wl_shm_rd32(off & ~3u, &w);
    *v = (off & 2) ? w >> 16 : w & 0xFFFF;
    return r;
}
