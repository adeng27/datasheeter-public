// VPU load/store stubs (H5: vcexec.vpu.op.ld_r0_r0 / st_r1_r0 / rts).
#include "host.h"
#include "host-vcexec.h"
#include "host-facts.h"
#include "dtest.h"
#include "h264-vpu.h"

#define BUF_SIZE  H264_VPU_BUF_SIZE  // our choice: one page for the stubs (as H5)
#define BUF_ALIGN 4096
#define SLOT      16                // our choice: one stub per 16-byte slot (as H5)

static uint32_t handle, buf_bus, ld_fn, st_fn;

int h264_vpu_open(void) {
    handle = buf_bus = ld_fn = st_fn = 0;
    host_mbox_status_t sa = host_vc_mem_alloc(BUF_SIZE, BUF_ALIGN, HF_VCEXEC_MEM_FLAG_DIRECT,
                                              &handle);
    host_mbox_status_t sl = HOST_MBOX_NO_RESPONSE;
    if(sa == HOST_MBOX_OK && handle)
        sl = host_vc_mem_lock(handle, &buf_bus);
    uint32_t buf = host_vc_bus_to_arm(buf_bus);
    t_note("VPU stub buffer: alloc %s handle=%x, lock %s bus=%x ARM %x", host_mbox_strerror(sa),
           handle, host_mbox_strerror(sl), buf_bus, buf);
    if(sl != HOST_MBOX_OK || !buf_bus) {
        h264_vpu_close();
        return -1;
    }
    volatile uint16_t *p = (volatile uint16_t *)buf;
    p[0] = HF_VCEXEC_VPU_OP_LD_R0_R0;
    p[1] = HF_VCEXEC_VPU_OP_RTS;
    p[SLOT / 2 + 0] = HF_VCEXEC_VPU_OP_ST_R1_R0;
    p[SLOT / 2 + 1] = HF_VCEXEC_VPU_OP_RTS;
    dev_barrier();
    ld_fn = buf | HF_VCEXEC_ARM_COHERENT_ALIAS;
    st_fn = (buf + SLOT) | HF_VCEXEC_ARM_COHERENT_ALIAS;
    return 0;
}

void h264_vpu_close(void) {
    uint32_t us = ~0u, rs = ~0u;
    if(buf_bus)
        host_vc_mem_unlock(handle, &us);
    if(handle)
        host_vc_mem_release(handle, &rs);
    if(handle)
        t_note("VPU stub buffer: unlock status %x, release status %x", us, rs);
    handle = buf_bus = ld_fn = st_fn = 0;
}

uint32_t h264_vpu_buf_arm(void) {
    return buf_bus ? host_vc_bus_to_arm(buf_bus) : 0;
}

uint32_t h264_vpu_rd(uint32_t bus, int *ok) {
    uint32_t r[6] = { bus, 0, 0, 0, 0, 0 }, v = H264_VPU_NO_RESULT;
    *ok = ld_fn && host_vc_exec(ld_fn, r, &v) == HOST_MBOX_OK;
    return v;
}

int h264_vpu_wr(uint32_t bus, uint32_t v) {
    uint32_t r[6] = { bus, v, 0, 0, 0, 0 }, o = 0;
    return st_fn && host_vc_exec(st_fn, r, &o) == HOST_MBOX_OK ? 0 : -1;
}
