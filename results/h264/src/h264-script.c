// Register scripts run by our VPU program (src/vpu/r9-codec-script.s, R9).
#include "host.h"
#include "host-vcexec.h"
#include "host-facts.h"
#include "dtest.h"
#include "our-crc32.h"
#include "h264-script.h"
#include "vpu-r9-codec-script.h"

#define BUF_SIZE  4096          // our choice: one page for the program (as R6/R8)
#define BUF_ALIGN 4096

static uint32_t handle, buf_bus, fn;
static h264_op_t  ops[H264_SCRIPT_MAX_OPS + 1] __attribute__((aligned(32)));
static h264_res_t res[H264_SCRIPT_MAX_OPS + 1] __attribute__((aligned(32)));

#define BUS(p) ((uint32_t)(p) | HF_VCEXEC_ARM_COHERENT_ALIAS)

int h264_script_open(void) {
    handle = buf_bus = fn = 0;
    uint32_t emb = our_crc32(vpu_r9_codec_script_image, VPU_R9_CODEC_SCRIPT_SIZE);
    host_mbox_status_t sa = host_vc_mem_alloc(BUF_SIZE, BUF_ALIGN, HF_VCEXEC_MEM_FLAG_DIRECT,
                                              &handle);
    host_mbox_status_t sl = HOST_MBOX_NO_RESPONSE;
    if(sa == HOST_MBOX_OK && handle)
        sl = host_vc_mem_lock(handle, &buf_bus);
    uint32_t arm = host_vc_bus_to_arm(buf_bus);
    t_note("script program buffer: alloc %s handle=%x, lock %s bus=%x ARM %x",
           host_mbox_strerror(sa), handle, host_mbox_strerror(sl), buf_bus, arm);
    if(sl != HOST_MBOX_OK || !buf_bus) {
        h264_script_close();
        return -1;
    }
    volatile uint8_t *code = (volatile uint8_t *)arm;
    for(unsigned i = 0; i < VPU_R9_CODEC_SCRIPT_SIZE; i++)
        code[i] = vpu_r9_codec_script_image[i];
    dev_barrier();
    uint32_t copy = our_crc32((const void *)arm, VPU_R9_CODEC_SCRIPT_SIZE);
    t_note("script program: build size=%d crc32=%x, embedded crc32=%x, copy crc32=%x",
           VPU_R9_CODEC_SCRIPT_SIZE, VPU_R9_CODEC_SCRIPT_CRC32, emb, copy);
    if(emb != VPU_R9_CODEC_SCRIPT_CRC32 || copy != VPU_R9_CODEC_SCRIPT_CRC32) {
        h264_script_close();
        return -1;
    }
    fn = BUS(arm);
    return 0;
}

void h264_script_close(void) {
    uint32_t us = ~0u, rs = ~0u;
    if(buf_bus)
        host_vc_mem_unlock(handle, &us);
    if(handle) {
        host_vc_mem_release(handle, &rs);
        t_note("script program buffer: unlock status %x, release status %x", us, rs);
    }
    handle = buf_bus = fn = 0;
}

void h264_script_init(h264_script_t *s) {
    s->n = 0;
    s->overflow = 0;
    s->ops = ops;
    s->res = res;
    s->ret = 0;
    s->exec_ok = 0;
}

static unsigned add(h264_script_t *s, uint32_t op, uint32_t count, uint32_t bus,
                    uint32_t mask, uint32_t v) {
    if(s->n >= H264_SCRIPT_MAX_OPS || count > H264_SCRIPT_MAX_COUNT) {
        s->overflow = 1;
        return s->n;
    }
    h264_op_t *o = &s->ops[s->n];
    o->op = op | (count << 8);
    o->addr = bus;
    o->mask = mask;
    o->value = v;
    return s->n++;
}

unsigned h264_s_read(h264_script_t *s, uint32_t bus) {
    return add(s, H264_OP_READ, 0, bus, 0, 0);
}
unsigned h264_s_write(h264_script_t *s, uint32_t bus, uint32_t v) {
    return add(s, H264_OP_WRITE, 0, bus, 0, v);
}
unsigned h264_s_rmw(h264_script_t *s, uint32_t bus, uint32_t mask, uint32_t v) {
    return add(s, H264_OP_RMW, 0, bus, mask, v);
}
unsigned h264_s_poll(h264_script_t *s, uint32_t bus, uint32_t mask, uint32_t want,
                     uint32_t limit) {
    if(limit == 0) {                // the program needs at least one read
        s->overflow = 1;
        return s->n;
    }
    return add(s, H264_OP_POLL, limit, bus, mask, want);
}
unsigned h264_s_delay(h264_script_t *s, uint32_t loops) {
    return add(s, H264_OP_DELAY, loops, 0, 0, 0);
}

uint32_t h264_script_ops_bus(void) { return BUS(ops); }
uint32_t h264_script_res_bus(void) { return BUS(res); }
uint32_t h264_script_end_bus(const h264_script_t *s) { return BUS(&ops[s->n]); }

int h264_script_slot_written(const h264_script_t *s, unsigned i) {
    return s->res[i].value != H264_SCRIPT_FILL && s->res[i].aux != H264_SCRIPT_FILL;
}

int h264_script_run(h264_script_t *s) {
    s->exec_ok = 0;
    s->fill_ok = 0;
    s->ret = 0;
    if(!fn || s->overflow)
        return -1;
    ops[s->n] = (h264_op_t){ H264_OP_END, 0, 0, 0 };
    for(unsigned i = 0; i <= s->n; i++)
        res[i].value = res[i].aux = H264_SCRIPT_FILL;
    dev_barrier();
    s->fill_ok = 1;
    for(unsigned i = 0; i <= s->n; i++)
        s->fill_ok &= res[i].value == H264_SCRIPT_FILL && res[i].aux == H264_SCRIPT_FILL;
    uint32_t r[6] = { BUS(ops), BUS(res), 0, 0, 0, 0 };
    t_note("script: %d ops, EXECUTE_CODE fn=%x r0=op list %x (ARM %x) r1=results %x (ARM %x), "
           "%d result slots filled with %x (read back ok=%d)", s->n, fn, r[0], (uint32_t)ops,
           r[1], (uint32_t)res, s->n + 1, H264_SCRIPT_FILL, s->fill_ok);
    uint32_t t0 = timer_get_usec();
    host_mbox_status_t st = host_vc_exec(fn, r, &s->ret);
    uint32_t t1 = timer_get_usec();
    dev_barrier();
    s->exec_ok = st == HOST_MBOX_OK;
    t_note("script: exec %s in %d us, returned r0=%x (END op at %x)", host_mbox_strerror(st),
           t1 - t0, s->ret, h264_script_end_bus(s));
    return s->exec_ok && s->ret == h264_script_end_bus(s) ? 0 : -1;
}
