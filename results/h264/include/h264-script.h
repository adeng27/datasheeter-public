#ifndef __H264_SCRIPT_H__
#define __H264_SCRIPT_H__
// Register scripts for the codec core, run by our VPU program
// src/vpu/r9-codec-script.s (R9) with one EXECUTE_CODE per script.  The
// ARM builds an op list in its own RAM; the VPU program reads it and writes
// one {value, aux} result per op, both through the ARM-coherent 0x4 alias
// (R6, HF_VCEXEC_ARM_COHERENT_ALIAS).  Opcodes and result meaning are those
// stated in the .s file.
#include "host.h"

enum { H264_OP_END = 0, H264_OP_READ = 1, H264_OP_WRITE = 2, H264_OP_RMW = 3,
       H264_OP_POLL = 4, H264_OP_DELAY = 5 };
#define H264_SCRIPT_TIMEOUT 0x80000000u     // aux bit 31 of a POLL: limit reached
#define H264_SCRIPT_FILL    0xA5A5A5A5u     // our choice: result fill before a run
#define H264_SCRIPT_MAX_OPS 1024            // our choice (one R9 survey is ~200 ops; R23's two windows ~800)
#define H264_SCRIPT_MAX_COUNT 0xFFFFFFu     // op bits 31:8

typedef struct { uint32_t op, addr, mask, value; } h264_op_t;
typedef struct { uint32_t value, aux; } h264_res_t;

typedef struct {
    unsigned n;              // ops so far (not counting the END that run adds)
    int overflow;            // an add did not fit, or a count was out of range
    h264_op_t  *ops;         // H264_SCRIPT_MAX_OPS + 1 entries, ARM RAM
    h264_res_t *res;         // H264_SCRIPT_MAX_OPS + 1 entries, ARM RAM
    uint32_t ret;            // r0 the program returned (bus address of the END op)
    int exec_ok;             // the EXECUTE_CODE call answered
    int fill_ok;             // every result word read back as the fill before the call
} h264_script_t;

// allocate a locked DIRECT GPU buffer, copy the program in, check its CRC
// against the build's.  0 on success.
int  h264_script_open(void);
// unlock and release the buffer.
void h264_script_close(void);

// the shared static op list and result area (one script at a time).
void h264_script_init(h264_script_t *s);
// add ops; <bus> is the register's full bus address.  Each returns the op's index.
unsigned h264_s_read(h264_script_t *s, uint32_t bus);
unsigned h264_s_write(h264_script_t *s, uint32_t bus, uint32_t v);
unsigned h264_s_rmw(h264_script_t *s, uint32_t bus, uint32_t mask, uint32_t v);
// at most <limit> reads (1..H264_SCRIPT_MAX_COUNT) until (v & mask) == want
unsigned h264_s_poll(h264_script_t *s, uint32_t bus, uint32_t mask, uint32_t want,
                     uint32_t limit);
unsigned h264_s_delay(h264_script_t *s, uint32_t loops);

// fill every result slot with H264_SCRIPT_FILL, append END, run.  Prints the
// op list and result bus addresses.  Returns 0 if the call answered and the
// program stopped at our END.
int  h264_script_run(h264_script_t *s);
// bus addresses (0x4 alias) of the op list / result area / END op of <s>.
uint32_t h264_script_ops_bus(void);
uint32_t h264_script_res_bus(void);
uint32_t h264_script_end_bus(const h264_script_t *s);
// 1 if neither result word of op <i> still holds the fill.
int  h264_script_slot_written(const h264_script_t *s, unsigned i);

#endif
