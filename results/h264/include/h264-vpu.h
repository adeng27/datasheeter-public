#ifndef __H264_VPU_H__
#define __H264_VPU_H__
// VPU loads and stores through tiny stubs run by EXECUTE_CODE (H5:
// vcexec.vpu.op.*): 'ld r0,(r0); rts' and 'st r1,(r0); rts', each in a
// locked DIRECT GPU buffer written by the ARM.
#include "host.h"

// allocate and lock the stub buffer, write the stubs.  0 on success.
int      h264_vpu_open(void);
// unlock and release it.
void     h264_vpu_close(void);
// ARM address of the stub buffer (0 if not open); BUF_SIZE is one page.
uint32_t h264_vpu_buf_arm(void);
#define H264_VPU_BUF_SIZE 4096u
// our choice: what h264_vpu_rd returns if the firmware gave no r0
// (distinct from the bus's own 0xDEADBEEF).
#define H264_VPU_NO_RESULT 0x5EA1ED00u
// VPU load of bus address <bus>; *ok = 0 if the exec call failed.
uint32_t h264_vpu_rd(uint32_t bus, int *ok);
// VPU store of <v> to bus address <bus>; 0 if the exec call returned.
int      h264_vpu_wr(uint32_t bus, uint32_t v);

#endif
