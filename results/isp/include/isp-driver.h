#ifndef ISP_DRIVER_H
#define ISP_DRIVER_H
#include "host.h"
// Own finite driver: BGGR8 -> separate I420, widths64/128, height64.
// All pointers are 32-byte aligned ARM physical RAM pointers (MMU off).
// Caller owns six disjoint buffers and synchronizes direct/coherent aliases
// after prepare, before start, and after wait. No concurrent firmware ISP owner.
// Input/Y stride=width, UV stride=width/2. Scratch65536, records384 bytes.
// Every successful prepare performs a fresh local reset and full configuration.
// wait accepts an absolute timer deadline <2^31 us ahead; timeout poisons the
// context until explicit prepare, and stop/reset is attempted before return.
typedef struct { uint8_t *ptr; unsigned capacity; } isp_buffer;
typedef struct {
 unsigned width,height,input_stride,y_stride,uv_stride;
 isp_buffer input,y,u,v,scratch,records;
} isp_request;
typedef struct {
 int ready,running,unusable;
 unsigned submissions,mmio_writes;
 uint32_t control,status,progress,command;
 int command_wait,done_wait,stopped,reset;
} isp_driver;
enum { ISP_OK=0, ISP_BAD_REQUEST=-1, ISP_IO=-2, ISP_TIMEOUT=-3, ISP_UNUSABLE=-4 };
int isp_prepare(isp_driver *, const isp_request *);
int isp_start(isp_driver *);
int isp_wait(isp_driver *, uint32_t absolute_deadline);
int isp_shutdown(isp_driver *);
#endif
