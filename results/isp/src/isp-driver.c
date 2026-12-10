// Direct own-source driver. Accepted R4 reset/access and R6 launch/drain.
// Geometry/assets: docs/isp/r7-geometry/manifest.json; accepted processing:
// code/data/r4-stopped-replay.json. Never invokes firmware ISP services.
#include "isp-driver.h"
#include "host-pmasb.h"
#include "host-vcram.h"
#include "device-facts.h"
#include "dtest.h"
#include "our-crc32.h"
#include "r7-geometry.h"
#define RST (1u << HF_PMASB_PM_IMAGE_RSTN8_BIT)
#define EN (1u << HF_BCM_CM_ENAB_BIT)
#define BUSY (1u << HF_BCM_CM_BUSY_BIT)
#define GATE (1u << HF_BCM_CM_GATE_BIT)
#define STOP (1u << HF_PMASB_ASB_REQ_STOP_BIT)
#define ACK (1u << HF_PMASB_ASB_ACK_BIT)
#define S HF_PMASB_ASB_IMG8_S_CTRL
#define M HF_PMASB_ASB_IMG8_M_CTRL
#define TIMEOUT (HF_BCM_CM_BUSY_TIMEOUT_NS / 1000)

static void snapshot(const char *label) {
    t_note("%s PM_IMAGE=%x CM_ISPCTL=%x CM_ISPDIV=%x ASB_S=%x ASB_M=%x",
        label, host_pm_rd(HF_BCM_PM_IMAGE), host_cm_rd(DF_ISP_CM_CTL),
        host_cm_rd(DF_ISP_CM_DIV), host_asb_rd(S), host_asb_rd(M));
}
static int clock_set(int on) {
    uint32_t ctl = host_cm_rd(DF_ISP_CM_CTL);
    host_cm_wr(DF_ISP_CM_CTL, on ? ctl | EN | GATE : ctl & ~EN);
    int r = host_cm_wait(DF_ISP_CM_CTL, BUSY, on ? BUSY : 0, TIMEOUT);
    t_note("clock on=%d wait_us=%d ctl=%x", on, r, host_cm_rd(DF_ISP_CM_CTL));
    return r >= 0;
}
static int bridge(unsigned off, int on) {
    int r = on ? host_asb_enable(off) : host_asb_disable(off);
    t_note("bridge off=%x on=%d wait_us=%d raw=%x", off, on, r, host_asb_rd(off));
    return r >= 0;
}
static int shutdown(void) {
    // Do not remove a clock under a bridge that failed to stop.
    if(!bridge(S, 0) || !bridge(M, 0)) return 0;
    if(!clock_set(0)) return 0;
    return host_pm_rmw(HF_BCM_PM_IMAGE, RST, 0) == 0;
}
static int initialize(void) {
    int up=clock_set(1);
    delay_us(DF_ISP_RESET_DELAY_US);
    if(up) up=clock_set(0);
    if(up) up=host_pm_rmw(HF_BCM_PM_IMAGE,0,RST)==0;
    if(up) up=clock_set(1);
    if(up) up=bridge(M,1);
    if(up) up=bridge(S,1);
    return up;
}

#define CORE (DF_ISP_CORE_BUS_BASE-HF_BCM_PERIPH_BUS_BASE+HF_BCM_PERIPH_ARM_BASE)
#define POLL_US 100000u // our bounded poll/stop choice, accepted R6
static isp_driver *owner;
static uint32_t isp_own_packet[8],isp_own_records;
static uint32_t rd(unsigned off) {
 int ab; uint32_t v=host_guarded_ld(CORE+off,0xdeadbeef,&ab);
 if(ab) owner->unusable=1;
 return v;
}
static void wr(unsigned off,uint32_t v) {
 int ab;host_guarded_st(CORE+off,v,&ab);owner->mmio_writes++;
 if(ab) owner->unusable=1;
}
static int stop_engine(void) {
 uint32_t c=rd(DF_ISP_CORE_CONTROL_OFFSET)&~DF_ISP_CORE_ENABLE_MASK;
 wr(DF_ISP_CORE_CONTROL_OFFSET,c|DF_ISP_CORE_STOP_MASK);
 int wait=T_WAIT_US((rd(DF_ISP_CORE_STATUS_OFFSET)&DF_ISP_CORE_DRAIN_MASK)!=DF_ISP_CORE_DRAINING_VALUE,POLL_US);
 uint32_t s=rd(DF_ISP_CORE_STATUS_OFFSET);
 wr(DF_ISP_CORE_CONTROL_OFFSET,c);
 t_note("DRIVER_STOP wait=%d control=%x status=%x",wait,rd(DF_ISP_CORE_CONTROL_OFFSET),s);
 return wait>=0 && !(s&DF_ISP_CORE_DRAIN_MASK) && !owner->unusable;
}
static uint32_t direct(isp_buffer b) {return (uint32_t)b.ptr|HF_VCEXEC_BUS_ALIAS_MASK;}
static int valid(const isp_request *r) {
 uint32_t base,size;
 if(!r || (r->width!=64 && r->width!=128) || r->height!=64 || r->input_stride!=r->width || r->y_stride!=r->width || r->uv_stride!=r->width/2) return 0;
 if(host_sctlr()&1u || host_fw_arm_memory(&base,&size)!=0 || !size || base+size<base) return 0;
 isp_buffer b[]={r->input,r->y,r->u,r->v,r->scratch,r->records};
 unsigned n[]={r->width*64,r->width*64,r->width*16,r->width*16,65536,384}; // owned capacities, not hardware limits
 for(unsigned i=0;i<6;i++) {
  uint32_t p=(uint32_t)b[i].ptr;
  if((p&31u) || p<base || b[i].capacity<n[i] || p>=base+size || b[i].capacity>base+size-p) return 0;
  for(unsigned j=0;j<i;j++) {
   uint32_t q=(uint32_t)b[j].ptr;
   if(p<q+b[j].capacity && q<p+b[i].capacity) return 0;
  }
 }
 return 1;
}
int isp_shutdown(isp_driver *d) {
 if(!d) return ISP_BAD_REQUEST;
 owner=d;
 if(d->running) d->stopped=stop_engine();
 d->ready=d->running=0;
 d->reset=shutdown();snapshot("driver-down");
 if(!d->reset) d->unusable=1;
 return d->reset?ISP_OK:ISP_IO;
}
int isp_prepare(isp_driver *d,const isp_request *r) {
 // Validate the entire request before any ISP MMIO or buffer writes.
 if(!d || !valid(r)) return ISP_BAD_REQUEST;
 if(d->running || (owner && owner!=d && owner->running)) return ISP_UNUSABLE;
 owner=d; d->ready=0;d->unusable=0;d->stopped=0;
 if(!shutdown() || !initialize()) {d->unusable=1;isp_shutdown(d);return ISP_IO;}
 if((rd(DF_ISP_CORE_ID_OFFSET)&DF_ISP_CORE_ID_MASK)!=DF_ISP_CORE_ID_EXPECTED) {isp_shutdown(d);return ISP_IO;}
 const struct r7_geometry_word *words=r->width==64?r7_stores_64:r7_stores_128;
 const unsigned *records=r->width==64?r7_records_64:r7_records_128;
 memcpy(r->records.ptr,records,384);memset(r->scratch.ptr,0,65536);
 for(unsigned i=0;i<573;i++) {
  const struct r7_geometry_word *p=&words[i];uint32_t v=p->value;
  switch(p->relocation) {
   case 2:v=direct(r->input);break;case 3:v=direct(r->input)+r->input_stride*r->height;break;
   case 4:v=direct(r->y);break;case 5:v=direct(r->u);break;case 6:v=direct(r->v);break;
  }
  wr(p->off,v);t_note("DRIVER_LOAD i=%u off=%x value=%x",i,p->off,v);
 }
 const unsigned *pkt=r->width==64?r7_packet_64:r7_packet_128;
 // Save only own relocated packet/publication data, no resident pointers.
 // One physical device; the owner is serialized by this bare-metal API.
 memcpy(isp_own_packet,pkt,32);isp_own_packet[0]=direct(r->scratch);
 isp_own_records=(uint32_t)r->records.ptr|HF_VCEXEC_ARM_COHERENT_ALIAS;
 for(unsigned i=0;i<8;i++) t_note("DRIVER_PACKET word=%u value=%x",i,isp_own_packet[i]);
 for(unsigned i=0;i<96;i++) t_note("DRIVER_RECORD word=%u value=%x",i,((uint32_t *)r->records.ptr)[i]);
 t_note("DRIVER_CONFIG width=%u height=%u ip=%u yp=%u uvp=%u",r->width,r->height,r->input_stride,r->y_stride,r->uv_stride);
 t_note("DRIVER_BUFFERS input=%x Y=%x U=%x V=%x scratch=%x records=%x count=4 record_crc=%x",direct(r->input),direct(r->y),direct(r->u),direct(r->v),direct(r->scratch),isp_own_records,our_crc32(r->records.ptr,384));
 d->ready=!d->unusable;
 return d->ready?ISP_OK:ISP_IO;
}
int isp_start(isp_driver *d) {
 if(!d || owner!=d || !d->ready || d->running || d->unusable) return ISP_UNUSABLE;
 wr(DF_ISP_CORE_CONTROL_OFFSET,DF_ISP_FW_PREPARE_BIT20_MASK);
 wr(DF_ISP_CORE_CONTROL_OFFSET,DF_ISP_FW_PREPARE_BIT20_MASK|DF_ISP_FW_PREPARE_BIT1_MASK);
 wr(DF_ISP_SUBMIT_ADDRESS_OFFSET,isp_own_records);
 wr(DF_ISP_CORE_CONFIG12_OFFSET,4u); // complete four-record captured asset
 uint32_t c=rd(DF_ISP_CORE_CONTROL_OFFSET);
 for(unsigned i=0;i<DF_ISP_FW_COMMAND_WORD_COUNT;i++) wr(DF_ISP_FW_COMMAND_WORDS_OFFSET+4*i,isp_own_packet[i]);
 wr(DF_ISP_CORE_CONTROL_OFFSET,c|DF_ISP_FW_COMMAND_TRIGGER_MASK);d->submissions++;
 d->command_wait=T_WAIT_US(!(rd(DF_ISP_CORE_CONTROL_OFFSET)&DF_ISP_FW_COMMAND_TRIGGER_MASK),POLL_US);
 d->command=rd(DF_ISP_CORE_CONTROL_OFFSET);
 d->running=1;
 if(d->command_wait<0 || d->unusable) {isp_shutdown(d);d->unusable=1;return ISP_TIMEOUT;}
 wr(DF_ISP_CORE_CONTROL_OFFSET,c|DF_ISP_CORE_ENABLE_MASK);
 wr(DF_ISP_CORE_CONTROL_OFFSET,(c&~DF_ISP_FW_PREPARE_BIT20_MASK)|DF_ISP_CORE_ENABLE_MASK);
 return ISP_OK;
}
int isp_wait(isp_driver *d,uint32_t deadline) {
 if(!d || owner!=d || !d->running || d->unusable) return ISP_UNUSABLE;
 uint32_t t0=timer_get_usec();d->done_wait=-1;
 // Deadline is tested FIRST: expired injection must not become success merely
 // because hardware completed before the first poll.
 while((int32_t)(deadline-timer_get_usec())>0) {
  if((rd(DF_ISP_CORE_PROGRESS_OFFSET)&DF_ISP_CORE_CONFIG12_MASK)>=1u) {d->done_wait=t_since(t0);break;}
 }
 if(d->done_wait>=0) delay_us(POLL_US); // accepted bounded post-checkpoint observation, not universal completion fence
 d->control=rd(DF_ISP_CORE_CONTROL_OFFSET);d->status=rd(DF_ISP_CORE_STATUS_OFFSET);d->progress=rd(DF_ISP_CORE_PROGRESS_OFFSET);
 d->stopped=stop_engine();d->running=0;d->ready=0;
 t_note("DRIVER_RESULT cmd_wait=%d done_wait=%d command=%x control=%x status=%x progress=%x stop=%d",d->command_wait,d->done_wait,d->command,d->control,d->status,d->progress,d->stopped);
 if(d->done_wait<0) {isp_shutdown(d);d->unusable=1;return ISP_TIMEOUT;}
 if(!d->stopped || d->unusable || d->control!=DF_ISP_CORE_ENABLE_MASK || d->status!=DF_ISP_R5_CHECKPOINT_STATUS || d->progress!=DF_ISP_R5_CHECKPOINT_PROGRESS) {isp_shutdown(d);d->unusable=1;return ISP_IO;}
 return ISP_OK;
}
