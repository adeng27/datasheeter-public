// R7: finite direct API validation, exact sizes64x64/128x64 and relocation.
#include "isp-driver.h"
#include "host-dma.h"
#include "host-vcram.h"
#include "host-pmasb.h"
#include "device-facts.h"
#include "dtest.h"
#include "memmap.h"
#include "our-crc32.h"
#include "r7-frozen.h"
#define GUARD 4096u // our guard size
#define CCAP 65536u // owned capacity, not hardware read bound
#define SLOT (GUARD+CCAP+GUARD)
#define NSLOT 8u
#define ARENA (SLOT*NSLOT)
#define SENT 165u // checked sentinel
#define INTERVAL 100000u // accepted R6 observation
static uint8_t arenas[2][ARENA] __attribute__((aligned(4096)));
static uint8_t before[ARENA] __attribute__((aligned(4096)));
static uint8_t alias_probe[128] __attribute__((aligned(32)));
static uint8_t active_yuv[12288];
static uint8_t *arena;
static unsigned dma_ch,trial_id;
static uint8_t *payload(unsigned slot) {return arena+slot*SLOT+GUARD;}
static unsigned sample(unsigned x,unsigned y,unsigned width) {
 unsigned r,g,b;
 if(y>=32) r=g=b=24+200*x/(width-1);
 else if(x<width/4) r=g=b=112;
 else if(x<width/2) {r=184;g=40;b=24;}
 else if(x<3*width/4) {r=24;g=168;b=40;}
 else {r=24;g=40;b=184;}
 return (y&1)?((x&1)?r:g):((x&1)?g:b);
}
static int sync_arena(int to_direct) {
    host_dma_diag_t d;
    uint32_t a=(uint32_t)arena;
    return host_dma_copy(dma_ch,a|(to_direct?HF_VCEXEC_BUS_ALIAS_MASK:HF_VCEXEC_ARM_COHERENT_ALIAS),
        a|(to_direct?HF_VCEXEC_ARM_COHERENT_ALIAS:HF_VCEXEC_BUS_ALIAS_MASK),ARENA,HOST_DMA_TI_RAM,100000u,&d)==HOST_DMA_OK;
}
static int alias_fixture(void) {
    host_dma_diag_t d;uint32_t a=(uint32_t)alias_probe;
    for(unsigned i=0;i<64;i++) alias_probe[i]=(uint8_t)(i*13u+7u);
    memset(alias_probe+64,SENT,64);dev_barrier();
    // Distinct physical source/destination, then same-physical alias refresh.
    if(host_dma_copy(dma_ch,(a+64)|HF_VCEXEC_BUS_ALIAS_MASK,a|HF_VCEXEC_ARM_COHERENT_ALIAS,64,HOST_DMA_TI_RAM,100000,&d)!=HOST_DMA_OK) return 0;
    if(host_dma_copy(dma_ch,(a+64)|HF_VCEXEC_ARM_COHERENT_ALIAS,(a+64)|HF_VCEXEC_BUS_ALIAS_MASK,64,HOST_DMA_TI_RAM,100000,&d)!=HOST_DMA_OK) return 0;
    return !memcmp(alias_probe,alias_probe+64,64);
}
static unsigned diff_scan(unsigned *guard_bad,unsigned *input_bad) {
    unsigned total=0;*guard_bad=0;*input_bad=0;
    // CRC-framed run stream: u32 offset,u32 length,before[length],after[length].
    // Each run has only changed bytes. Length capped at256; chunk boundaries
    // occur between records, never inside one. Every arena byte is scanned.
    static uint8_t changes[6144];unsigned used=0,chunk=0;
    for(unsigned i=0;i<ARENA;) {
        if(arena[i]==before[i]) {i++;continue;}
        unsigned first=i,n=0;
        while(i<ARENA && arena[i]!=before[i] && n<256) {
            unsigned slot=i/SLOT,off=i%SLOT;
            if(off<GUARD || off>=GUARD+CCAP) (*guard_bad)++;
            if(slot==0) (*input_bad)++;
            i++;n++;total++;
        }
        if(used+8+2*n>sizeof changes) {
            char name[64];snprintk(name,sizeof name,"contain-runs-%u-%u",trial_id,chunk++);
            host_bulk_tx(name,changes,used);used=0;
        }
        memcpy(changes+used,&first,4);memcpy(changes+used+4,&n,4);
        memcpy(changes+used+8,before+first,n);memcpy(changes+used+8+n,arena+first,n);
        used+=8+2*n;
    }
    if(used) {char name[64];snprintk(name,sizeof name,"contain-runs-%u-%u",trial_id,chunk);host_bulk_tx(name,changes,used);}
    for(unsigned s=0;s<NSLOT;s++) {
        unsigned nchanged=0,first=CCAP,last=0;
        for(unsigned i=0;i<CCAP;i++) if(payload(s)[i]!=before[s*SLOT+GUARD+i]) {nchanged++;if(first==CCAP)first=i;last=i+1;}
        t_note("SPAN trial=%u slot=%u changed=%u first=%u end=%u crc=%x capacity=%u read_bound=UNKNOWN",trial_id,s,nchanged,first,last,our_crc32(payload(s),CCAP),CCAP);
    }
    return total;
}

static isp_request request(unsigned width) {
 isp_request r={.width=width,.height=64,.input_stride=width,.y_stride=width,.uv_stride=width/2,
  .input={payload(0),CCAP},.y={payload(1),CCAP},.u={payload(2),CCAP},.v={payload(3),CCAP},
  .scratch={payload(4),CCAP},.records={payload(6),CCAP}};
 return r;
}
static int intact(unsigned width,int active) {
 unsigned bad=0;
 for(unsigned i=0;i<ARENA;i++) if(arena[i]!=before[i]) {
  unsigned slot=i/SLOT,off=i%SLOT;
  int allowed=active && off>=GUARD && off<GUARD+CCAP &&
    ((slot==1 && off<GUARD+width*64) || ((slot==2 || slot==3) && off<GUARD+width*16) || slot==4);
  if(!allowed) bad++;
 }
 t_note("MEMORY trial=%u forbidden_changed=%u input_crc=%x input_before_crc=%x",trial_id,bad,our_crc32(payload(0),width*64),our_crc32(before+GUARD,width*64));
 return !bad;
}
void notmain(void) {
 t_begin("R7");t_note("FROZEN_SHA256=%s",R7_FROZEN_SHA);
 uint32_t ab=0,as=0,vb=0,vs=0,mask;
 int mem=host_fw_arm_memory(&ab,&as)==0 && host_fw_vc_memory(&vb,&vs)==0
  && as && vs && ab<=(uint32_t)__code_start__ && (uint32_t)__prog_end__<ab+as
  && (uint32_t)__prog_end__<STACK_ADDR && STACK_ADDR-ab<=as && ab+as<=vb && !(host_sctlr()&1u);
 t_note("RAM ARM=%x/%x VC=%x/%x arenas=%x bytes=%u prog_end=%x",ab,as,vb,vs,(uint32_t)arenas,(unsigned)sizeof arenas,(uint32_t)__prog_end__);
 if(!t_check("R7.bounds",mem,"queried RAM contains full buffers/code/stack")) {t_end();return;}
 host_abort_install();
 if(!t_check("R7.abort",host_abort_selftest(),"positive guarded-access fixture")) {t_end();return;}
 if(host_dma_channels(&mask)!=0) {t_check("R7.dma",0,"query failed");t_end();return;}
 int ch=host_dma_pick(mask);
 if(ch<0) {t_check("R7.dma",0,"no channel");t_end();return;} dma_ch=ch;
 if(!t_check("R7.alias",alias_fixture(),"direct/coherent visibility fixture")) {t_end();return;}
 isp_driver driver={0};int controls=1,geometry=1,memory=1;
 unsigned started[3]={0},control[3]={0};
 for(trial_id=0;trial_id<6;trial_id++) {
  unsigned pair=trial_id/2,width=pair?128:64,active=trial_id&1;
  arena=arenas[pair==2];memset(arena,SENT,ARENA);
  for(unsigned y=0;y<64;y++) for(unsigned x=0;x<width;x++) payload(0)[y*width+x]=sample(x,y,width);
  isp_request r=request(width);
  t_note("TRIAL id=%u width=%u active=%u arena=%x",trial_id,width,active,(uint32_t)arena);
  int prep=isp_prepare(&driver,&r);
  if(!t_check("R7.prepare",prep==ISP_OK,"own reset and full exact-size recipe")) {geometry=0;break;}
  unsigned sentinel=1;
  for(unsigned p=1;p<=3;p++) for(unsigned i=0;i<CCAP;i++) if(payload(p)[i]!=SENT) sentinel=0;
  t_check("R7.sentinel",sentinel,"complete separate destinations A5 before start");
  memcpy(before,arena,ARENA);dev_barrier();
  int method=sentinel && sync_arena(1),rc=ISP_OK;
  uint32_t t0=timer_get_usec();
  if(active && method) {rc=isp_start(&driver);if(rc==ISP_OK) rc=isp_wait(&driver,timer_get_usec()+INTERVAL);}
  else delay_us(4*INTERVAL);
  unsigned observed=t_since(t0);
  if(active) started[pair]=observed;else control[pair]=observed;
  method=method && sync_arena(0);
  unsigned guards,ibad,total=diff_scan(&guards,&ibad);
  int unchanged=intact(width,active);
  t_note("RESULT trial=%u active=%u elapsed=%u rc=%d changed=%u guards=%u input_bad=%u method=%d",trial_id,active,observed,rc,total,guards,ibad,method);
  memory=memory && method && unchanged && !guards && !ibad;
  if(!active) controls=controls && method && !total && observed>=4*INTERVAL && !driver.submissions;
  else {
   int planes=memcmp(payload(1),before+SLOT+GUARD,width*64) && memcmp(payload(2),before+2*SLOT+GUARD,width*16) && memcmp(payload(3),before+3*SLOT+GUARD,width*16);
   geometry=geometry && method && rc==ISP_OK && planes;
   unsigned used=0;for(unsigned p=1;p<=3;p++) {unsigned n=width*(p==1?64:16);memcpy(active_yuv+used,payload(p),n);used+=n;}
   char name[64];snprintk(name,sizeof name,"r7-bayer-%u",trial_id);host_bulk_tx(name,payload(0),width*64);
   snprintk(name,sizeof name,"r7-yuv-%u",trial_id);host_bulk_tx(name,active_yuv,used);
  }
  int down=isp_shutdown(&driver);
  t_check("R7.shutdown",down==ISP_OK,"local bridges stopped clock off reset asserted");
  // Submissions are per call-pair diagnostic counters for controls.
  driver.submissions=0;
  if(!method || !unchanged || rc!=ISP_OK || down!=ISP_OK) {geometry=0;break;}
 }
 int error_ok=0;
 if(trial_id==6) {
  arena=arenas[0];isp_request r=request(64),bad=r;
  unsigned writes=driver.mmio_writes,submits=driver.submissions;
  bad.width=65;int invalid_geometry=isp_prepare(&driver,&bad);
  bad=r;bad.y=bad.input;int overlap=isp_prepare(&driver,&bad);
  bad=r;bad.v.capacity=1;int capacity=isp_prepare(&driver,&bad);
  int no_submit=driver.mmio_writes==writes && driver.submissions==submits;
  memset(arena,SENT,ARENA);for(unsigned y=0;y<64;y++) for(unsigned x=0;x<64;x++) payload(0)[y*64+x]=sample(x,y,64);
  int prep=isp_prepare(&driver,&r),sync=sync_arena(1),start=ISP_IO,timeout=ISP_IO,again=ISP_OK;
  unsigned elapsed=0;
  if(prep==ISP_OK && sync) {
   start=isp_start(&driver);uint32_t t0=timer_get_usec();
   if(start==ISP_OK) timeout=isp_wait(&driver,t0-1u);
   elapsed=t_since(t0);writes=driver.mmio_writes;submits=driver.submissions;
   again=isp_start(&driver);
   no_submit=no_submit && driver.mmio_writes==writes && driver.submissions==submits;
  }
  error_ok=invalid_geometry==ISP_BAD_REQUEST && overlap==ISP_BAD_REQUEST && capacity==ISP_BAD_REQUEST && no_submit && prep==ISP_OK && sync && start==ISP_OK && timeout==ISP_TIMEOUT && elapsed<4*INTERVAL && driver.reset && driver.unusable && again==ISP_UNUSABLE;
  t_note("ERROR invalid_geometry=%d overlap=%d capacity=%d no_submission=%d prep=%d start=%d expired=%d elapsed=%u reset=%d unusable=%d resubmit=%d",invalid_geometry,overlap,capacity,no_submit,prep,start,timeout,elapsed,driver.reset,driver.unusable,again);
 }
 isp_shutdown(&driver);
 for(unsigned i=0;i<3;i++) {t_note("INTERVAL pair=%u control_us=%u started_us=%u",i,control[i],started[i]);controls=controls && started[i]>0 && started[i]<=control[i];}
 t_fact("isp.r7.geometry","R7.geometry",geometry && trial_id==6,controls,"pairs%u",trial_id/2);
 t_fact("isp.r7.memory","R7.memory",memory && trial_id==6,1,"full_arena_scans%u",trial_id);
 t_fact("isp.r7.bounded_error","R7.bounded_error",error_ok,1,"expired_reset_unusable%d",driver.unusable);
 t_note("Host r7-validate.py checks complete CRC input/output and predeclared reference accuracy.");
 t_end();
}
