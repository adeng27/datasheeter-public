// R8: ten distinct frames through unchanged R7 driver; two unstarted controls.
#include "isp-driver.h"
#include "host-dma.h"
#include "host-vcram.h"
#include "host-pmasb.h"
#include "device-facts.h"
#include "dtest.h"
#include "memmap.h"
#include "our-crc32.h"
#include "r8-frozen.h"
#define GUARD 4096u // our guard size
#define CCAP 65536u // owned capacity, not hardware read bound
#define SLOT (GUARD+CCAP+GUARD)
#define NSLOT 8u
#define ARENA (SLOT*NSLOT)
#define SENT 165u // checked sentinel
#define INTERVAL 100000u // accepted R6 observation
static uint8_t arenas[2][ARENA] __attribute__((aligned(4096)));
static uint8_t snapshots[2][ARENA] __attribute__((aligned(4096)));
static uint8_t alias_probe[128] __attribute__((aligned(32)));
static uint8_t active_yuv[12288];
static uint8_t *arena,*before;
static unsigned frame_id;
static unsigned dma_ch,trial_id;
static uint8_t *payload(unsigned slot) {return arena+slot*SLOT+GUARD;}
// Our synthetic BGGR8 samples: broad patches/ramp plus moving16x8 box.
static unsigned sample(unsigned x,unsigned y,unsigned width) {
 unsigned r,g,b;
 if(y>=32) r=g=b=24+200*x/(width-1);
 else if(x<width/4) r=g=b=96+8*frame_id;
 else if(x<width/2) {r=184+8*frame_id;g=40+8*frame_id;b=24+8*frame_id;}
 else if(x<3*width/4) {r=24+8*frame_id;g=168+8*frame_id;b=40+8*frame_id;}
 else {r=24+8*frame_id;g=40+8*frame_id;b=184+8*frame_id;}
 unsigned bx=4+frame_id*(width-24)/4;
 if(y>=56 && x>=bx && x<bx+16) {r=192+8*frame_id;g=32;b=48;}
 return (y&1)?((x&1)?r:g):((x&1)?g:b);
}
static int sync_one(uint8_t *ptr,int to_direct) {
    host_dma_diag_t d;
    uint32_t a=(uint32_t)ptr;
    return host_dma_copy(dma_ch,a|(to_direct?HF_VCEXEC_BUS_ALIAS_MASK:HF_VCEXEC_ARM_COHERENT_ALIAS),
        a|(to_direct?HF_VCEXEC_ARM_COHERENT_ALIAS:HF_VCEXEC_BUS_ALIAS_MASK),ARENA,HOST_DMA_TI_RAM,100000u,&d)==HOST_DMA_OK;
}
static int sync_arena(int to_direct) {
 int a=sync_one(arenas[0],to_direct),b=sync_one(arenas[1],to_direct);
 return a && b;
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
 t_begin("R8");t_note("FROZEN_SHA256=%s",R8_FROZEN_SHA);
 uint32_t ab=0,as=0,vb=0,vs=0,mask;
 int mem=host_fw_arm_memory(&ab,&as)==0 && host_fw_vc_memory(&vb,&vs)==0
  && as && vs && ab<=(uint32_t)__code_start__ && (uint32_t)__prog_end__<ab+as
  && (uint32_t)__prog_end__<STACK_ADDR && STACK_ADDR-ab<=as && ab+as<=vb && !(host_sctlr()&1u);
 t_note("RAM ARM=%x/%x VC=%x/%x arenas=%x bytes=%u prog_end=%x",ab,as,vb,vs,(uint32_t)arenas,(unsigned)sizeof arenas,(uint32_t)__prog_end__);
 if(!t_check("R8.bounds",mem,"queried RAM contains full buffers/code/stack")) {t_end();return;}
 host_abort_install();
 if(!t_check("R8.abort",host_abort_selftest(),"positive guarded-access fixture")) {t_end();return;}
 if(host_dma_channels(&mask)!=0) {t_check("R8.dma",0,"query failed");t_end();return;}
 int ch=host_dma_pick(mask);
 if(ch<0) {t_check("R8.dma",0,"no channel");t_end();return;} dma_ch=ch;
 if(!t_check("R8.alias",alias_fixture(),"direct/coherent visibility fixture")) {t_end();return;}
 isp_driver driver={0};int sequence=1,memory=1,controls=1;
 unsigned longest[2]={0},control[2]={0},completed[2]={0};
 for(trial_id=0;trial_id<12;trial_id++) {
  unsigned size=trial_id/6,width=size?128:64,active=trial_id%6<5,bank=(trial_id-(active?0:1))%2;
  frame_id=active?trial_id%6:4; // control matches final started input at this size
  arena=arenas[bank];before=snapshots[bank];memset(arena,SENT,ARENA);
  for(unsigned y=0;y<64;y++) for(unsigned x=0;x<width;x++) payload(0)[y*width+x]=sample(x,y,width);
  isp_request r=request(width);
  t_note("TRIAL id=%u width=%u active=%u frame=%u bank=%u arena=%x",trial_id,width,active,frame_id,bank,(uint32_t)arena);
  int prep=isp_prepare(&driver,&r);
  if(!t_check("R8.prepare",prep==ISP_OK,"unchanged callable driver own reset and full recipe")) {sequence=0;break;}
  unsigned sentinel=1;
  for(unsigned p=1;p<=3;p++) for(unsigned i=0;i<CCAP;i++) if(payload(p)[i]!=SENT) sentinel=0;
  t_check("R8.sentinel",sentinel,"complete separate destinations A5 before start");
  memcpy(snapshots,arenas,sizeof arenas);dev_barrier();
  unsigned submits=driver.submissions;
  int method=sentinel && sync_arena(1),rc=ISP_OK;
  uint32_t t0=timer_get_usec();
  if(active && method) {rc=isp_start(&driver);if(rc==ISP_OK) rc=isp_wait(&driver,timer_get_usec()+INTERVAL);}
  else delay_us(4*INTERVAL);
  unsigned observed=t_since(t0);
  if(active) {if(observed>longest[size]) longest[size]=observed;} else control[size]=observed;
  method=method && sync_arena(0);
  unsigned guards,ibad,total=diff_scan(&guards,&ibad);
  int unchanged=intact(width,active),other=!memcmp(arenas[!bank],snapshots[!bank],ARENA);
  t_note("OTHER trial=%u bank=%u exact_unchanged=%d before_crc=%x after_crc=%x",trial_id,!bank,other,our_crc32(snapshots[!bank],ARENA),our_crc32(arenas[!bank],ARENA));
  t_note("RESULT trial=%u active=%u elapsed=%u rc=%d changed=%u guards=%u input_bad=%u method=%d",trial_id,active,observed,rc,total,guards,ibad,method);
  t_note("FRAME trial=%u frame=%u BGGR8=1 packing=byte I420=1 input_crc=%x submissions_before=%u after=%u",trial_id,frame_id,our_crc32(payload(0),width*64),submits,driver.submissions);
  memory=memory && method && unchanged && other && !guards && !ibad;
  if(!active) controls=controls && method && !total && other && observed>=longest[size] && driver.submissions==submits;
  else {
   int planes=memcmp(payload(1),before+SLOT+GUARD,width*64) && memcmp(payload(2),before+2*SLOT+GUARD,width*16) && memcmp(payload(3),before+3*SLOT+GUARD,width*16);
   sequence=sequence && method && rc==ISP_OK && planes && driver.submissions==submits+1;
   completed[size]++;
   unsigned used=0;for(unsigned p=1;p<=3;p++) {unsigned n=width*(p==1?64:16);memcpy(active_yuv+used,payload(p),n);used+=n;}
   char name[64];snprintk(name,sizeof name,"r8-bayer-%u",trial_id);host_bulk_tx(name,payload(0),width*64);
   snprintk(name,sizeof name,"r8-yuv-%u",trial_id);host_bulk_tx(name,active_yuv,used);
  }
  int down=isp_shutdown(&driver);
  t_check("R8.shutdown",down==ISP_OK,"local bridges stopped clock off reset asserted");
  if(!method || !unchanged || !other || rc!=ISP_OK || down!=ISP_OK) {sequence=0;break;}
 }
 isp_shutdown(&driver);
 for(unsigned i=0;i<2;i++) {t_note("INTERVAL size=%u control_us=%u longest_started_us=%u completed=%u",i,control[i],longest[i],completed[i]);controls=controls && longest[i]>0 && longest[i]<=control[i];}
 t_fact("isp.r8.sequence","R8.sequence",sequence && trial_id==12 && completed[0]==5 && completed[1]==5,1,"completed%u_%u",completed[0],completed[1]);
 t_fact("isp.r8.memory","R8.memory",memory && trial_id==12,controls,"full_arena_scans%u",2*trial_id);
 t_note("Host r8-validate.py checks all CRC input/output, frozen reference accuracy and frame identity.");
 t_end();
}
