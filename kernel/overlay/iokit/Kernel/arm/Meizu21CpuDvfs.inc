/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8650 board EPSS governor. Register facts: MiCode qcom-cpufreq-hw;
 * policy: UniXNU-sheng CpuFreqProbe (08cde20e). No raw voltage/PLL writes.
 * Four domains and caps are THIS phone's FDT + recovery cpufreq inventory.
 */
#include <IOKit/IOMemoryDescriptor.h>
extern "C" {volatile uint32_t meizu21_dvfs_frame_pct=50;volatile uint32_t meizu21_dvfs_touch_cap_pct=80;volatile uint32_t meizu21_cpu_busy_permille[2];} /* [0] busiest core, [1] mean of 8 */
#include "Meizu21DvfsPolicy.h"
extern "C" uint64_t meizu21_cpu_idle_mach(int);
extern "C" uint64_t meizu21_gpu_submit_activity(void);
extern "C" unsigned meizu21_thermal_ddr_cap(void);
extern "C" volatile uint32_t meizu21_display_off;extern "C" uint64_t meizu21_off_since_ms(void);
extern "C" volatile uint64_t meizu21_off_stat[12];
extern "C" volatile uint64_t meizu21_off_core[8];
static uint64_t meizu21TouchTime;
static uint64_t meizu21TouchBurstTime;
extern "C" void meizu21_dvfs_touch(void) {
 const uint64_t now=mach_absolute_time();
 uint64_t previous=__atomic_load_n(&meizu21TouchTime,__ATOMIC_RELAXED);
 while(now>previous && !__atomic_compare_exchange_n(&meizu21TouchTime,&previous,now,false,__ATOMIC_RELAXED,__ATOMIC_RELAXED)){}
 if(now<=previous)return;
 uint64_t gapNs=0;if(previous)absolutetime_to_nanoseconds(now-previous,&gapNs);
 // Record the start of a contact burst at the input source, not at a slower
 // governor poll. A held/moving finger must not renew the short idle prewarm.
 if(!previous || gapNs>=80000000ULL){
  uint64_t old=__atomic_load_n(&meizu21TouchBurstTime,__ATOMIC_RELAXED);
  while(now>old && !__atomic_compare_exchange_n(&meizu21TouchBurstTime,&old,now,false,__ATOMIC_RELAXED,__ATOMIC_RELAXED)){}
 }
}
extern "C" uint64_t meizu21_dvfs_touch_time(void) {
 return __atomic_load_n(&meizu21TouchTime,__ATOMIC_RELAXED);
}
extern "C" uint64_t meizu21_dvfs_touch_burst_time(void) {
 return __atomic_load_n(&meizu21TouchBurstTime,__ATOMIC_RELAXED);
}
namespace Meizu21CpuDvfs {
constexpr unsigned domains=4,rows=40;
constexpr unsigned cpuDomain[8]={0,0,3,3,3,1,1,2},counts[4]={2,2,1,3};
// Recovery exposes X4's top four EPSS rows in scaling_boost_frequencies,
// separately from scaling_available_frequencies. boost=1 and cpuinfo_max_freq
// confirm 3302400 kHz; no frequency or voltage is synthesized here.
constexpr uint32_t caps[4]={2265600,2956800,3302400,3148800};
constexpr uint32_t minima[4]={364800,499200,480000,499200};
struct Domain {
 IOMemoryMap *map;uintptr_t va;uint32_t khz[rows];uint8_t index[rows];
 unsigned n,cur,low,load,changes,readback,bad,initial;uint32_t state;
};
static Domain d[domains];
static Domain l3;
static bool l3Ok;
static bool started;
static unsigned enabled;
struct History {
 uint64_t upMs,us,boostUs,frameUs,maxTickUs;
 uint32_t core[8],request[4],stateMin[4],stateMax[4],throttled[4],changes[4];
};
static History history[48];
static unsigned historyCount;
// Keep the latest complete interval separately from the bounded boot history.
// Late interaction/thermal samples must survive message-ring wrap and the
// first 240 seconds. One writer publishes atomically; snapshots never read HW.
struct LatestWindow {uint32_t sequence;uint64_t values[33];};
static LatestWindow latest;
static uint32_t read(Domain&w,unsigned off){return *(volatile uint32_t*)(w.va+off);}
static bool init(unsigned id){
 auto&w=d[id];auto*m=IODeviceMemory::withRange(0x17d91000ULL+id*0x1000,0x1000);
 w.map=m?m->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;if(m)m->release();
 w.va=w.map?w.map->getVirtualAddress():0;
 if(!w.va || !(read(w,0)&1))return false;
 uint32_t prev=0;
 for(unsigned i=0;i<rows;i++){
  uint32_t raw=read(w,0x100+i*4),src=raw>>30,khz=(raw&255)*19200;
  if(!src || khz<minima[id] || khz>4000000)return false;
  if(i && khz==prev)break;
  if(i && khz<prev)return false;prev=khz;
  if(khz>caps[id])continue;
  w.khz[w.n]=khz;w.index[w.n++]=i;
 }
 if(w.n<2 || w.khz[0]!=minima[id] || w.khz[w.n-1]!=caps[id])return false;
 w.initial=read(w,0x320);if(w.initial>=rows)return false;w.cur=w.n-1;
 for(unsigned i=0;i<w.n;i++)if(w.index[i]==w.initial)w.cur=i;
 IOLog("MEIZU21 CPU DVFS INIT: domain=%u cpus=%u rows=%u cap-kHz=%u initial-index=%u initial-request-kHz=%u control=%x; factory LUT, EPSS voltage control preserved\n",id,counts[id],w.n,caps[id],w.initial,(read(w,0x100+w.initial*4)&255)*19200,read(w,0xb0));
 return true;
}
static bool vote(unsigned id,unsigned at){
 auto&w=d[id];if(at>=w.n || !(read(w,0)&1))return false;
 unsigned n=(read(w,0xb0)&1)?counts[id]:1;
 for(unsigned c=0;c<n;c++)*(volatile uint32_t*)(w.va+0x320+c*4)=w.index[at];
 __asm__ volatile("dsb sy" ::: "memory");
 for(unsigned c=0;c<n;c++)if(read(w,0x320+c*4)!=w.index[at])return false;
 w.cur=at;++w.changes;return true;
}
/* SM8650 EPSS L3 cache frequency domain at 0x17d90000 (vote register 0x90, LUT at 0x100). */
static void initL3(void){
 auto*m=IODeviceMemory::withRange(0x17d90000ULL,0x1000);
 l3.map=m?m->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;if(m)m->release();
 l3.va=l3.map?l3.map->getVirtualAddress():0;
 if(!l3.va || !(read(l3,0)&1))return;
 uint32_t prev=0;
 for(unsigned i=0;i<rows;i++){
  uint32_t raw=read(l3,0x100+i*4),khz=(raw>>30)?(raw&255)*19200:300000;
  if(i && khz==prev)break;
  if(i && khz<prev)return;
  prev=khz;l3.khz[l3.n]=khz;l3.index[l3.n++]=i;
 }
 if(l3.n>=2){l3Ok=true;l3.cur=l3.n-1;IOLog("MEIZU21 L3 DVFS INIT: rows=%u min-kHz=%u max-kHz=%u\n",l3.n,l3.khz[0],l3.khz[l3.n-1]);}
}
static void voteL3(unsigned at){
 if(!l3Ok || at>=l3.n || at==l3.cur)return;
 *(volatile uint32_t*)(l3.va+0x90)=l3.index[at];
 __asm__ volatile("dsb sy" ::: "memory");
 if((read(l3,0x90)&0xffu)!=l3.index[at]){l3Ok=false;IOLog("MEIZU21 L3 DVFS FAIL: readback mismatch, disabled\n");return;}
 l3.cur=at;++l3.changes;
}
/* D285: the three kernel threads that used the most CPU since the previous report */
extern "C" {extern uint64_t meizu21_smp_timer_irqs[8],meizu21_smp_ipi_irqs[8],meizu21_irq_spi[8],meizu21_irq_ticks[8];extern uint32_t meizu21_spi_hist[1024];}
extern "C" void meizu21_kernel_threads(void (*cb)(uint64_t,const char*,uint64_t,void*),void *arg);
struct MzKtd{uint64_t id,last,d;char name[24];};static uint64_t gKtTopId0;
extern "C" {extern volatile uint64_t meizu21_watch_tid;extern uint64_t meizu21_watch_pc[32];extern volatile uint32_t meizu21_watch_n;}
extern "C" {extern void *volatile meizu21_utask;extern uint64_t meizu21_upc[256];extern uint64_t meizu21_ubt[256][4];extern uint64_t meizu21_gmu_stat[4];extern volatile uint32_t meizu21_upc_n;task_t sweet_task_named(const char *);int sweet_where_task(task_t,uint64_t,char *,int,uint64_t *);}
/* D294: backboardd's interrupted pcs since the previous report, grouped by mapped file (top 6, with up to 6 offsets of the top file), kernel pcs apart */
static void meizuUserReport(void){
 task_t t=sweet_task_named("backboardd");if(!t){meizu21_utask=nullptr;return;}
 static uint64_t smp[256];const uint32_t n=__atomic_exchange_n(&meizu21_upc_n,0u,__ATOMIC_RELAXED);const unsigned m=n<256?n:256;
 for(unsigned i=0;i<m;i++)smp[i]=meizu21_upc[i];
 meizu21_utask=(void*)t;
 struct F{char f[28];unsigned c;uint64_t off[6];unsigned no;};static F fs[10];unsigned nf=0,kern=0,unk=0;uint64_t kpc[6];unsigned nk=0;
 struct KB{uint64_t a[5];unsigned c;};static KB kb[24];unsigned nkb=0;static uint64_t bts[256][4];for(unsigned i=0;i<m;i++)for(unsigned d=0;d<4;d++)bts[i][d]=meizu21_ubt[i][d];
 for(unsigned i=0;i<m;i++){const uint64_t a=smp[i];
  if(a>=0xfffffe0000000000ull){++kern;if(nk<6)kpc[nk++]=a;{unsigned j=0;for(;j<nkb;j++)if(kb[j].a[0]==a&&kb[j].a[1]==bts[i][0]&&kb[j].a[2]==bts[i][1]&&kb[j].a[3]==bts[i][2]&&kb[j].a[4]==bts[i][3])break;if(j==nkb&&nkb<24){kb[nkb].a[0]=a;for(unsigned d=0;d<4;d++)kb[nkb].a[d+1]=bts[i][d];kb[nkb].c=0;++nkb;}if(j<nkb)++kb[j].c;}continue;}
  char f[28];uint64_t off=0;if(!sweet_where_task(t,a,f,sizeof f,&off)){++unk;continue;}
  unsigned j=0;for(;j<nf && strcmp(fs[j].f,f);j++){}
  if(j==nf){if(nf==10){++unk;continue;}strlcpy(fs[nf].f,f,sizeof fs[nf].f);fs[nf].c=0;fs[nf].no=0;++nf;}
  ++fs[j].c;if(fs[j].no<6)fs[j].off[fs[j].no++]=off;}
 char l[420];unsigned u=0;unsigned top=0;
 for(unsigned k=0;k<6;k++){unsigned b=99,c=0;for(unsigned j=0;j<nf;j++)if(fs[j].c>c){c=fs[j].c;b=j;}if(b==99)break;if(!k)top=b;
  if(u+40<sizeof l)u+=(unsigned)snprintf(l+u,sizeof l-u," %s:%u",fs[b].f,c);fs[b].c=0;}
 l[u]=0;IOLog("MEIZU21 UPROF backboardd samples=%u kernel=%u unknown=%u files:%s\n",n,kern,unk,u?l:" -");
 if(nf){char o[200];unsigned v=0;for(unsigned i=0;i<fs[top].no;i++)if(v+20<sizeof o)v+=(unsigned)snprintf(o+v,sizeof o-v," %llx",(unsigned long long)fs[top].off[i]);o[v]=0;
  char kk[160];unsigned w=0;for(unsigned i=0;i<nk;i++)if(w+20<sizeof kk)w+=(unsigned)snprintf(kk+w,sizeof kk-w," %llx",(unsigned long long)kpc[i]);kk[w]=0;
  IOLog("MEIZU21 UPROF top %s offsets:%s | kernel pcs:%s\n",fs[top].f,o,w?kk:" -");}
 for(unsigned k=0;k<8;k++){unsigned b=99,c=0;for(unsigned j=0;j<nkb;j++)if(kb[j].c>c){c=kb[j].c;b=j;}if(b==99)break;
  IOLog("MEIZU21 UKBT n=%u pc=%llx lr=%llx f1=%llx f2=%llx f3=%llx\n",c,(unsigned long long)kb[b].a[0],(unsigned long long)kb[b].a[1],(unsigned long long)kb[b].a[2],(unsigned long long)kb[b].a[3],(unsigned long long)kb[b].a[4]);kb[b].c=0;}
 {static uint64_t last[4];uint64_t cur[4],ns=0;for(unsigned i=0;i<4;i++){cur[i]=meizu21_gmu_stat[i];}absolutetime_to_nanoseconds(cur[1]-last[1],&ns);absolutetime_to_nanoseconds(cur[3]-last[3],&ns);
  uint64_t pn=0,gn=0;absolutetime_to_nanoseconds(cur[1]-last[1],&pn);absolutetime_to_nanoseconds(cur[3]-last[3],&gn);
  IOLog("MEIZU21 GMUSTAT power calls=%llu us=%llu | guard calls=%llu us=%llu\n",cur[0]-last[0],pn/1000,cur[2]-last[2],gn/1000);for(unsigned i=0;i<4;i++)last[i]=cur[i];}
 task_deallocate(t);
}static MzKtd gKtd[192];static unsigned gKtdN;
static void meizuKtdCb(uint64_t id,const char *name,uint64_t us,void *){
 if(name && !strncmp(name,"idle",4))return;
 for(unsigned i=0;i<gKtdN;i++)if(gKtd[i].id==id){gKtd[i].d=us>gKtd[i].last?us-gKtd[i].last:0;gKtd[i].last=us;return;}
 if(gKtdN<192){MzKtd &k=gKtd[gKtdN++];k.id=id;k.last=us;k.d=0;strlcpy(k.name,name&&*name?name:"?",sizeof k.name);}
}
static void meizuKtReport(void){
 meizu21_kernel_threads(meizuKtdCb,nullptr);char l[200];unsigned u=0;
 for(unsigned k=0;k<4;k++){unsigned b=0;uint64_t m=0;for(unsigned i=0;i<gKtdN;i++)if(gKtd[i].d>m){m=gKtd[i].d;b=i;}
  if(!m)break;if(!k)gKtTopId0=gKtd[b].id;if(u+44<sizeof l)u+=(unsigned)snprintf(l+u,sizeof l-u," %s#%llu:%llums",gKtd[b].name,(unsigned long long)(gKtd[b].id&0xffffff),(unsigned long long)(m/1000));gKtd[b].d=0;}
 l[u]=0;IOLog("MEIZU21 KTHREADS top:%s\n",u?l:" -");
 {/* D288: interrupted pc/lr samples of the thread watched in the previous window, then watch the current top thread */
  char w[600];unsigned v=0;const uint32_t n=__atomic_load_n(&meizu21_watch_n,__ATOMIC_RELAXED);
  for(unsigned i=0;i<16 && i*64<n;i++)if(v+40<sizeof w)v+=(unsigned)snprintf(w+v,sizeof w-v," %llx/%llx",(unsigned long long)meizu21_watch_pc[i*2],(unsigned long long)meizu21_watch_pc[i*2+1]);
  w[v]=0;if(meizu21_watch_tid)IOLog("MEIZU21 KTHREAD %llu interrupted %u times, pc/lr:%s\n",(unsigned long long)meizu21_watch_tid,n,v?w:" -");
  unsigned b=0;uint64_t m=0;for(unsigned i=0;i<gKtdN;i++)if(gKtd[i].last && gKtd[i].id==gKtTopId0)b=i,m=1;
  __atomic_store_n(&meizu21_watch_n,0u,__ATOMIC_RELAXED);memset(meizu21_watch_pc,0,sizeof meizu21_watch_pc);meizu21_watch_tid=m?gKtd[b].id:gKtTopId0;}
}
static void worker(void*,wait_result_t){
 thread_set_thread_name(current_thread(),"meizu21-cpu-dvfs");
 uint64_t last=mach_absolute_time(),idle[8]={},report=last,boost=0,frameTicks=0,frameUntil=0;
 uint64_t submits=meizu21_gpu_submit_activity(),sumUs=0,boostUs=0,frameUs=0,maxTickUs=0;
 uint64_t coreUs[8]={},requestUs[4]={};
 unsigned recent=0,sequence=0,quiet[4]={},stateMin[4]={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX},stateMax[4]={},throttled[4]={},changes[4]={};
 nanoseconds_to_absolutetime(1000000000,&boost);
 nanoseconds_to_absolutetime(300000000,&frameTicks);
 for(unsigned c=0;c<8;c++)idle[c]=meizu21_cpu_idle_mach(c);
 for(;;){
  IOSleep(__atomic_load_n(&meizu21_display_off,__ATOMIC_RELAXED)?500:20);uint64_t now=mach_absolute_time(),dt=now-last;last=now;
  if(!dt)continue;unsigned busy[4]={};uint64_t dtNs=0;absolutetime_to_nanoseconds(dt,&dtNs);uint64_t us=dtNs/1000;
  sumUs+=us;if(us>maxTickUs)maxTickUs=us;
  uint64_t nextSubmits=meizu21_gpu_submit_activity();recent=((recent<<1)|(nextSubmits!=submits))&15;submits=nextSubmits;
  if(__builtin_popcount(recent)>=2)frameUntil=now+frameTicks;
  bool framing=now<frameUntil;
  const bool screenOff=__atomic_load_n(&meizu21_display_off,__ATOMIC_RELAXED)!=0;
  if(screenOff)meizu21_off_stat[4]+=us;
  unsigned coreSum=0,coreMax=0;
  for(unsigned c=0;c<8;c++){
   uint64_t v=meizu21_cpu_idle_mach(c),old=idle[c];idle[c]=v;
   if(v==UINT64_MAX || old==UINT64_MAX || v<old)continue;
   uint64_t di=v-old;unsigned b=di>=dt?0:(unsigned)((dt-di)*1000/dt);
   coreUs[c]+=uint64_t(b)*us;
   if(screenOff)meizu21_off_stat[3]+=uint64_t(b)*us;
   if(screenOff && c<8)meizu21_off_core[c]+=uint64_t(b)*us;
   if(b>busy[cpuDomain[c]])busy[cpuDomain[c]]=b;
   coreSum+=b;if(b>coreMax)coreMax=b;
  }
  meizu21_cpu_busy_permille[0]=coreMax;meizu21_cpu_busy_permille[1]=coreSum/8;
  uint64_t touch=meizu21_dvfs_touch_time();bool boosted=touch && now>=touch && now-touch<boost;
  if(boosted)boostUs+=us;if(framing)frameUs+=us;
  for(unsigned id=0;id<domains;id++){
   auto&w=d[id];if(w.bad)continue;
   w.load=busy[id];w.state=read(w,0x20);uint32_t state=(w.state&255)*19200;
   requestUs[id]+=uint64_t(w.khz[w.cur])*us;
   if(state<stateMin[id])stateMin[id]=state;if(state>stateMax[id])stateMax[id]=state;
   if(w.load>=500 && state && uint64_t(state)*5<uint64_t(w.khz[w.cur])*4)++throttled[id];
   unsigned floor=meizu21DvfsInteractiveFloor(w.khz,w.n,w.load,id!=0,boosted,framing,&quiet[id]);
   unsigned at=meizu21DvfsChoose(w.khz,w.n,w.cur,w.load,floor,&w.low);
   /* Cap touch-only boost spikes on performance domains when actual CPU load is moderate (<75%). */
   if(id!=0 && boosted && w.load<750 && meizu21_dvfs_touch_cap_pct<100){
    unsigned tcap=0;while(tcap+1<w.n && (uint64_t)w.khz[tcap+1]*100<=(uint64_t)w.khz[w.n-1]*meizu21_dvfs_touch_cap_pct)++tcap;
    if(at>tcap)at=tcap;
   }
   unsigned thermal=meizu21_thermal_cpu_cap(id);if(!thermal)thermal=1;
   if(at>=thermal){at=thermal-1;w.low=0;}
   if(screenOff){at=0;w.low=0;} /* screen off: lowest frequency of every domain */
   if(at!=w.cur && !vote(id,at)){w.bad=1;IOLog("MEIZU21 CPU DVFS FAIL: domain=%u request/readback mismatch; domain writes disabled\n",id);}
   w.readback=read(w,0x320);w.state=read(w,0x20);
  }
  if(l3Ok){
   const unsigned ddrCap=meizu21_thermal_ddr_cap();
   unsigned l3At=0;
   if(!screenOff){
    if(coreMax>=750 || framing)l3At=l3.n-1;
    else if(boosted || coreMax>=300)l3At=l3.n/2;
    else l3At=l3.n>3?1:0;
    if(ddrCap<4u){const unsigned lim=(l3.n*ddrCap)/4u;if(l3At>=lim)l3At=lim?lim-1:0;}
   }
   voteL3(l3At);
  }
  uint64_t ns=0;absolutetime_to_nanoseconds(now-report,&ns);
  if(ns>=5000000000ULL && !(screenOff && meizu21_off_since_ms()>10000)){report=now; /* D442 */
   if(sumUs){
    uint64_t upNs=0;absolutetime_to_nanoseconds(now,&upNs);
    uint64_t values[33]={upNs/1000000,sumUs,boostUs,frameUs,maxTickUs};
    for(unsigned c=0;c<8;c++)values[5+c]=coreUs[c]/sumUs;
    for(unsigned id=0;id<domains;id++){
     values[13+id]=requestUs[id]/sumUs;values[17+id]=stateMin[id];values[21+id]=stateMax[id];
     values[25+id]=throttled[id];values[29+id]=d[id].changes-changes[id];
    }
    __atomic_store_n(&latest.sequence,0u,__ATOMIC_RELEASE);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    for(unsigned i=0;i<33;i++)__atomic_store_n(&latest.values[i],values[i],__ATOMIC_RELAXED);
    if(!++sequence)++sequence;
    __atomic_store_n(&latest.sequence,sequence,__ATOMIC_RELEASE);
   }
   unsigned count=__atomic_load_n(&historyCount,__ATOMIC_RELAXED);
   if(count<48 && sumUs){auto&h=history[count];uint64_t upNs=0;absolutetime_to_nanoseconds(now,&upNs);
    h.upMs=upNs/1000000;h.us=sumUs;h.boostUs=boostUs;h.frameUs=frameUs;h.maxTickUs=maxTickUs;
    for(unsigned c=0;c<8;c++)h.core[c]=(uint32_t)(coreUs[c]/sumUs);
    for(unsigned id=0;id<domains;id++){auto&w=d[id];h.request[id]=(uint32_t)(requestUs[id]/sumUs);h.stateMin[id]=stateMin[id];h.stateMax[id]=stateMax[id];h.throttled[id]=throttled[id];h.changes[id]=w.changes-changes[id];}
    __atomic_store_n(&historyCount,count+1,__ATOMIC_RELEASE);
   }
   {/* D285: CPU7 was 80% busy while all processes together used 0.4 cores: per-core busy, interrupt rates and time in interrupts, the busiest SPIs and kernel threads */
    static uint64_t pt[8],pi[8],ps[8],pk[8];static uint32_t ph[1024];char l[400];unsigned u=0;
    for(unsigned c=0;c<8;c++){const uint64_t t=__atomic_load_n(&meizu21_smp_timer_irqs[c],__ATOMIC_RELAXED),i=__atomic_load_n(&meizu21_smp_ipi_irqs[c],__ATOMIC_RELAXED),sp=__atomic_load_n(&meizu21_irq_spi[c],__ATOMIC_RELAXED),k=__atomic_load_n(&meizu21_irq_ticks[c],__ATOMIC_RELAXED);
     uint64_t kns=0;absolutetime_to_nanoseconds(k-pk[c],&kns);const unsigned busy=sumUs?(unsigned)(coreUs[c]/sumUs):0,irqPm=sumUs?(unsigned)(kns/1000*1000/sumUs):0;
     if(u+48<sizeof l)u+=(unsigned)snprintf(l+u,sizeof l-u," c%u:b%u t%llu i%llu s%llu q%u",c,busy,(unsigned long long)(t-pt[c]),(unsigned long long)(i-pi[c]),(unsigned long long)(sp-ps[c]),irqPm);
     pt[c]=t;pi[c]=i;ps[c]=sp;pk[c]=k;}
    IOLog("MEIZU21 IRQ: %llu ms; busy permille b, timer t, IPI i, SPI s, permille in IRQ q:%s\n",(unsigned long long)(sumUs/1000),l);
    unsigned top[4]={0,0,0,0};uint32_t topN[4]={0,0,0,0};
    for(unsigned id=16;id<1024;id++){const uint32_t v=__atomic_load_n(&meizu21_spi_hist[id],__ATOMIC_RELAXED),dv=v-ph[id];ph[id]=v;
     for(unsigned k=0;k<4;k++)if(dv>topN[k]){for(unsigned m=3;m>k;m--){topN[m]=topN[m-1];top[m]=top[m-1];}topN[k]=dv;top[k]=id;break;}}
    IOLog("MEIZU21 IRQ top SPI: %u:%u %u:%u %u:%u %u:%u\n",top[0],topN[0],top[1],topN[1],top[2],topN[2],top[3],topN[3]);
    meizuKtReport();meizuUserReport();}
   sumUs=boostUs=frameUs=maxTickUs=0;for(auto&c:coreUs)c=0;
   for(unsigned id=0;id<domains;id++){requestUs[id]=0;stateMin[id]=UINT32_MAX;stateMax[id]=throttled[id]=0;changes[id]=d[id].changes;}
   for(unsigned id=0;id<domains;id++){auto&w=d[id];IOLog("MEIZU21 CPU DVFS: d=%u req-kHz=%u read-index=%u state-kHz=%u load-permille=%u changes=%u bad=%u touch-boost=%u; domain-state hardware sample, not cycle measurement\n",id,w.khz[w.cur],w.readback,(w.state&255)*19200,w.load,w.changes,w.bad,boosted);}
  }
 }
}
static void start(){
 if(started)return;started=true;PE_parse_boot_argn("meizu21_dvfs",&enabled,sizeof(enabled));
 {int cf=50;if(PE_parse_boot_argn("m21cf",&cf,sizeof(cf)) && cf>=20 && cf<=100)meizu21_dvfs_frame_pct=(uint32_t)cf;}
 {int tc=80;if(PE_parse_boot_argn("m21tcap",&tc,sizeof(tc)) && tc>=40 && tc<=100)meizu21_dvfs_touch_cap_pct=(uint32_t)tc;}
 if(!(enabled&1))return;
 for(unsigned id=0;id<domains;id++)if(!init(id)){IOLog("MEIZU21 CPU DVFS: domain=%u factory validation refused; no frequency writes\n",id);return;}
 initL3();
 for(unsigned id=0;id<domains;id++)meizu21_thermal_cpu_levels(id,d[id].n);
 meizu21_thermal_start();
 for(unsigned id=0;id<domains;id++)if(!vote(id,0)){IOLog("MEIZU21 CPU DVFS: initial readback refused domain=%u\n",id);return;}
 thread_t t;if(kernel_thread_start(worker,nullptr,&t)==KERN_SUCCESS)thread_deallocate(t);
}
}
extern "C" unsigned meizu21_cpu_dvfs_snapshot(char *out,unsigned capacity){
 if(!out || !capacity)return 0;out[0]=0;unsigned used=0;
 auto append=[&](const char *format,auto... args){
  if(used>=capacity-1)return;
  int n=snprintf(out+used,capacity-used,format,args...);
  if(n>0 && (unsigned)n<capacity-used)used+=(unsigned)n;
  else out[used]=0; // never leave a partial diagnostic row
 };
 auto &s=Meizu21CpuDvfs::latest;uint64_t v[33];
 uint32_t sequence=__atomic_load_n(&s.sequence,__ATOMIC_ACQUIRE);
 if(!sequence){append("%s","MEIZU21 CPU SNAPSHOT: pending\n");return used;}
 for(unsigned i=0;i<33;i++)v[i]=__atomic_load_n(&s.values[i],__ATOMIC_RELAXED);
 __atomic_thread_fence(__ATOMIC_ACQUIRE);
 if(sequence!=__atomic_load_n(&s.sequence,__ATOMIC_ACQUIRE)){
  append("%s","MEIZU21 CPU SNAPSHOT: raced; interval omitted\n");return used;
 }
 append("MEIZU21 CPU SNAPSHOT: n=%u up-ms=%llu span-us=%llu touch-us=%llu frame-us=%llu max-tick-us=%llu; last complete interval, not power measurement\n",sequence,v[0],v[1],v[2],v[3],v[4]);
 append("MEIZU21 CPU LOAD: core-permille=%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",v[5],v[6],v[7],v[8],v[9],v[10],v[11],v[12]);
 for(unsigned id=0;id<4;id++)append("MEIZU21 CPU DOMAIN: id=%u mean-request-kHz=%llu state-min=%llu state-max=%llu throttle-samples=%llu changes=%llu\n",id,v[13+id],v[17+id],v[21+id],v[25+id],v[29+id]);
 return used;
}
/* Read-only: what frequency does each performance domain currently REQUEST? No writes, no governor needed, works with
 * houji_dvfs off (the phone builds leave it off, so nothing else ever looks). Same registers the governor's init() reads:
 * 0x0 bit0 enable, 0x20 state, 0xb0 per-core flag, 0x320 desired LUT index (one word per core when 0xb0 bit0 is set),
 * and the LUT entry at 0x100 + 4*index (kHz = (entry & 255) * 19200). Requested is not measured: a thermal or hardware
 * limit can hold the cluster lower, which is why page 3 also carries a spin test. One mapping per call, released again. */
extern "C" unsigned meizu21_cpu_freq_probe(char *out,unsigned capacity){
 using namespace Meizu21CpuDvfs;
 if(!out || !capacity)return 0;out[0]=0;unsigned used=0;
 auto append=[&](const char *format,auto... args){
  if(used>=capacity-1)return;
  int n=snprintf(out+used,capacity-used,format,args...);
  if(n>0 && (unsigned)n<capacity-used)used+=(unsigned)n;
  else out[used]=0;
 };
 for(unsigned id=0;id<domains;id++){
  auto *m=IODeviceMemory::withRange(0x17d91000ULL+id*0x1000,0x1000);
  IOMemoryMap *map=m?m->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;if(m)m->release();
  const uintptr_t va=map?map->getVirtualAddress():0;
  if(!va){append("CPUF d%u not mapped\n",id);if(map)map->release();continue;}
  auto rd=[&](unsigned off){return *(volatile uint32_t*)(va+off);};
  const uint32_t control=rd(0),state=rd(0x20),flag=rd(0xb0);
  if(!(control&1)){append("CPUF d%u disabled control=%x\n",id,control);map->release();continue;}
  const unsigned cores=(flag&1)?counts[id]:1;
  char list[64]={};unsigned at=0;
  for(unsigned c=0;c<cores && at+14<sizeof list;c++){
   const uint32_t index=rd(0x320+c*4);
   const unsigned mhz=index<rows?((rd(0x100+index*4)&255)*19200)/1000:0;
   at+=(unsigned)snprintf(list+at,sizeof list-at,"%s%u",c?",":"",mhz);
  }
  append("CPUF d%u cpus=%u cap=%uMHz requested MHz=%s state=%x\n",id,counts[id],caps[id]/1000,list,state);
  map->release();
 }
 return used;
}
extern "C" void meizu21_cpu_dvfs_history_report(void){
 using namespace Meizu21CpuDvfs;
 unsigned count=__atomic_load_n(&historyCount,__ATOMIC_ACQUIRE);if(count>48)count=48;
 for(unsigned i=0;i<count;i++){const auto&h=history[i];
  IOLog("MEIZU21 CPU WINDOW: up-ms=%llu span-ms=%llu core-permille=%u,%u,%u,%u,%u,%u,%u,%u mean-req-kHz=%u,%u,%u,%u state-min=%u,%u,%u,%u state-max=%u,%u,%u,%u throttle=%u,%u,%u,%u changes=%u,%u,%u,%u touch-ms=%llu frame-ms=%llu max-tick-us=%llu\n",h.upMs,h.us/1000,h.core[0],h.core[1],h.core[2],h.core[3],h.core[4],h.core[5],h.core[6],h.core[7],h.request[0],h.request[1],h.request[2],h.request[3],h.stateMin[0],h.stateMin[1],h.stateMin[2],h.stateMin[3],h.stateMax[0],h.stateMax[1],h.stateMax[2],h.stateMax[3],h.throttled[0],h.throttled[1],h.throttled[2],h.throttled[3],h.changes[0],h.changes[1],h.changes[2],h.changes[3],h.boostUs/1000,h.frameUs/1000,h.maxTickUs);
 }
}
