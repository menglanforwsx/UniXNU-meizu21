/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Read-only TSENS v2 monitoring for SM8650 / Meizu 21 (M2461).
 * The three TM/SROT windows (0xc228000/0xc229000/0xc22a000; SROT 0xc222000..0xc224000),
 * sensor assignments, and passive trips are verified against M2461 Flyme 12.6 DTS
 * (a934734/meizu21-kernel dt/m2461-flyme12.6-v2.dts):
 *   group 0: bank 1 s=4..5   cpu-0-0/1 (A520, DTS trip 110 C, sw cap 95 C)
 *   group 1: bank 0 s=11..14 cpu-1-0/1 (A720x2, DTS trip 108 C, sw cap 95 C)
 *   group 2: bank 1 s=1..3   cpu-1-2   (X4, DTS trip 108 C, sw cap 95 C)
 *   group 3: bank 0 s=5..10  cpu-2-0..2(A720x3, DTS trip 108 C, sw cap 95 C)
 *   group 4: bank 2 s=1..8   gpuss-0..7(GPU, DTS trip 95 C / 5 C hyst)
 *   group 5: bank 1 s=13     ddr       (DDR, DTS trip 90 C / 5 C hyst)
 *   group 6: bank 0 s=1..4   cpuss-0..3(CPUSS, DTS trip 115 C, sw cap 95 C)
 */
#include <IOKit/IOMemoryDescriptor.h>
#include "Meizu21ThermalPolicy.h"
extern "C" volatile uint32_t meizu21_display_off;
namespace Meizu21Thermal {
constexpr unsigned kGroups = 7;
static IOMemoryMap *maps[3];
static uintptr_t bases[3];
static uint32_t srotEnabled[3];
struct Group {
    unsigned bank, mask, levels, cap; int trip, hyst, emerg, temperature; bool valid; Meizu21ThermalPolicy policy;
    unsigned samples, invalid, hot, retries, invalidMask, invalidRaw, peak, maxReads;
};
// M2461 EPSS domains: A520(0,1), A720(5,6), X4(7), A720(2,3,4), GPU, DDR, CPUSS.
static Group groups[kGroups] = {
    {1,0x0030,0, 1,950,50,1100,0,false,{}},
    {0,0x7800,0, 1,950,50,1080,0,false,{}},
    {1,0x000e,0, 1,950,50,1080,0,false,{}},
    {0,0x07e0,0, 1,950,50,1080,0,false,{}},
    {2,0x01fe,12,1,950,50,1150,0,false,{}},
    {1,0x2000,4, 4,900,50,1150,0,false,{}},
    {0,0x001e,4, 4,950,50,1150,0,false,{}},
};
static uint32_t started;
static uint64_t nowUs() {
    uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time(),&ns);return ns/1000;
}
static bool temperature(Group &g, int *out) {
    if (!bases[g.bank]) return false;
    int hottest=-400;const uint64_t deadline=nowUs()+20000;
    const uint32_t enMask = srotEnabled[g.bank];
    unsigned seen = 0;
    for(unsigned s=0;s<16;++s) if(g.mask&(1u<<s)) {
        if (enMask && !(enMask & (1u << (s + 3u)))) continue;
        int t=0;unsigned waits=0;Meizu21TsensSample sample={};
        auto read=[&](){uint32_t raw=*(volatile uint32_t *)(bases[g.bank]+0xa0+4*s);
            __asm__ volatile("dmb oshld" ::: "memory");return raw;};
        auto pause=[&](){if(++waits<=32)IODelay(1);else IOSleep(1);};
        bool valid=meizu21TsensRead(read,nowUs,pause,deadline,&t,&sample);
        if(sample.reads>1)__atomic_fetch_add(&g.retries,1u,__ATOMIC_RELAXED);
        if(sample.reads>__atomic_load_n(&g.maxReads,__ATOMIC_RELAXED))
            __atomic_store_n(&g.maxReads,sample.reads,__ATOMIC_RELAXED);
        // An incomplete group cannot certify the hottest junction.
        if(!valid) {
            __atomic_fetch_or(&g.invalidMask,1u<<s,__ATOMIC_RELAXED);
            __atomic_store_n(&g.invalidRaw,sample.raw,__ATOMIC_RELAXED);return false;
        }
        ++seen;
        if(t>hottest) hottest=t;
    }
    if (!seen) return false;
    *out=hottest;return true;
}
static void worker(void *,wait_result_t) {
    thread_set_thread_name(current_thread(),"meizu21-thermal");
    for(unsigned bank=0;bank<3;++bank) {
        IODeviceMemory *m=IODeviceMemory::withRange(0xc228000ULL+bank*0x1000,0x1000);
        maps[bank]=m?m->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;
        if(m)m->release();
        bases[bank]=maps[bank]?maps[bank]->getVirtualAddress():0;
        IODeviceMemory *sm=IODeviceMemory::withRange(0xc222000ULL+bank*0x1000,0x1000);
        IOMemoryMap *smap=sm?sm->map(kIOMapAnywhere|kIOMapInhibitCache):nullptr;
        if(sm)sm->release();
        if(smap){
            srotEnabled[bank]=*(volatile uint32_t *)(smap->getVirtualAddress()+0x4);
            __asm__ volatile("dmb oshld" ::: "memory");
            smap->release();
        }
    }
    for(unsigned sample=0;;++sample) {
        const bool screenOff = __atomic_load_n(&meizu21_display_off, __ATOMIC_RELAXED) != 0;
        for(unsigned i=0;i<kGroups;++i) {
            auto &g=groups[i];int t=0;bool ok=temperature(g,&t);
            unsigned levels=__atomic_load_n(&g.levels,__ATOMIC_ACQUIRE);
            if(!levels)continue;
            __atomic_fetch_add(&g.samples,1u,__ATOMIC_RELAXED);
            if(!ok)__atomic_fetch_add(&g.invalid,1u,__ATOMIC_RELAXED);
            if(ok && t>=g.trip)__atomic_fetch_add(&g.hot,1u,__ATOMIC_RELAXED);
            if(ok && t>0 && (unsigned)t>__atomic_load_n(&g.peak,__ATOMIC_RELAXED))
                __atomic_store_n(&g.peak,(unsigned)t,__ATOMIC_RELAXED);
            unsigned cap=meizu21ThermalChooseEx(&g.policy,levels,ok,t,g.trip,g.hyst,g.emerg);
            if(!sample || ok!=g.valid || cap!=g.cap || (!screenOff && sample%100==0))
                IOLog("MEIZU21 THERMAL: group=%u valid=%u deciC=%d cap=%u/%u; M2461 TSENS v2\n",i,ok,t,cap,levels);
            __atomic_store_n(&g.valid,ok,__ATOMIC_RELEASE);
            __atomic_store_n(&g.temperature,t,__ATOMIC_RELAXED);
            __atomic_store_n(&g.cap,cap,__ATOMIC_RELEASE);
        }
        IOSleep(screenOff ? 1000 : 100);
    }
}
static void start() {
    if(__atomic_exchange_n(&started,1u,__ATOMIC_ACQ_REL))return;
    thread_t t;
    if(kernel_thread_start(worker,nullptr,&t)==KERN_SUCCESS)thread_deallocate(t);
    else IOLog("MEIZU21 THERMAL: worker unavailable; CPU/GPU caps remain at lowest OPP\n");
}
}
extern "C" void meizu21_thermal_start(void) { Meizu21Thermal::start(); }
extern "C" void meizu21_thermal_cpu_levels(unsigned domain,unsigned levels) {
    if(domain<4 && levels)__atomic_store_n(&Meizu21Thermal::groups[domain].levels,levels,__ATOMIC_RELEASE);
}
extern "C" unsigned meizu21_thermal_cpu_cap(unsigned domain) {
    if(domain>=4)return 1;
    unsigned cap=__atomic_load_n(&Meizu21Thermal::groups[domain].cap,__ATOMIC_ACQUIRE);
    /* If DDR (group 5, 90 C M2461 trip) or CPUSS (group 6) is throttling, cap CPU headroom proportionally. */
    const unsigned ddrCap=__atomic_load_n(&Meizu21Thermal::groups[5].cap,__ATOMIC_ACQUIRE);
    const unsigned levels=__atomic_load_n(&Meizu21Thermal::groups[domain].levels,__ATOMIC_ACQUIRE);
    if(levels>1 && ddrCap<4u) {
        const unsigned scaled=(levels*ddrCap+3u)/4u;
        if(scaled<cap)cap=scaled?scaled:1u;
    }
    return cap;
}
extern "C" unsigned meizu21_thermal_ddr_cap(void) {
    return __atomic_load_n(&Meizu21Thermal::groups[5].cap,__ATOMIC_ACQUIRE);
}
extern "C" int meizu21_thermal_max_deciC(void) {   /* D243: hottest valid group */
    int m=0;for(unsigned i=0;i<Meizu21Thermal::kGroups;i++){auto &g=Meizu21Thermal::groups[i];if(__atomic_load_n(&g.valid,__ATOMIC_ACQUIRE)){int t=__atomic_load_n(&g.temperature,__ATOMIC_RELAXED);if(t>m)m=t;}}
    return m;
}
extern "C" unsigned meizu21_thermal_gpu_cap(void) {
    return __atomic_load_n(&Meizu21Thermal::groups[4].cap,__ATOMIC_ACQUIRE);
}
/* The kernel message ring can wrap before recovery. Preserve these cached
 * facts in the fixed snapshot prefix; no MMIO, locks or filesystem access.
 */
extern "C" unsigned meizu21_thermal_snapshot(char *out,unsigned capacity) {
    if(!out || !capacity)return 0;unsigned used=0;out[0]=0;
    for(unsigned i=0;i<Meizu21Thermal::kGroups && used<capacity-1;++i) {
        auto &g=Meizu21Thermal::groups[i];
        auto load=[](const unsigned *v){return __atomic_load_n(v,__ATOMIC_RELAXED);};
        int n=snprintf(out+used,capacity-used,
            "MEIZU21 THERMAL SNAPSHOT: group=%u valid=%u deciC=%d peak=%u cap=%u/%u samples=%u invalid=%u hot=%u retries=%u max-reads=%u invalid-mask=%x last-invalid=%x\n",
            i,__atomic_load_n(&g.valid,__ATOMIC_ACQUIRE),__atomic_load_n(&g.temperature,__ATOMIC_RELAXED),
            load(&g.peak),load(&g.cap),load(&g.levels),load(&g.samples),load(&g.invalid),load(&g.hot),
            load(&g.retries),load(&g.maxReads),load(&g.invalidMask),load(&g.invalidRaw));
        if(n>0)used+=(unsigned)n<capacity-used?(unsigned)n:capacity-used-1;
    }
    return used;
}
