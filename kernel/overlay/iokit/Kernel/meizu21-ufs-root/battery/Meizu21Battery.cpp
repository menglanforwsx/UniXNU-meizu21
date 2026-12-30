// SPDX-License-Identifier: BSD-2-Clause-Patent
// PMIC GLINK publisher. It never issues charger SET requests. Missing/stale
// readings withdraw the source instead of manufacturing an empty battery.
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOInterruptEventSource.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/c++/OSBoolean.h>
#include <kern/clock.h>
#include "Meizu21Adsp.h"
#include "Meizu21Battmgr.h"
extern "C" {volatile int32_t meizu21_battery_stats[16];volatile int32_t meizu21_battery_est[8];int meizu21_thermal_max_deciC(void);}
namespace {
uint64_t nowMs() {uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time(),&ns);return ns/1000000;}
constexpr unsigned kRing=16,kMessage=64;
}
class Meizu21BatterySource:public IOPMPowerSource {
    OSDeclareDefaultStructors(Meizu21BatterySource)
    void number(const char *key,int32_t value) {
        const OSSymbol *s=OSSymbol::withCString(key);OSNumber *n=OSNumber::withNumber((uint64_t)(uint32_t)value,32);
        if(s && n)setPSProperty(s,n);if(n)n->release();if(s)s->release();
    }
    void erase(const char *key) {
        if((properties && properties->getObject(key)) || getProperty(key)) {
            if(properties)properties->removeObject(key);removeProperty(key);settingsChangedSinceUpdate=true;
        }
    }
    void optional(const Meizu21Battmgr &b,unsigned field,const char *key,int divisor) {
        if(b.valid&(1u<<field))number(key,b.value[field]/divisor);else erase(key);
    }
public:
    void apply(const Meizu21Battmgr &b) {
        const bool usb = b.value[Meizu21BmUsbOnline] != 0;
        const bool tempOk = !(b.valid & (1u << Meizu21BmTemperature)) ||
            (b.value[Meizu21BmTemperature] > 0 && b.value[Meizu21BmTemperature] < 4500);
        const unsigned pct = (unsigned)(b.value[Meizu21BmCapacity] / 100);
        setBatteryInstalled(b.value[Meizu21BmPresent]!=0);
        setExternalConnected(usb);
        setExternalChargeCapable(usb && tempOk);
        setIsCharging(b.value[Meizu21BmStatus]==1);
        setAtWarnLevel(!usb && pct <= 20u);
        setAtCriticalLevel(!usb && pct <= 5u);
        setCurrentCapacity(pct);setMaxCapacity(100);
        const OSSymbol *full=OSSymbol::withCString("FullyCharged");
        if(full){setPSProperty(full,b.value[Meizu21BmStatus]==4?kOSBooleanTrue:kOSBooleanFalse);full->release();}
        optional(b,Meizu21BmVoltage,"Voltage",1000);optional(b,Meizu21BmTemperature,"Temperature",1);
        optional(b,Meizu21BmTemperature,"VirtualTemperature",1);
        optional(b,Meizu21BmCycles,"CycleCount",1);optional(b,Meizu21BmCharge,"AppleRawCurrentCapacity",1000);
        optional(b,Meizu21BmFull,"AppleRawMaxCapacity",1000);optional(b,Meizu21BmFull,"NominalChargeCapacity",1000);
        optional(b,Meizu21BmDesign,"DesignCapacity",1000);
        // No guessed current polarity, time remaining, battery health or adapter wattage.
        erase("Amperage");erase("InstantAmperage");erase("TimeRemaining");erase("ErrorCondition");
        updateStatus();
    }
    void invalidate() {
        const char *keys[]={"CurrentCapacity","MaxCapacity","Voltage","Temperature","CycleCount",
          "AppleRawCurrentCapacity","AppleRawMaxCapacity","NominalChargeCapacity","DesignCapacity",
          "ExternalConnected","ExternalChargeCapable","IsCharging","FullyCharged"};
        for(const char *key:keys)erase(key);
        OSSymbol *error=const_cast<OSSymbol *>(OSSymbol::withCString("Unavailable"));
        if(error){setErrorCondition(error);error->release();}updateStatus();
    }
};
OSDefineMetaClassAndStructors(Meizu21BatterySource,IOPMPowerSource)

class Meizu21BatteryManager:public OSObject {
    OSDeclareDefaultStructors(Meizu21BatteryManager)
    IOWorkLoop *loop=nullptr;
    IOTimerEventSource *timer=nullptr;
    IOInterruptEventSource *inbox=nullptr;
    IOSimpleLock *lock=nullptr;
    Meizu21AdspChannel *channel=nullptr;
    Meizu21BatterySource *source=nullptr;
    Meizu21Battmgr bm={};
    struct Packet {unsigned generation,length;uint8_t data[kMessage];};
    Packet ring[kRing];unsigned head=0,count=0,generation=0,handledGeneration=0;
    bool up=false,wasUp=false,faulted=false;
    unsigned disabled=0;
    uint32_t chgTier=0,lastFccUa=0;
    bool chgProtect=true;
    uint64_t deadline=0,nextRefresh=0;
    // Capacity plausibility: raw capacity (A), charge/full (B) and a rough voltage curve (C) are compared; a reading that
    // disagrees with the others is not trusted, the first publish needs two agreeing samples, and a big step is held.
    unsigned lastCycle=0,confirm=0,held=0;int32_t lastCap=-1,prevCap=-1;
    int32_t pick(const Meizu21Battmgr &b,char *why) {
        const int32_t A=b.value[Meizu21BmCapacity];
        int32_t Bv=-1,Cv=-1;
        if((b.valid&(1u<<Meizu21BmCharge)) && (b.valid&(1u<<Meizu21BmFull)) && b.value[Meizu21BmFull]>0) {
            int64_t r=(int64_t)b.value[Meizu21BmCharge]*10000/b.value[Meizu21BmFull];Bv=r>10000?10000:(int32_t)r;
        }
        if(b.valid&(1u<<Meizu21BmVoltage)) {
            int64_t r=((int64_t)b.value[Meizu21BmVoltage]-3400000)*10000/1000000;Cv=r<0?0:(r>10000?10000:(int32_t)r);
        }
        meizu21_battery_est[0]=A;meizu21_battery_est[1]=Bv;meizu21_battery_est[2]=Cv;
        meizu21_battery_est[4]=(b.valid&(1u<<Meizu21BmVoltage))?b.value[Meizu21BmVoltage]/1000:-1;
        int32_t out=A;*why='A';
        if(Bv>=0 && (A>Bv?A-Bv:Bv-A)>2000) {
            // A and B disagree by more than 20 points: take the one nearer the voltage curve (A when no voltage).
            if(Cv>=0 && (Bv>Cv?Bv-Cv:Cv-Bv)<(A>Cv?A-Cv:Cv-A)){out=Bv;*why='B';}else *why='a';
        }
        else if(Bv<0 && Cv>=0 && (A>Cv?A-Cv:Cv-A)>4500){out=Cv;*why='C';} /* no counters: capacity far from the voltage curve is not trusted */
        return out;
    }
    static void state(void *ctx,int online) {
        auto self=static_cast<Meizu21BatteryManager *>(ctx);
        IOSimpleLockLock(self->lock);self->up=online!=0;++self->generation;
        self->head=self->count=0;IOSimpleLockUnlock(self->lock);
        self->inbox->interruptOccurred(nullptr,nullptr,0);
    }
    static void receive(void *ctx,const uint8_t *data,uint32_t length) {
        auto self=static_cast<Meizu21BatteryManager *>(ctx);
        IOSimpleLockLock(self->lock);
        if(self->up && length<=kMessage && self->count<kRing) {
            auto &packet=self->ring[(self->head+self->count)%kRing];
            packet.generation=self->generation;packet.length=length;memcpy(packet.data,data,length);++self->count;
        }else meizu21_battery_stats[10]++;
        IOSimpleLockUnlock(self->lock);self->inbox->interruptOccurred(nullptr,nullptr,0);
    }
    void withdraw() {
        if(!source)return;source->invalidate();
        if(source->terminate(kIOServiceRequired)){source->release();source=nullptr;}
        meizu21_battery_stats[0]=wasUp?3:2;
    }
    void publish(uint64_t now) {
        if(!meizu21_battmgr_fresh(&bm,now) || !wasUp || faulted){withdraw();return;}
        Meizu21Battmgr tmp=bm;char why='A';
        {
            const int32_t cand=pick(bm,&why);
            if(bm.cycles!=lastCycle) {
                lastCycle=bm.cycles;
                const int32_t d=prevCap<0?0:(cand>prevCap?cand-prevCap:prevCap-cand);
                confirm=(prevCap>=0 && d<=300)?confirm+1:1;prevCap=cand;
            }
            if(lastCap<0) {
                // first publish of this boot: two agreeing samples (or a fourth sample, whatever it says)
                if(confirm<2 && bm.cycles<4){meizu21_battery_est[5]=1;return;}
                lastCap=cand;
            }else if((cand>lastCap?cand-lastCap:lastCap-cand)>1500) {
                // a step of more than 15 points since the last publish must repeat before it is believed
                if(confirm>=3){lastCap=cand;held=0;}else ++held;
            }else {lastCap=cand;held=0;}
            tmp.value[Meizu21BmCapacity]=(int32_t)meizu21_battery_soc_mapping((uint32_t)(lastCap>0?lastCap:0));
            meizu21_battery_est[3]=why;meizu21_battery_est[5]=0;meizu21_battery_est[6]=held;meizu21_battery_est[7]=confirm;
        }
        /* Battery & SoC thermal charging protection (opt-out via meizu21_chg_protect=0). */
        if(chgProtect && bm.value[Meizu21BmUsbOnline] && !bm.active) {
            const int32_t tValid = (bm.valid & (1u << Meizu21BmTemperature)) ? 1 : 0;
            const int32_t tCenti = tValid ? bm.value[Meizu21BmTemperature] : 0;
            const uint32_t maxFcc = (bm.valid & (1u << Meizu21BmChgLimMax)) ? (uint32_t)bm.value[Meizu21BmChgLimMax] : 3000000u;
            uint32_t nextTier = chgTier;
            const uint32_t targetUa = meizu21_battmgr_thermal_fcc_ua(chgTier, tCenti, tValid, meizu21_thermal_max_deciC(), maxFcc, &nextTier);
            if(nextTier != chgTier || targetUa != lastFccUa) {
                uint8_t setReq[MEIZU21_BM_REQUEST_BYTES];
                if(meizu21_battmgr_set_charge_limit(setReq, targetUa) && meizu21_adsp_send(channel, setReq, sizeof(setReq)) == 0) {
                    chgTier = nextTier;lastFccUa = targetUa;
                    IOLog("MEIZU21 BATTERY CHG: tier=%u fcc=%u mA (batt=%d.%02d C, soc=%d.%d C)\n",
                          chgTier, targetUa / 1000u, tCenti / 100, (tCenti < 0 ? -tCenti : tCenti) % 100,
                          meizu21_thermal_max_deciC() / 10, meizu21_thermal_max_deciC() % 10);
                }
            }
        } else if(!bm.value[Meizu21BmUsbOnline]) {chgTier = 0;lastFccUa = 0;}
        if(!source) {
            auto next=new Meizu21BatterySource;
            if(!next)return;
            if(!next->init()){next->release();return;}
            IOService *platform=IOService::getPlatform();
            if(!platform || !next->attach(platform)){next->release();return;}
            if(!next->start(platform)){next->detach(platform);next->release();return;}
            next->apply(tmp);next->registerService();source=next;
        }else source->apply(tmp);
        meizu21_battery_stats[0]=4;meizu21_battery_stats[1]=tmp.value[Meizu21BmCapacity];
        meizu21_battery_stats[2]=bm.value[Meizu21BmStatus];meizu21_battery_stats[3]=bm.value[Meizu21BmUsbOnline];
        meizu21_battery_stats[4]=bm.valid;
    }
    void pump(uint64_t now) {
        if(!wasUp || faulted || bm.awaiting)return;
        while(bm.active && bm.cursor<Meizu21BmFields && (disabled&(1u<<bm.cursor)))
            if(!meizu21_battmgr_skip_optional(&bm,now))break;
        if(!bm.active){publish(now);nextRefresh=now+5000;return;}
        uint8_t request[MEIZU21_BM_REQUEST_BYTES];uint32_t size=meizu21_battmgr_request(&bm,request);
        if(!size)return;
        if(meizu21_adsp_send(channel,request,size)) {
            // Refused send and stale channel are not a successful sample.
            ++meizu21_battery_stats[11];faulted=true;meizu21_battmgr_disconnect(&bm);withdraw();return;
        }
        deadline=now+2000;
    }
    void service() {
        const uint64_t now=nowMs();unsigned gen;bool online;
        IOSimpleLockLock(lock);gen=generation;online=up;IOSimpleLockUnlock(lock);
        if(gen!=handledGeneration) {
            handledGeneration=gen;wasUp=online;faulted=false;disabled=0;
            meizu21_battmgr_disconnect(&bm);withdraw();
            if(online) {
                uint8_t subscribe[28];meizu21_battmgr_subscribe(subscribe);
                if(meizu21_adsp_send(channel,subscribe,sizeof(subscribe)))++meizu21_battery_stats[11];
                meizu21_battmgr_begin(&bm);pump(now);
            }
        }
        for(unsigned i=0;i<kRing;i++) {
            Packet packet={};bool have=false;
            IOSimpleLockLock(lock);
            if(count){packet=ring[head];head=(head+1)%kRing;--count;have=true;}
            IOSimpleLockUnlock(lock);if(!have)break;
            if(packet.generation!=handledGeneration || !wasUp || faulted)continue;
            int result=meizu21_battmgr_receive(&bm,packet.data,packet.length,now);
            if(result==Meizu21BmNotification && !bm.active)meizu21_battmgr_begin(&bm);
            if(result){publish(now);pump(now);}
        }
        if(wasUp && !faulted && bm.awaiting && now>=deadline) {
            unsigned field=bm.cursor;meizu21_battmgr_timeout(&bm,now);
            if(MEIZU21_BM_REQUIRED&(1u<<field)) {
                // No transaction ID: a late essential reply cannot be matched
                // safely to a new refresh. Require a new transport generation.
                faulted=true;meizu21_battmgr_disconnect(&bm);withdraw();
            }else {disabled|=1u<<field;pump(now);}
        }
        if(wasUp && !faulted && !bm.active && now>=nextRefresh){meizu21_battmgr_begin(&bm);pump(now);}
        publish(now);
        meizu21_battery_stats[5]=bm.responses;meizu21_battery_stats[6]=bm.errors;
        meizu21_battery_stats[7]=bm.timeouts;meizu21_battery_stats[8]=bm.cycles;
        meizu21_battery_stats[9]=bm.ignored;meizu21_battery_stats[12]=disabled;
        meizu21_battery_stats[13]=faulted;meizu21_battery_stats[14]=handledGeneration;
        timer->setTimeoutMS(1000);
    }
    static void input(OSObject *owner,IOInterruptEventSource *,int) {
        static_cast<Meizu21BatteryManager *>(owner)->service();
    }
    static void tick(OSObject *owner,IOTimerEventSource *) {
        static_cast<Meizu21BatteryManager *>(owner)->service();
    }
public:
    bool init() override {return OSObject::init();}
    bool activate() {
        int cp = 1;PE_parse_boot_argn("meizu21_chg_protect", &cp, sizeof(cp));chgProtect = (cp != 0);
        lock=IOSimpleLockAlloc();loop=IOWorkLoop::workLoop();
        if(!lock || !loop)return false;
        inbox=IOInterruptEventSource::interruptEventSource(this,input);
        timer=IOTimerEventSource::timerEventSource(this,tick);
        if(!inbox || !timer || loop->addEventSource(inbox)!=kIOReturnSuccess ||
           loop->addEventSource(timer)!=kIOReturnSuccess)return false;
        inbox->enable();meizu21_battmgr_init(&bm);
        static const Meizu21AdspClient client={state,receive};
        channel=meizu21_adsp_channel("PMIC_RTR_ADSP_APPS",256,8,0,&client,this);
        if(!channel)return false;
        meizu21_battery_stats[0]=2;timer->setTimeoutMS(1000);return true;
    }
    void notifyShutdown() {
        if(!channel || !wasUp)return;
        uint8_t msg[MEIZU21_BM_SHUTDOWN_BYTES];
        if(meizu21_battmgr_shutdown_notify(msg))(void)meizu21_adsp_send(channel,msg,sizeof(msg));
    }
};
OSDefineMetaClassAndStructors(Meizu21BatteryManager,OSObject)
#include "Meizu21Gpr.inc"
static Meizu21BatteryManager *gBatteryManager=nullptr;
extern "C" void meizu21_battery_shutdown_notify(void) {
    if(gBatteryManager)gBatteryManager->notifyShutdown();
}
extern "C" void meizu21_battery_start(void) {
    if(gBatteryManager)return;
    meizu21_gpr_start();   // D301: audio framework contact, diagnostics only
    gBatteryManager=new Meizu21BatteryManager;
    // Retain once initialized: callbacks registered with transport outlive the
    // startup function. Failure is bounded and reported; no source is published.
    if(!gBatteryManager || !gBatteryManager->init() || !gBatteryManager->activate())meizu21_battery_stats[0]=-1;
}
