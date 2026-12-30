/*
 * Minimal device-tree platform expert for Redmi Note 10 Pro (sweet).
 * Uses XNU's normal platform, power-domain and nub initialization. Hardware
 * interrupt and power-management services are supplied by separate drivers.
 */
#include <pexpert/arm64/board_config.h>

#if defined(SWEET)
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <pexpert/pexpert.h>
#include <mach/mach_time.h>
#include <kern/clock.h>
static uint64_t meizu21BootUtc,meizu21BootTicks,meizu21ClockRate;
extern "C" bool meizu21_boot_clock_ready(void) {return meizu21BootUtc!=0 && meizu21ClockRate!=0;}

class SweetPlatformExpert : public IODTPlatformExpert {
	OSDeclareDefaultStructors(SweetPlatformExpert);

public:
	bool start(IOService *provider) APPLE_KEXT_OVERRIDE;
	int haltRestart(unsigned int type) APPLE_KEXT_OVERRIDE;
	void processTopLevel(IORegistryEntry *root) APPLE_KEXT_OVERRIDE;
	const char *deleteList(void) APPLE_KEXT_OVERRIDE;
	const char *excludeList(void) APPLE_KEXT_OVERRIDE;
	void getUTCTimeOfDay(clock_sec_t *secs, clock_nsec_t *nsecs) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(SweetPlatformExpert, IODTPlatformExpert);

bool
SweetPlatformExpert::start(IOService *provider)
{
	IOLog("SWEET: starting device-tree platform expert\n");
	if (!IODTPlatformExpert::start(provider)) {
		return false;
	}
	uint64_t seed=0;
	if (PE_parse_boot_argn("meizu21_epoch",&seed,sizeof(seed)) && seed>=1767225600ULL && seed<4102444800ULL) {
		meizu21ClockRate=__builtin_arm_rsr64("CNTFRQ_EL0");
		meizu21BootTicks=mach_absolute_time();meizu21BootUtc=seed;
		IOLog("MEIZU21 CLOCK: host-supplied UTC seed=%llu rate=%llu; no hardware RTC driver\n",seed,meizu21ClockRate);
	}
	registerService();
	IOLog("SWEET: platform expert registered\n");
	return true;
}

/* Actual Meizu FDT: arm,psci-1.0, SMC conduit. Terminal requests must
 * not fall through the unimplemented generic PE_halt_restart callback. */
extern "C" void meizu21_battery_shutdown_notify(void) __attribute__((weak_import));
int SweetPlatformExpert::haltRestart(unsigned int type) {
 bool off=type==kPEHaltCPU || type==kPEUPSDelayHaltCPU;
 bool reset=type==kPERestartCPU || type==kPEPanicRestartCPU || type==kPEPanicRestartCPUNoCallouts;
 if(!off && !reset)return IODTPlatformExpert::haltRestart(type);
 if(off && meizu21_battery_shutdown_notify){meizu21_battery_shutdown_notify();IODelay(20000);}
 IOLog("MEIZU POWER: %s via PSCI after OS shutdown notifications\n",off?"SYSTEM_OFF":"SYSTEM_RESET");
 register uint64_t x0 __asm__("x0")=off?0x84000008u:0x84000009u;
 __asm__ volatile("dsb sy\n\tsmc #0\n\tisb" : "+r"(x0) ::
  "x1","x2","x3","x4","x5","x6","x7","x8","x9","x10","x11","x12","x13","x14","x15","x16","x17","cc","memory");
 IOLog("MEIZU POWER: terminal PSCI call returned %llx; stopped, no restart fallback\n",x0);
 for(;;)__asm__ volatile("wfi");
}

void
SweetPlatformExpert::getUTCTimeOfDay(clock_sec_t *secs,clock_nsec_t *nsecs)
{
 if(!meizu21_boot_clock_ready()){IOPlatformExpert::getUTCTimeOfDay(secs,nsecs);return;}
 uint64_t elapsed=mach_absolute_time()-meizu21BootTicks;
 *secs=(clock_sec_t)(meizu21BootUtc+elapsed/meizu21ClockRate);
 *nsecs=(clock_nsec_t)(((elapsed%meizu21ClockRate)*1000000000ULL)/meizu21ClockRate);
}

const char *
SweetPlatformExpert::deleteList(void)
{
	return "()";
}

const char *
SweetPlatformExpert::excludeList(void)
{
	return "('chosen', 'defaults', 'cpus', 'options')";
}

void
SweetPlatformExpert::processTopLevel(IORegistryEntry *root)
{
	/*
	 * The stock implementation requires an Apple NVRAM /options node.
	 * SWEET has no NVRAM controller; publish real CPU/device nodes without
	 * inventing one. createNubs adds the topology's logical CPU/cluster IDs.
	 */
	IORegistryEntry *cpus = root->childFromPath("cpus", gIODTPlane);
	if (cpus != NULL) {
		createNubs(this, IODTFindMatchingEntries(cpus, kIODTExclusive, NULL));
		cpus->release();
	}
	createNubs(this, IODTFindMatchingEntries(root, kIODTExclusive, excludeList()));

	/*
	 * No AppleARMIO driver publishes the /arm-io children: do it here so
	 * built-in drivers (the display, AppleCLCD) can match them. The GIC is
	 * driven by the platform code and gets no nub. The nubs hang off this
	 * platform expert: IOPlatformDevice::compareName asks its provider.
	 */
	IORegistryEntry *armio = root->childFromPath("arm-io", gIODTPlane);
	if (armio != NULL) {
		createNubs(this, IODTFindMatchingEntries(armio, kIODTExclusive, "('gic')"));
		armio->release();
	}
}

/*
 * hw.target / hw.product come from IODTPlatformExpert: the first root
 * "compatible" string and "model" (D22AP / iPhone10,3 in the ADT), which
 * is what the iPhone userland (MobileGestalt) expects.
 */
#endif /* SWEET */
