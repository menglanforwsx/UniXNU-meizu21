// SPDX-License-Identifier: BSD-2-Clause-Patent
// Houji opt-in 1..8-core SMP bring-up with captured affinities and per-core proof.
// Two scheduler classes (A520 E; A720/X4 P), with original per-domain DVFS.
// Hardware scheduling/performance qualification is separate from CPU online proof.
#include <pexpert/arm64/board_config.h>
#if defined(SWEET)
#include <IOKit/IOCPU.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <arm64/proc_reg.h>
#include <machine/atomic.h>
#include <kern/clock.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include "Meizu21CpuPolicy.h"
#include "Meizu21PsciIdle.h"
#include "MeizuMemoryProbe.inc"
#include "Meizu21SmpGic.h"
#include "Meizu21Thermal.inc"
#include "Meizu21CpuDvfs.inc"
extern "C" void meizu21_cpu_dvfs_start(void);

extern "C" void meizu21_secondary_entry(void);
// sched_prim.h only exports this internal primitive to osfmk.
extern "C" processor_t thread_bind(processor_t processor);
extern "C" uint64_t meizu21_cpu_context_pa(unsigned int logical_cpu);
extern "C" uint32_t meizu21_publish_secondary_state(uint64_t *tcr, uint64_t *root);
extern "C" char LowResetVectorBase[], const_boot_args[];
extern "C" uint64_t meizu21_smp_timer_irqs[8];
extern "C" uint64_t meizu21_smp_ipi_irqs[8];
uint64_t meizu21_smp_timer_irqs[8];
uint64_t meizu21_smp_ipi_irqs[8];
extern "C" {extern char sched_string[];}
extern "C" void meizu21_sched_edge_preferences(uint64_t*);
extern "C" void meizu21_cpu_scheduler_report(void) {
 const ml_topology_info_t *t=ml_get_topology_info();
 IOLog("MEIZU21 SCHED TOPOLOGY: scheduler=%s cpus=%u clusters=%u types=%x AMP=%u; real kernel topology, not utilization\n",sched_string,t->num_cpus,t->num_clusters,t->cluster_types,(unsigned)__ARM_AMP__);
 uint64_t preferences[3]={};meizu21_sched_edge_preferences(preferences);
 IOLog("MEIZU21 SCHED DEFAULT: P-groups=%llu E-groups=%llu early-fallback=%llu; fixed/foreground/initiated/default prefer P, utility/background prefer E\n",preferences[0],preferences[1],preferences[2]);
 for(unsigned i=0;i<t->num_cpus;i++){
  const auto &c=t->cpus[i];
  IOLog("MEIZU21 SCHED CORE: logical=%u phys=%x cluster=%u type=%u; cached registration\n",c.cpu_id,c.phys_id,c.cluster_id,(unsigned)c.cluster_type);
 }
}
/* Only the existing full-system QEMU runner uses linear affinities/HVC.
 * Physical Meizu keeps captured Aff1 values, ARM part checks and SMC. */
static bool meizuCpuQemu(void){int n=0;PE_parse_boot_argn("meizu_qemu_roots",&n,sizeof(n));return n==1;}
static bool meizuCpuAllowed(unsigned id,uint32_t affinity,unsigned count,bool enabled){
 return meizuCpuQemu() ? (count==1 || enabled) && count>=1 && count<=8 && id<count && affinity==id : meizu21CpuNodeAllowed(id,affinity,count,enabled);
}
static uint32_t completedCPUs;
static uint32_t bootRegistered;
static uint32_t workerBeats[8];
static uint32_t workerMask;
static uint32_t startupLock;
static uint64_t cpuMIDR[8];
static uint64_t cpuMPIDR[8];
// Saved on each actual CPU before it enters normal scheduling; read-only MRS.
static uint64_t cpuTCR[8],cpuTTBR0[8],cpuTTBR1[8],cpuSCTLR[8];
static uint32_t cpuInitialIRQs[8];
extern "C" uint64_t meizu_cntkctl_before[8],meizu_cntkctl_after[8];
static void reportCore(unsigned id) {
  IOLog("MEIZU SMP: CPU%u CNTKCTL=%llx -> %llx; event stream explicitly initialized\n",id,meizu_cntkctl_before[id],meizu_cntkctl_after[id]);
  IOLog("MEIZU21 CORE%u: MIDR=%llx MPIDR=%llx init-irq=%u timer=%llu ipi=%llu\n", id,
      __atomic_load_n(&cpuMIDR[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuMPIDR[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuInitialIRQs[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&meizu21_smp_timer_irqs[id],__ATOMIC_RELAXED),
      __atomic_load_n(&meizu21_smp_ipi_irqs[id],__ATOMIC_RELAXED));
  IOLog("MEIZU21 GPU CPU PAGE CORE%u: TCR=%llx TTBR0=%llx TTBR1=%llx SCTLR=%llx TG0=%u TG1=%u; actual per-core init snapshot, no control writes\n",id,
      __atomic_load_n(&cpuTCR[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuTTBR0[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuTTBR1[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuSCTLR[id],__ATOMIC_ACQUIRE),
      unsigned((__atomic_load_n(&cpuTCR[id],__ATOMIC_ACQUIRE)>>14)&3),
      unsigned((__atomic_load_n(&cpuTCR[id],__ATOMIC_ACQUIRE)>>30)&3));
  if (!__atomic_load_n(&meizu21_gic_snapshot_ready[id],__ATOMIC_ACQUIRE)) return;
  const Meizu21GicSnapshot &s = meizu21_gic_snapshot[id];
  IOLog("MEIZU21 GIC%u: grp1=%llx pmr=%llx sre=%llx daif=%llx vbar=%llx timer-ctl=%llx ctl=%llx hppir=%llx\n",
      id,s.group1,s.pmr,s.sre,s.daif,s.vbar,s.timer_control,s.control,s.highest_pending);
}

class SweetCPU : public IOCPU {
  OSDeclareDefaultStructors(SweetCPU);
  const OSSymbol *cpuName = NULL;
  uint32_t physicalID = 0;
  bool initialized = false;
  static SweetCPU *instances[8];
  static SweetCPU *pending[8];
  static void drainPending(void);
  static void startThread(void *, wait_result_t);
  bool registerProcessor(void);
  void finishStartup(void);
  static void probeWorker(void *, wait_result_t);
public:
  bool start(IOService *) APPLE_KEXT_OVERRIDE;
  void free(void) APPLE_KEXT_OVERRIDE;
  void initCPU(bool) APPLE_KEXT_OVERRIDE;
  void quiesceCPU(void) APPLE_KEXT_OVERRIDE;
  kern_return_t startCPU(vm_offset_t, vm_offset_t) APPLE_KEXT_OVERRIDE;
  void haltCPU(void) APPLE_KEXT_OVERRIDE;
  void signalCPU(IOCPU *) APPLE_KEXT_OVERRIDE;
  const OSSymbol *getCPUName(void) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndStructors(SweetCPU, IOCPU);
SweetCPU *SweetCPU::instances[8];
SweetCPU *SweetCPU::pending[8];

bool SweetCPU::start(IOService *provider) {
  const ml_topology_info_t *topology = ml_get_topology_info();
  OSNumber *logical = OSDynamicCast(OSNumber, provider->getProperty("logical-cpu-id"));
  OSData *reg = OSDynamicCast(OSData, provider->getProperty("reg"));
  int enabled = 0;
  PE_parse_boot_argn("meizu21_smp", &enabled, sizeof(enabled));
  if (!logical || !reg || reg->getLength() != sizeof(uint32_t)) return false;
  unsigned id = logical->unsigned32BitValue();
  physicalID = *(const uint32_t *)reg->getBytesNoCopy();
  if (!meizuCpuAllowed(id, physicalID, topology->num_cpus, enabled == 1) ||
      id >= topology->num_cpus || topology->cpus[id].phys_id != physicalID)
    return false;
  if (!IOCPU::start(provider)) return false;
  char name[40];
  snprintf(name, sizeof(name), "SM8650 meizu21 CPU%u", id);
  cpuName = OSSymbol::withCString(name);
  if (!cpuName) return false;
  setCPUNumber(id);
  instances[id] = this;
  if (id) {
    retain();
    __atomic_store_n(&pending[id], this, __ATOMIC_RELEASE);
    if (__atomic_load_n(&bootRegistered, __ATOMIC_ACQUIRE)) drainPending();
    return true;
  }
  if (!registerProcessor()) return false;
  finishStartup();
  __atomic_store_n(&bootRegistered, 1U, __ATOMIC_RELEASE);
  drainPending();
  return true;
}

bool SweetCPU::registerProcessor(void) {
  const ml_topology_info_t *topology = ml_get_topology_info();
  unsigned id = getCPUNumber();
  const ml_topology_cpu_t *cpu = &topology->cpus[id];
  ml_processor_info_t info = {};
  info.cpu_id = reinterpret_cast<cpu_id_t>(this);
  info.phys_id = cpu->phys_id; info.log_id = cpu->cpu_id;
  info.cluster_id = cpu->cluster_id; info.cluster_type = cpu->cluster_type;
  info.l2_cache_id = cpu->l2_cache_id; info.l2_cache_size = cpu->l2_cache_size;
  info.l3_cache_id = cpu->l3_cache_id; info.l3_cache_size = cpu->l3_cache_size;
  /* D286: cpu_idle_latency came out 0, so ml_delay_should_spin() was always false and every IODelay (even the display's 8 us panel-pointer polls) armed the timer and
   * blocked: ~31000 virtual-timer interrupts per second on one CPU (D285 MEIZU21 IRQ), 80% busy with 0.4 cores of thread work. 30 us like Apple's cores: shorter delays spin. */
  info.powergate_latency = 30000;
  perfmon_interrupt_handler_func pmi = NULL;
  kern_return_t result = ml_processor_register(&info, &machProcessor, &ipi_handler, &pmi);
  if (result != KERN_SUCCESS || pmi) panic("MEIZU21 SMP: processor registration failed %d", result);
  return true;
}

void SweetCPU::finishStartup(void) {
  const ml_topology_info_t *topology = ml_get_topology_info();
  unsigned id = getCPUNumber();
  IOLog("MEIZU21 SMP: starting CPU%u affinity=%x\n", id, physicalID);
  kern_return_t result = processor_start(machProcessor);
  if (result != KERN_SUCCESS) panic("MEIZU21 SMP: processor_start failed %d", result);
  IOLog("MEIZU21 SMP: CPU%u processor_start returned; IOCPU state=%u\n", id, getCPUState());
  reportCore(id);
  if (id) {
    // A bounded remote request also tests CPU0 -> CPU1 routing after the
    // secondary's initCPU has returned. No new interrupt source is enabled.
    instances[0]->signalCPU(this);
    IOLog("MEIZU21 SMP: CPU0 sent one post-start SGI1 to CPU%u\n", id);
  }
  uint64_t deadline;
  nanoseconds_to_deadline(5 * NSEC_PER_SEC, &deadline);
  while (getCPUState() != kIOCPUStateRunning ||
      __atomic_load_n(&meizu21_smp_ipi_irqs[id], __ATOMIC_RELAXED) == 0) {
    if (mach_absolute_time() > deadline) {
      reportCore(0); reportCore(id);
      panic("MEIZU21 SMP: CPU%u startup/SGI timeout state=%u timer=%llu ipi=%llu MPIDR=%llx", id,
          getCPUState(),__atomic_load_n(&meizu21_smp_timer_irqs[id],__ATOMIC_RELAXED),
          __atomic_load_n(&meizu21_smp_ipi_irqs[id],__ATOMIC_RELAXED),
          __atomic_load_n(&cpuMPIDR[id],__ATOMIC_ACQUIRE));
    }
    IOSleep(1);
  }
  // initCPU runs with interrupts masked on a secondary. Print its saved
  // diagnostics here, after processor_start returns to a schedulable thread.
  assert(ml_get_interrupts_enabled());
  IOLog("MEIZU21 SMP: CPU%u init MIDR=%llx MPIDR=%llx interrupts-at-init=%u (deferred)\n", id,
      __atomic_load_n(&cpuMIDR[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuMPIDR[id],__ATOMIC_ACQUIRE),
      __atomic_load_n(&cpuInitialIRQs[id],__ATOMIC_ACQUIRE));
  registerService();
  // CPU0 makes matching workers available; completion is published after both.
  if (!id) cpusRunning();
  unsigned done = __atomic_add_fetch(&completedCPUs, 1U, __ATOMIC_ACQ_REL);
  IOLog("MEIZU21 SMP: CPU%u online; completed=%u/%u\n", id, done, topology->num_cpus);
  if (done == topology->num_cpus) {
    meizuMemoryProbeStart();
    ml_cpu_init_completed();
    IOService::publishResource(gIOAllCPUInitializedKey, kOSBooleanTrue);
    ml_set_max_cpus(topology->max_cpu_id + 1);
    meizu21_cpu_dvfs_start();
    int probe = 0;
    PE_parse_boot_argn("meizu21_smp_probe", &probe, sizeof(probe));
    if (probe == 1 && done >= 2) {
      thread_t thread;
      if (kernel_thread_start(probeWorker, NULL, &thread) != KERN_SUCCESS)
        panic("MEIZU21 SMP: worker creation failed");
      thread_deallocate(thread);
    }
  }
}

void SweetCPU::drainPending(void) {
  for (unsigned id = 1; id < ml_get_topology_info()->num_cpus; id++) {
    SweetCPU *cpu = __atomic_exchange_n(&pending[id], (SweetCPU *)NULL, __ATOMIC_ACQ_REL);
    if (!cpu) continue;
    thread_t thread;
    if (kernel_thread_start(startThread, cpu, &thread) != KERN_SUCCESS)
      panic("MEIZU21 SMP: secondary start helper creation failed");
    thread_deallocate(thread);
  }
}

void SweetCPU::startThread(void *argument, wait_result_t) {
  SweetCPU *cpu = (SweetCPU *)argument;
  thread_bind(instances[0]->machProcessor);
  if (cpu_number() != 0) thread_block(THREAD_CONTINUE_NULL);
  // Register and start one secondary at a time. Shared reset publications and
  // IOCPU registration must not race between seven new matching nubs.
  while (__atomic_exchange_n(&startupLock, 1U, __ATOMIC_ACQUIRE)) IOSleep(1);
  if (!cpu->registerProcessor()) panic("MEIZU21 SMP: secondary registration failed");
  cpu->finishStartup();
  __atomic_store_n(&startupLock, 0U, __ATOMIC_RELEASE);
  cpu->release();
  thread_bind(PROCESSOR_NULL);
  thread_terminate(current_thread());
}

void SweetCPU::initCPU(bool boot) {
  if (!boot || initialized) panic("MEIZU21 SMP: suspend/resume unsupported");
  initialized = true;
  unsigned id = getCPUNumber();
  assert(cpu_number() == (int)id);
  uint64_t midr = __builtin_arm_rsr64("MIDR_EL1");
  uint64_t mpidr = __builtin_arm_rsr64("MPIDR_EL1");
  if ((mpidr & 0xff00ffffffULL) != physicalID)
    panic("MEIZU21 SMP: CPU%u affinity mismatch %llx", id, mpidr);
  __atomic_store_n(&cpuMIDR[id], midr, __ATOMIC_RELEASE);
  __atomic_store_n(&cpuMPIDR[id], mpidr, __ATOMIC_RELEASE);
  __atomic_store_n(&cpuTCR[id], __builtin_arm_rsr64("TCR_EL1"), __ATOMIC_RELEASE);
  __atomic_store_n(&cpuTTBR0[id], __builtin_arm_rsr64("TTBR0_EL1"), __ATOMIC_RELEASE);
  __atomic_store_n(&cpuTTBR1[id], __builtin_arm_rsr64("TTBR1_EL1"), __ATOMIC_RELEASE);
  __atomic_store_n(&cpuSCTLR[id], __builtin_arm_rsr64("SCTLR_EL1"), __ATOMIC_RELEASE);
  __atomic_store_n(&cpuInitialIRQs[id], ml_get_interrupts_enabled(), __ATOMIC_RELEASE);
  // CPU0 is already running under XNU's architectural feature checks.
  // Keep the board-specific secondary-core qualification for SMP.
  if (id != 0 && !meizuCpuQemu() && (((midr >> 24) & 0xff) != 0x41 ||
      ((midr >> 4) & 0xfff) != meizu21CpuPart(id)))
    panic("MEIZU21 SMP: unexpected CPU%u MIDR %llx", id, midr);
  ml_broadcast_cpu_event(CPU_BOOTED, id);
  // Secondary startup may mask interrupts. Its caller enables them after init;
  // wait on CPU0, never spin here waiting for a masked self-IPI.
  signalCPU(this);
  meizu21_smp_capture_gic(); // memory snapshot only; no output while IRQs are masked
  setCPUState(kIOCPUStateRunning);
}

void SweetCPU::signalCPU(IOCPU *target) {
  SweetCPU *cpu = OSDynamicCast(SweetCPU, target);
  uint64_t sgi;
  if (!cpu || !meizu21SgiValue(cpu->physicalID, &sgi))
    panic("MEIZU21 SMP: unsupported SGI target");
  __builtin_arm_dsb(DSB_ISHST);
  __builtin_arm_wsr64("ICC_SGI1R_EL1", sgi);
  __builtin_arm_isb(ISB_SY);
}

kern_return_t SweetCPU::startCPU(vm_offset_t, vm_offset_t) {
  if (!getCPUNumber() || !meizuCpuAllowed(getCPUNumber(), physicalID,
      ml_get_topology_info()->num_cpus, true) || !instances[0])
    return KERN_NOT_SUPPORTED;
  IORegistryEntry *psci = IORegistryEntry::fromPath("/psci", gIODTPlane);
  OSData *method = psci ? OSDynamicCast(OSData, psci->getProperty("method")) : NULL;
  bool smc = method && method->getLength() == 4 &&
      memcmp(method->getBytesNoCopy(), "smc", 4) == 0;
  bool hvc = meizuCpuQemu() && method && method->getLength()==4 && memcmp(method->getBytesNoCopy(), "hvc", 4)==0;
  OSSafeReleaseNULL(psci);
  if (!smc && !hvc) panic("MEIZU21 SMP: captured SMC PSCI conduit absent");
  vm_offset_t entry = ml_static_vtop((vm_offset_t)&meizu21_secondary_entry);
  uint64_t context = meizu21_cpu_context_pa(getCPUNumber());
  if (!entry || !context || (entry & 3) || (context & 7))
    panic("MEIZU21 SMP: invalid physical entry/context");
  // The new core starts with caches off. Publish code/boot arguments to PoC;
  // XNU cpu_start() already flushes the per-CPU context and entry array.
  flush_dcache((vm_offset_t)LowResetVectorBase, 0x10000, FALSE);
  flush_dcache((vm_offset_t)const_boot_args, 0x1000, FALSE);
  // common_start reads these real osfmk entities with caches still disabled.
  // The typed helper snapshots them, then publishes their exact sizeof to PoC.
  uint64_t publishedTcr = 0, publishedRoot = 0;
  const uint32_t publishedBytes = meizu21_publish_secondary_state(&publishedTcr, &publishedRoot);
  IOLog("MEIZU21 SMP: secondary PoC published TCR=%llx root=%llx bytes=%u; CPU0 snapshots, not secondary execution proof\n",
      publishedTcr, publishedRoot, publishedBytes);
  IOLog("MEIZU21 SMP: PSCI CPU_ON affinity=%x entry=%llx context=%llx\n",
      physicalID, (uint64_t)entry, context);
  register uint64_t x0 __asm__("x0") = 0xc4000003ULL;
  register uint64_t x1 __asm__("x1") = physicalID;
  register uint64_t x2 __asm__("x2") = entry;
  register uint64_t x3 __asm__("x3") = context;
  // Darwin's assembler treats ';' as a comment marker, not an instruction
  // separator. Keep both instructions on distinct assembly lines.
  if(hvc)__asm__ volatile("dsb sy\n\thvc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
      : : "x4","x5","x6","x7","x8","x9","x10","x11","x12","x13",
          "x14","x15","x16","x17","memory","cc");
  else __asm__ volatile("dsb sy\n\tsmc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
      : : "x4","x5","x6","x7","x8","x9","x10","x11","x12","x13",
          "x14","x15","x16","x17","memory","cc");
  IOLog("MEIZU21 SMP: PSCI CPU_ON returned %lld\n", (int64_t)x0);
  if ((int64_t)x0 != 0) panic("MEIZU21 SMP: CPU_ON failed %lld", (int64_t)x0);
  return KERN_SUCCESS;
}

void SweetCPU::probeWorker(void *, wait_result_t) {
  unsigned total = ml_get_topology_info()->num_cpus;
  unsigned beats = total == 2 ? 30 : 10;
  for (unsigned id = 1; id < total; id++) {
    SweetCPU *cpu = instances[id];
    thread_bind(cpu->machProcessor);
    thread_block(THREAD_CONTINUE_NULL);
    for (unsigned i = 0; i < beats; i++) {
      if (cpu_number() != (int)id) panic("MEIZU21 SMP: bound worker ran on wrong CPU");
      cpu->signalCPU(instances[0]);
      __atomic_add_fetch(&workerBeats[id], 1U, __ATOMIC_RELEASE);
      IOSleep(total == 2 ? 100 : 20);
    }
    __atomic_fetch_or(&workerMask, 1U << id, __ATOMIC_RELEASE);
  }
  IOLog("MEIZU21 SMP: all requested secondary bound workers completed\n");
  thread_bind(PROCESSOR_NULL);
  thread_terminate(current_thread());
}

extern "C" void meizu21_smp_report(void) {
  unsigned total = ml_get_topology_info()->num_cpus;
  IOLog("MEIZU21 SMP STATE: initialized=%u target=%u worker-mask=%x; SMP scheduling, no DVFS\n",
      __atomic_load_n(&completedCPUs,__ATOMIC_ACQUIRE),total,
      __atomic_load_n(&workerMask,__ATOMIC_ACQUIRE));
  for (unsigned id = 0; id < total; id++) {
    reportCore(id);
    IOLog("MEIZU21 CORE%u WORKER: beats=%u expected-part=%x\n", id,
        __atomic_load_n(&workerBeats[id],__ATOMIC_ACQUIRE),meizu21CpuPart(id));
  }
}
extern "C" bool meizu21_smp_preflight(void) {
  unsigned total = ml_get_topology_info()->num_cpus;
  if (total == 1) return true;
  if (total < 2 || total > 8) return false;
  int probe = 0;
  PE_parse_boot_argn("meizu21_smp_probe", &probe, sizeof(probe));
  if (probe != 1) return false;
  uint32_t mask = ((1U << total) - 1U) & ~1U;
  uint64_t deadline;
  nanoseconds_to_deadline(8 * NSEC_PER_SEC, &deadline);
  while (__atomic_load_n(&workerMask,__ATOMIC_ACQUIRE) != mask &&
      mach_absolute_time() < deadline) IOSleep(10);
  bool pass = __atomic_load_n(&completedCPUs,__ATOMIC_ACQUIRE) == total &&
      __atomic_load_n(&workerMask,__ATOMIC_ACQUIRE) == mask;
  for (unsigned id = 0; id < total; id++) {
    pass = pass && __atomic_load_n(&meizu21_smp_timer_irqs[id],__ATOMIC_RELAXED) > 0 &&
        __atomic_load_n(&meizu21_smp_ipi_irqs[id],__ATOMIC_RELAXED) > 0 &&
        (id == 0 || __atomic_load_n(&workerBeats[id],__ATOMIC_ACQUIRE) == (total == 2 ? 30U : 10U));
  }
  meizu21_smp_report();
  IOLog("MEIZU21 SMP PREFLIGHT: %s; %u cores, bound workers, timers and IPIs; before HFS\n", pass ? "PASS" : "FAIL",total);
  return pass;
}

void SweetCPU::free(void) { OSSafeReleaseNULL(cpuName); IOCPU::free(); }
void SweetCPU::quiesceCPU(void) { panic("MEIZU21 SMP: quiesce unsupported"); }
void SweetCPU::haltCPU(void) { panic("MEIZU21 SMP: halt/suspend unsupported"); }
const OSSymbol *SweetCPU::getCPUName(void) { return cpuName; }
static Meizu21PsciInfo gPsciInfo;
static volatile uint32_t gPsciIdleEnabled;
static volatile uint64_t gPsciIdleCalls, gPsciIdleFails;
static uint64_t meizu21SmcCall(uint64_t fn, uint64_t a1, uint64_t a2, uint64_t a3) {
  register uint64_t x0 __asm__("x0") = fn;
  register uint64_t x1 __asm__("x1") = a1;
  register uint64_t x2 __asm__("x2") = a2;
  register uint64_t x3 __asm__("x3") = a3;
  __asm__ volatile("dsb sy\n\tsmc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
      : : "x4","x5","x6","x7","x8","x9","x10","x11","x12","x13",
          "x14","x15","x16","x17","memory","cc");
  return x0;
}
static void meizu21PsciProbe(void) {
  if (meizuCpuQemu()) return;
  const uint32_t ver = (uint32_t)meizu21SmcCall(MEIZU21_PSCI_VERSION, 0, 0, 0);
  const int32_t feat = (int32_t)meizu21SmcCall(MEIZU21_PSCI_FEATURES, MEIZU21_PSCI_CPU_SUSPEND_64, 0, 0);
  meizu21PsciDecode(ver, feat, &gPsciInfo);
  int req = 0;
  PE_parse_boot_argn("meizu21_psci_idle", &req, sizeof(req));
  if (req == 1 && gPsciInfo.hasSuspend) __atomic_store_n(&gPsciIdleEnabled, 1u, __ATOMIC_RELEASE);
  IOLog("MEIZU21 PSCI: ver=%u.%u suspend-feat=0x%x ext=%u os-init=%u standby-idle=%u (opt-in boot-arg meizu21_psci_idle=1)\n",
        ver >> 16, ver & 0xffffu, (unsigned)feat, gPsciInfo.extendedStateId ? 1u : 0u,
        gPsciInfo.osInitiated ? 1u : 0u, __atomic_load_n(&gPsciIdleEnabled, __ATOMIC_ACQUIRE));
}
/* Safe retention standby (StateType=0): preserves EL1 state and local timer;
 * shortcut: retention standby only, upgrade to M2461 rail-pc 0x40000004 once EL1 save/restore + broadcast timer are wired. */
extern "C" void meizu21_psci_standby_wfi(void) {
  if (!__atomic_load_n(&gPsciIdleEnabled, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n(&meizu21_display_off, __ATOMIC_RELAXED)) {
    __asm__ volatile("wfi");
    return;
  }
  const uint32_t state = meizu21PsciStandbyParam(&gPsciInfo);
  if (!state) { __asm__ volatile("wfi"); return; }
  const int64_t rc = (int64_t)meizu21SmcCall(MEIZU21_PSCI_CPU_SUSPEND_64, state, 0, 0);
  __atomic_fetch_add(&gPsciIdleCalls, 1ULL, __ATOMIC_RELAXED);
  if (rc != 0) {
    __atomic_fetch_add(&gPsciIdleFails, 1ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&gPsciIdleEnabled, 0u, __ATOMIC_RELEASE);
    __asm__ volatile("wfi");
  }
}
extern "C" void meizu21_cpu_dvfs_start(void) { meizu21PsciProbe(); Meizu21CpuDvfs::start(); }
#endif
