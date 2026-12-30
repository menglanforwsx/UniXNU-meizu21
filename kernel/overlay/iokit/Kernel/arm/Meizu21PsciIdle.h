/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * SM8650 / Meizu 21 (M2461) PSCI CPU_SUSPEND probe and safe standby helper.
 * Power-state IDs from a934734/meizu21-kernel dt/m2461-flyme12.6-v2.dts:
 *   rail-pc (powerdown, local-timer-stop): 0x40000004
 *   l3-off  (cluster domain powerdown):    0x41000044
 *   llcc-off (cluster domain powerdown):   0x4100c344
 *   standby/retention (StateType=0):       0x00000001 (preserves EL1 context & local timer)
 */
#ifndef MEIZU21_PSCI_IDLE_H
#define MEIZU21_PSCI_IDLE_H
#include <stdint.h>

enum {
    MEIZU21_PSCI_VERSION          = 0x84000000u,
    MEIZU21_PSCI_FEATURES         = 0x8400000Au,
    MEIZU21_PSCI_CPU_SUSPEND_64   = 0xC4000001u,

    /* Safe retention standby (StateType bit = 0: returns inline without losing EL1 state). */
    MEIZU21_PSCI_STATE_STANDBY    = 0x00000001u,
    /* M2461 DTS powerdown states (StateType=1, local-timer-stop: require EL1 resume trampoline + broadcast timer). */
    MEIZU21_PSCI_STATE_RAIL_PC    = 0x40000004u,
    MEIZU21_PSCI_STATE_L3_OFF     = 0x41000044u,
    MEIZU21_PSCI_STATE_LLCC_OFF   = 0x4100C344u,
};

struct Meizu21PsciInfo {
    uint32_t version;
    int32_t  suspendFeatures;
    bool     hasSuspend;
    bool     extendedStateId;
    bool     osInitiated;
};

static inline void meizu21PsciDecode(uint32_t version, int32_t features, Meizu21PsciInfo *out) {
    if (!out) return;
    out->version = version;
    out->suspendFeatures = features;
    out->hasSuspend = (version >= 0x00010000u) && (features >= 0);
    out->extendedStateId = out->hasSuspend && ((features & 2) != 0);
    out->osInitiated = out->hasSuspend && ((features & 1) != 0);
}

static inline uint32_t meizu21PsciStandbyParam(const Meizu21PsciInfo *info) {
    if (!info || !info->hasSuspend) return 0u;
    /* In both original and extended format, power_state with StateType=0 (bit 30=0 in ext, bit 16=0 in orig)
     * requests retention/standby and returns directly on IRQ without destroying EL1 registers. */
    return MEIZU21_PSCI_STATE_STANDBY;
}
#endif
