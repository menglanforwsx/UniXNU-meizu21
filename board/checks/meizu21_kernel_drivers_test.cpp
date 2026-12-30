/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * Host unit tests (ASan/UBSan) for Meizu 21 (M2461) kernel-driver policies:
 *   - CS35L43 register encodings, VPBR bitfields, IRQ1 fault mask, Halo calibration offsets
 *   - M2461 TSENS v2 thermal decode & DDR/CPU/GPU hysteresis
 *   - PSCI CPU_SUSPEND feature decode & safe retention standby state
 *   - M2461 PMIC GLINK battmgr wire IDs, SOC linearization parity, thermal FCC limits & shutdown notify
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../kernel/overlay/iokit/Kernel/meizu21-ufs-root/Meizu21Cs35l43Policy.h"
#include "../../kernel/overlay/iokit/Kernel/arm/Meizu21ThermalPolicy.h"
#include "../../kernel/overlay/iokit/Kernel/arm/Meizu21PsciIdle.h"
#include "../../kernel/overlay/iokit/Kernel/meizu21-ufs-root/battery/Meizu21Battmgr.h"

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void test_cs35l43(void) {
    /* M2461 DTS: vpbr-thld=6, vpbr-max-att=3, vpbr-atk-vol=5 -> 0x00005306 (not old 0x00B80006). */
    assert(meizu21Cs35l43M2461Vpbr() == 0x00005306u);
    assert(meizu21Cs35l43AspControl2(32u) == 0x20200200u);
    assert(meizu21Cs35l43AspControl2(16u) == 0x10100200u);
    assert(MEIZU21_CS35L43_ASP_RX_SLOTS_STEREO == 0x00000100u);
    assert(meizu21Cs35l43BypassSrc(0x40u) == MEIZU21_CS35L43_SRC_ASPRX1);
    assert(meizu21Cs35l43BypassSrc(0x41u) == MEIZU21_CS35L43_SRC_ASPRX2);
    assert(meizu21Cs35l43GainVal(17u) == (0x400u | (17u << 5)));

    /* Bit 31 is DSP_VIRTUAL2_MBOX_WR_EINT1 on CS35L43, NOT a short fault. */
    assert(!meizu21Cs35l43HasRealFault(0x80000000u));
    assert(!meizu21Cs35l43HasRealFault(0xC0020000u));
    assert(meizu21Cs35l43HasRealFault(0x08000000u)); /* AMP_ERR */
    assert(meizu21Cs35l43HasRealFault(0x04000000u)); /* TEMP_ERR */
    assert(meizu21Cs35l43HasRealFault(0x00400000u)); /* BST_SHORT_ERR */
    assert(meizu21Cs35l43HasRealFault(0x00200000u)); /* BST_DCM_UVP_ERR */
    assert(meizu21Cs35l43HasRealFault(0x00100000u)); /* BST_OVP_ERR */

    /* WMFW v3 XM word offsets parsed from m2461-cs35l43-dsp1-spk-prot.wmfw. */
    assert(MEIZU21_CS35L43_ALG_PROTECT_LITE == 0x5F210u);
    assert(MEIZU21_CS35L43_XM_CAL_R_SEL == 0x193u);
    assert(MEIZU21_CS35L43_DEFAULT_CALR == 9790u);
    assert(MEIZU21_CS35L43_ALG_AUDIO_SYS_EXT == 0x5F224u);
    assert(MEIZU21_CS35L43_XM_ALLOW_ACT_BOOT == 0x24u);
}

static void test_thermal_and_psci(void) {
    int deciC = 0;
    assert(!meizu21TsensDecode(0x00000200u, &deciC)); /* VALID bit 21 clear */
    assert(meizu21TsensDecode((1u << 21) | 435u, &deciC) && deciC == 435);
    assert(meizu21TsensDecode((1u << 21) | 0xF9Cu, &deciC) && deciC == -100);

    /* M2461 DDR group: 90 C trip, 5 C hysteresis, 115 C emergency. */
    Meizu21ThermalPolicy ddr = {};
    assert(meizu21ThermalChooseEx(&ddr, 4, true, 500, 900, 50, 1150) == 4);
    assert(meizu21ThermalChooseEx(&ddr, 4, true, 900, 900, 50, 1150) == 3);
    assert(meizu21ThermalChooseEx(&ddr, 4, true, 860, 900, 50, 1150) == 3); /* inside 5 C hyst */
    for (int i = 0; i < 9; i++) assert(meizu21ThermalChooseEx(&ddr, 4, true, 840, 900, 50, 1150) == 3);
    assert(meizu21ThermalChooseEx(&ddr, 4, true, 840, 900, 50, 1150) == 4);
    assert(meizu21ThermalChooseEx(&ddr, 4, true, 1150, 900, 50, 1150) == 1); /* emergency */
    assert(meizu21ThermalChooseEx(&ddr, 4, false, 0, 900, 50, 1150) == 1);   /* invalid fail-safe */

    /* PSCI feature decoding */
    Meizu21PsciInfo pi = {};
    meizu21PsciDecode(0x00010001u, 3, &pi);
    assert(pi.hasSuspend && pi.extendedStateId && pi.osInitiated);
    assert(meizu21PsciStandbyParam(&pi) == MEIZU21_PSCI_STATE_STANDBY);
    assert((meizu21PsciStandbyParam(&pi) & 0x40000000u) == 0u); /* StateType=0 (retention, not powerdown) */
    meizu21PsciDecode(0x00010001u, -1, &pi);
    assert(!pi.hasSuspend && meizu21PsciStandbyParam(&pi) == 0u);
}

static void test_battmgr(void) {
    /* Verify M2461 wire property IDs in exact request order. */
    static const uint32_t expectOp[Meizu21BmFields]   = {0x30,0x30,0x30,0x32,0x30,0x30,0x30,0x30,0x30,0x30,0x30,0x30};
    static const uint32_t expectProp[Meizu21BmFields] = {4,   2,   0,   0,   7,   12,  9,   14,  17,  16,  15,  11};
    Meizu21Battmgr b;
    meizu21_battmgr_init(&b);
    assert(meizu21_battmgr_begin(&b) == 1);
    for (unsigned i = 0; i < Meizu21BmFields; i++) {
        uint8_t req[MEIZU21_BM_REQUEST_BYTES] = {};
        assert(meizu21_battmgr_request(&b, req) == 24u);
        assert(le32(req + 0) == MEIZU21_BM_OWNER);
        assert(le32(req + 8) == expectOp[i]);
        assert(le32(req + 16) == expectProp[i]);
        assert(meizu21_battmgr_timeout(&b, 1000u + i) != 0);
    }

    /* Meizu 21 SOC linearization parity (mz_soc_linearize.c FAST_SOC_JUMP = 9799). */
    assert(meizu21_battery_soc_mapping(9792u) == 9900u);
    assert(meizu21_battery_soc_mapping(9799u) == 9900u);
    assert(meizu21_battery_soc_mapping(9800u) == 10000u);
    assert(meizu21_battery_soc_mapping(10000u) == 10000u);
    assert(meizu21_battery_soc_mapping(8300u) == 9000u);
    assert(meizu21_battery_soc_mapping(5300u) == 6000u);
    assert(meizu21_battery_soc_mapping(4000u) == 4000u);
    assert(meizu21_battery_soc_mapping(1234u) == 1200u);

    /* Thermal FCC protection tiers + 2 C hysteresis */
    uint32_t tier = 0;
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 3000, 1, 500, 5000000u, &tier) == 5000000u && tier == 0);
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 3950, 1, 500, 5000000u, &tier) == 2000000u && tier == 1);
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 3800, 1, 500, 5000000u, &tier) == 2000000u && tier == 1); /* hyst holds */
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 4250, 1, 500, 5000000u, &tier) == 1000000u && tier == 2);
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 4550, 1, 500, 5000000u, &tier) == 500000u  && tier == 3);
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 4400, 1, 500, 5000000u, &tier) == 500000u  && tier == 3); /* hyst holds */
    assert(meizu21_battmgr_thermal_fcc_ua(tier, 4250, 1, 500, 5000000u, &tier) == 1000000u && tier == 2);
    assert(meizu21_battmgr_thermal_fcc_ua(tier, -100, 1, 400, 5000000u, &tier) == 500000u  && tier == 3); /* cold guard */

    /* SET charge limit & shutdown notify packet encoding */
    uint8_t setBuf[MEIZU21_BM_REQUEST_BYTES] = {};
    assert(meizu21_battmgr_set_charge_limit(setBuf, 1000000u) == 24u);
    assert(le32(setBuf + 0) == MEIZU21_BM_OWNER && le32(setBuf + 4) == 1u &&
           le32(setBuf + 8) == 0x31u && le32(setBuf + 16) == 10u && le32(setBuf + 20) == 1000000u);
    uint8_t sdBuf[MEIZU21_BM_SHUTDOWN_BYTES] = {};
    assert(meizu21_battmgr_shutdown_notify(sdBuf) == 12u);
    assert(le32(sdBuf + 0) == MEIZU21_BM_OWNER && le32(sdBuf + 4) == 2u && le32(sdBuf + 8) == 0x47u);
}

int main(void) {
    test_cs35l43();
    test_thermal_and_psci();
    test_battmgr();
    printf("meizu21_kernel_drivers_test: ALL PASS\n");
    return 0;
}
