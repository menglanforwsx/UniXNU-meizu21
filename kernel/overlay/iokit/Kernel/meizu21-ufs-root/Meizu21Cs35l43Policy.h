/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * CS35L43 register encodings and M2461 board parameters verified against
 * a934734/meizu21-kernel (cs35l43.h, cs35l43.c, cs35l43-cal.h, m2461-flyme12.6-v2.dts)
 * and the phone's m2461-cs35l43-dsp1-spk-prot.wmfw control table.
 */
#ifndef MEIZU21_CS35L43_POLICY_H
#define MEIZU21_CS35L43_POLICY_H
#include <stdint.h>

enum {
    MEIZU21_CS35L43_REG_GLOBAL_ENABLES    = 0x0002014u,
    MEIZU21_CS35L43_REG_BLOCK_ENABLES     = 0x0002018u,
    MEIZU21_CS35L43_REG_BLOCK_ENABLES2    = 0x000201Cu,
    MEIZU21_CS35L43_REG_ASP_ENABLES1      = 0x0004800u,
    MEIZU21_CS35L43_REG_ASP_CONTROL1      = 0x0004804u,
    MEIZU21_CS35L43_REG_ASP_CONTROL2      = 0x0004808u,
    MEIZU21_CS35L43_REG_ASP_CONTROL3      = 0x000480Cu,
    MEIZU21_CS35L43_REG_ASP_FRAME_CTRL5   = 0x0004820u,
    MEIZU21_CS35L43_REG_ASP_DATA_CTRL1    = 0x0004830u,
    MEIZU21_CS35L43_REG_ASP_DATA_CTRL5    = 0x0004840u,
    MEIZU21_CS35L43_REG_DACPCM1_INPUT     = 0x0004C00u,
    MEIZU21_CS35L43_REG_AMP_CTRL          = 0x0006000u,
    MEIZU21_CS35L43_REG_VPBR_CONFIG       = 0x0006404u,
    MEIZU21_CS35L43_REG_AMP_GAIN          = 0x0006C04u,
    MEIZU21_CS35L43_REG_ALIVE_DCIN_WD     = 0x0007424u,

    /* CS35L43 IRQ1_EINT_1 real fault bits (cs35l43.h):
     * bit 31 is DSP_VIRTUAL2_MBOX_WR_EINT1 (normal mailbox write), NOT a short! */
    MEIZU21_CS35L43_IRQ1_FAULT_MASK       = 0x08000000u /* AMP_ERR */
                                          | 0x04000000u /* TEMP_ERR */
                                          | 0x00400000u /* BST_SHORT_ERR */
                                          | 0x00200000u /* BST_DCM_UVP_ERR */
                                          | 0x00100000u,/* BST_OVP_ERR */

    /* AMP_CTRL (0x6000): HPF_PCM_EN (bit 15), VOL_PCM (bits 13:3; 0=0dB, 0x400=mute) */
    MEIZU21_CS35L43_AMP_CTRL_UNMUTE       = 0x00008000u,
    MEIZU21_CS35L43_AMP_CTRL_MUTE         = 0x0000A000u,

    /* AMP_GAIN (0x6C04): AMP_GAIN_ZC (bit 10) | (gain_code << 5) */
    MEIZU21_CS35L43_AMP_GAIN_ZC           = 0x00000400u,

    /* ASPRX1 = slot 0 (bits 5:0), ASPRX2 = slot 1 (bits 13:8) */
    MEIZU21_CS35L43_ASP_RX_SLOTS_STEREO   = 0x00000100u,

    /* Mailbox commands (cs35l43.h) */
    MEIZU21_CS35L43_MBOX_WAKEUP           = 0x02000002u,
    MEIZU21_CS35L43_MBOX_PREVENT_HIB      = 0x02000003u,
    MEIZU21_CS35L43_MBOX_AUDIO_PLAY       = 0x0B000001u,
    MEIZU21_CS35L43_MBOX_AUDIO_PAUSE      = 0x0B000002u,

    /* Halo DSP XM control offsets parsed from m2461-cs35l43-dsp1-spk-prot.wmfw */
    MEIZU21_CS35L43_ALG_PROTECT_LITE      = 0x005F210u,
    MEIZU21_CS35L43_XM_CAL_R_SEL          = 0x0000193u,
    MEIZU21_CS35L43_DEFAULT_CALR          = 9790u,      /* cs35l43-cal.h: 7*8192/5.85714 */
    MEIZU21_CS35L43_ALG_AUDIO_SYS_EXT     = 0x005F224u,
    MEIZU21_CS35L43_XM_ALLOW_ACT_BOOT     = 0x0000024u,

    /* DACPCM1_INPUT sources (cs35l43.h) */
    MEIZU21_CS35L43_SRC_ASPRX1            = 0x08u,      /* Left  -> 0x40 RCV */
    MEIZU21_CS35L43_SRC_ASPRX2            = 0x09u,      /* Right -> 0x41 SPK */
    MEIZU21_CS35L43_SRC_DSP_TX5           = 0x36u,      /* Halo DSP protected output */
};

/* M2461 DTS: vpbr-thld=6, vpbr-max-att=3, vpbr-atk-vol=5, atk-rate=0, wait=0, rel-rate=0. */
static inline uint32_t meizu21Cs35l43VpbrConfig(uint32_t thld, uint32_t maxAtt,
    uint32_t atkVol, uint32_t atkRate, uint32_t wait, uint32_t relRate) {
    return ((relRate & 0x7u) << 21) | ((wait & 0x3u) << 19) | ((atkRate & 0x7u) << 16)
         | ((atkVol & 0xFu) << 12) | ((maxAtt & 0xFu) << 8) | (thld & 0x1Fu);
}

static inline uint32_t meizu21Cs35l43M2461Vpbr(void) {
    return meizu21Cs35l43VpbrConfig(6u, 3u, 5u, 0u, 0u, 0u);
}

static inline uint32_t meizu21Cs35l43AspControl2(uint32_t slotBits) {
    /* I2S consumer (fmt=2, master/force/invert all 0), symmetric RX/TX slot width. */
    return ((slotBits & 0xFFu) << 24) | ((slotBits & 0xFFu) << 16) | (2u << 8);
}

static inline uint32_t meizu21Cs35l43BypassSrc(uint8_t i2cAddr) {
    return (i2cAddr == 0x41u) ? MEIZU21_CS35L43_SRC_ASPRX2 : MEIZU21_CS35L43_SRC_ASPRX1;
}

static inline uint32_t meizu21Cs35l43GainVal(uint32_t code) {
    return MEIZU21_CS35L43_AMP_GAIN_ZC | ((code & 0x1Fu) << 5);
}

static inline bool meizu21Cs35l43HasRealFault(uint32_t irq1Eint1) {
    return (irq1Eint1 & MEIZU21_CS35L43_IRQ1_FAULT_MASK) != 0u;
}
#endif
