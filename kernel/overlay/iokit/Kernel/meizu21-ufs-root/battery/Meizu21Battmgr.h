/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* PMIC GLINK battery protocol for Meizu 21 (M2461).
 * Property IDs, SET opcode (0x31), shutdown notify (0x47), and SOC linearization
 * verified against a934734/meizu21-kernel (qti_battery_charger.c, mz_soc_linearize.c). */
#ifndef MEIZU21_BATTMGR_H
#define MEIZU21_BATTMGR_H
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum {
    Meizu21BmCapacity, Meizu21BmPresent, Meizu21BmStatus, Meizu21BmUsbOnline,
    Meizu21BmVoltage, Meizu21BmTemperature, Meizu21BmCurrent,
    Meizu21BmCharge, Meizu21BmFull, Meizu21BmDesign, Meizu21BmCycles,
    Meizu21BmChgLimMax, Meizu21BmFields
};
#define MEIZU21_BM_REQUIRED ((1u << Meizu21BmCapacity) | (1u << Meizu21BmPresent) | (1u << Meizu21BmStatus) | (1u << Meizu21BmUsbOnline))
#define MEIZU21_BM_OWNER 32778u
#define MEIZU21_BM_REQUEST_BYTES 24u
#define MEIZU21_BM_SHUTDOWN_BYTES 12u
#define MEIZU21_BM_FRESH_MS 15000u
#define MEIZU21_BM_OP_SET 0x31u
#define MEIZU21_BM_OP_SHUTDOWN 0x47u
#define MEIZU21_BM_PROP_CHG_CTRL_LIM 10u
enum {Meizu21BmIgnored=0, Meizu21BmAnswer=1, Meizu21BmCycleDone=2, Meizu21BmNotification=4};
typedef struct {
    int32_t value[Meizu21BmFields], pending[Meizu21BmFields];
    uint32_t valid, pending_valid, cursor;
    uint64_t sampled_ms, pending_first_ms;
    uint8_t active, awaiting;
    uint32_t responses, errors, ignored, timeouts, cycles, notifications;
} Meizu21Battmgr;
void meizu21_battmgr_init(Meizu21Battmgr *b);
/* A new cycle is refused while one is active. Old readings are never mixed
 * with new replies to manufacture a complete cycle. */
int meizu21_battmgr_begin(Meizu21Battmgr *b);
uint32_t meizu21_battmgr_request(Meizu21Battmgr *b, uint8_t out[MEIZU21_BM_REQUEST_BYTES]);
uint32_t meizu21_battmgr_subscribe(uint8_t out[28]);
/* Build BC_BATTERY_STATUS_SET for BATT_CHG_CTRL_LIM (FCC limit in uA) and BC_SHUTDOWN_NOTIFY. */
uint32_t meizu21_battmgr_set_charge_limit(uint8_t out[MEIZU21_BM_REQUEST_BYTES], uint32_t fcc_ua);
uint32_t meizu21_battmgr_shutdown_notify(uint8_t out[MEIZU21_BM_SHUTDOWN_BYTES]);
/* Meizu 21 Flyme 12.6 SOC linearization (mz_soc_linearize.c, FAST_SOC_JUMP = 9799). */
uint32_t meizu21_battery_soc_mapping(uint32_t raw_soc);
/* Thermal charge-current mitigation policy (hysteresis 2 C, returns target FCC in uA). */
uint32_t meizu21_battmgr_thermal_fcc_ua(uint32_t prev_tier, int32_t batt_temp_centi_c, int32_t batt_temp_valid,
                                        int32_t soc_max_deci_c, uint32_t max_fcc_ua, uint32_t *next_tier_out);
int meizu21_battmgr_receive(Meizu21Battmgr *b, const uint8_t *data, uint32_t length, uint64_t now_ms);
int meizu21_battmgr_timeout(Meizu21Battmgr *b, uint64_t now_ms);
/* A timed-out optional property must not be requested again in this channel
 * generation: the wire format has no transaction ID for a delayed reply. */
int meizu21_battmgr_skip_optional(Meizu21Battmgr *b, uint64_t now_ms);
void meizu21_battmgr_disconnect(Meizu21Battmgr *b);
int meizu21_battmgr_fresh(const Meizu21Battmgr *b, uint64_t now_ms);
#ifdef __cplusplus
}
#endif
#endif
