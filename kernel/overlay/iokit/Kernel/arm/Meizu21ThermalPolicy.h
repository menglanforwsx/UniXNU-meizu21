/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * TSENS v2 format: Linux drivers/thermal/qcom/tsens-v2.c.
 * Sensor banks, assignments, and trips verified against Meizu 21 (M2461)
 * Flyme 12.6 runtime DTS (a934734/meizu21-kernel dt/m2461-flyme12.6-v2.dts).
 */
#ifndef MEIZU21_THERMAL_POLICY_H
#define MEIZU21_THERMAL_POLICY_H
#include <stdint.h>
struct Meizu21ThermalPolicy { unsigned cap, cool; bool ready, limited; };
static inline bool meizu21TsensDecode(uint32_t raw, int *deciC) {
    if (!deciC || !(raw & (1u << 21))) return false;
    int value = (int)(raw & 0xfff);
    if (value & 0x800) value -= 0x1000;
    if (value < -400 || value > 1500) return false;
    *deciC = value;
    return true;
}
struct Meizu21TsensSample { uint32_t raw; unsigned reads; bool timeout; };
/* TSENS drops VALID while updating a sample. MiCode's get_temp_tsens_valid
 * waits for it with a 20 ms bound. Never substitute an old temperature or
 * interpret the temperature bits of an invalid sample. Caller owns the wait.
 */
template<class Read, class Clock, class Pause>
static bool meizu21TsensRead(Read read, Clock now, Pause pause, uint64_t deadline,
    int *deciC, Meizu21TsensSample *sample) {
    if (!deciC || !sample) return false;
    *sample={};
    for (;;) {
        sample->raw=read();++sample->reads;
        if (sample->raw & (1u<<21)) return meizu21TsensDecode(sample->raw,deciC);
        if (now()>=deadline) { sample->timeout=true;return false; }
        pause();
    }
}
/* Called at 100 ms active (1000 ms screen-off) intervals. Invalid/missing sensors
 * immediately select the lowest factory OPP. A cool first valid sample admits the
 * full range. Above trip remove one OPP per sample; below trip-hyst restore at most
 * one OPP per 10 cool samples. At emergency (108 C CPU, 115 C GPU/DDR) drop to lowest OPP. */
static inline unsigned meizu21ThermalChooseEx(Meizu21ThermalPolicy *p,
    unsigned levels, bool valid, int deciC, int trip, int hyst, int emergency) {
    if (!p || !levels) return 0;
    if (!valid) { p->cap=1; p->cool=0; p->limited=true; return 1; }
    if (!p->ready) {
        p->ready=true;
        if (!p->limited && deciC<trip) p->cap=levels;
    }
    if (!p->cap) p->cap=1;
    if (p->cap>levels) p->cap=levels;
    if (deciC>=emergency) { p->cap=1; p->cool=0; }
    else if (deciC>=trip) { if(p->cap>1)--p->cap; p->cool=0; }
    else if (deciC<trip-hyst) {
        if (++p->cool>=10) { if(p->cap<levels)++p->cap; p->cool=0; }
    } else p->cool=0;
    return p->cap;
}
static inline unsigned meizu21ThermalChoose(Meizu21ThermalPolicy *p,
    unsigned levels, bool valid, int deciC, int trip) {
    return meizu21ThermalChooseEx(p, levels, valid, deciC, trip, 50, 1080);
}
#endif
