/*
 * battery_guard.h
 *
 * 4S LiPo protection. Pure C, no HAL: feed it the raw pack voltage every
 * control period and it decides whether the motors may run.
 *
 *  - Pack absent (< BATT_PRESENT_MIN_V, e.g. USB-only power or a broken
 *    divider): motors off, not a fault. The pack must then read present
 *    for BATT_PRESENT_SETTLE_MS before motors are allowed again.
 *  - Undervoltage (sustained), critical undervoltage and overvoltage are
 *    LATCHED faults: motors stay off until battery_guard_clear() succeeds
 *    (voltage back in range) or the pack is unplugged (a pack swap).
 *
 * Because an implausible reading in either direction trips a fault, the
 * motor voltage compensation never runs on an untrusted battery reading.
 */

#ifndef INC_BATTERY_GUARD_H_
#define INC_BATTERY_GUARD_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float    v_filtered;
    bool     filter_primed;
    bool     present;
    uint32_t present_ms;
    uint32_t under_ms;
    uint32_t critical_ms;
    uint32_t over_ms;
    uint32_t faults;   /* latched FAULT_BATT_* bits */
} BatteryGuard;

void     battery_guard_init(BatteryGuard *g);
void     battery_guard_update(BatteryGuard *g, float v_raw, uint32_t dt_ms);
bool     battery_guard_outputs_allowed(const BatteryGuard *g);

/* Clears latched battery faults if the filtered voltage is back within
 * [BATT_CLEAR_MIN_V, BATT_OVERVOLTAGE_V). Returns true if nothing is
 * latched afterwards. */
bool     battery_guard_clear(BatteryGuard *g);

/* FAULT_BATT_* | STATUS_BATT_ABSENT | STATUS_BATT_LOW */
uint32_t battery_guard_flags(const BatteryGuard *g);

#endif /* INC_BATTERY_GUARD_H_ */
