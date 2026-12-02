/*
 * battery_guard.c
 */

#include "battery_guard.h"

#include "config.h"
#include "faults.h"

void battery_guard_init(BatteryGuard *g)
{
    g->v_filtered = 0.0f;
    g->filter_primed = false;
    g->present = false;
    g->present_ms = 0;
    g->under_ms = 0;
    g->critical_ms = 0;
    g->over_ms = 0;
    g->faults = 0;
}

/* Count how long a condition has held; returns true once it has held for limit_ms. */
static bool held_for(uint32_t *timer_ms, bool condition, uint32_t dt_ms, uint32_t limit_ms)
{
    if (!condition) {
        *timer_ms = 0;
        return false;
    }
    if (*timer_ms < limit_ms) *timer_ms += dt_ms;
    return *timer_ms >= limit_ms;
}

void battery_guard_update(BatteryGuard *g, float v_raw, uint32_t dt_ms)
{
    if (!g->filter_primed) {
        g->v_filtered = v_raw;
        g->filter_primed = true;
    } else {
        float alpha = ((float)dt_ms * 0.001f) / (BATT_FILTER_TAU_S + (float)dt_ms * 0.001f);
        g->v_filtered += alpha * (v_raw - g->v_filtered);
    }
    float v = g->v_filtered;

    if (v < BATT_PRESENT_MIN_V) {
        /* No pack: not a fault, but a pack swap clears any latched fault. */
        g->present = false;
        g->present_ms = 0;
        g->under_ms = g->critical_ms = g->over_ms = 0;
        g->faults = 0;
        return;
    }

    if (!g->present) {
        g->present_ms += dt_ms;
        if (g->present_ms >= BATT_PRESENT_SETTLE_MS) g->present = true;
    }

    if (held_for(&g->over_ms, v > BATT_OVERVOLTAGE_V, dt_ms, BATT_OVERVOLTAGE_MS))
        g->faults |= FAULT_BATT_OVERVOLTAGE;
    if (held_for(&g->critical_ms, v < BATT_CRITICAL_V, dt_ms, BATT_CRITICAL_MS))
        g->faults |= FAULT_BATT_CRITICAL;
    if (held_for(&g->under_ms, v < BATT_UNDERVOLTAGE_V, dt_ms, BATT_UNDERVOLTAGE_MS))
        g->faults |= FAULT_BATT_UNDERVOLTAGE;
}

bool battery_guard_outputs_allowed(const BatteryGuard *g)
{
    return g->present && g->faults == 0;
}

bool battery_guard_clear(BatteryGuard *g)
{
    float v = g->v_filtered;
    if (v >= BATT_CLEAR_MIN_V && v < BATT_OVERVOLTAGE_V) {
        g->faults = 0;
        g->under_ms = g->critical_ms = g->over_ms = 0;
    }
    return g->faults == 0;
}

uint32_t battery_guard_flags(const BatteryGuard *g)
{
    uint32_t f = g->faults;
    if (!g->present) f |= STATUS_BATT_ABSENT;
    else if (g->v_filtered < BATT_LOW_WARN_V) f |= STATUS_BATT_LOW;
    return f;
}
