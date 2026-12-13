#include "sample_acquisition/battery_voltage.h"
#include "fms_contract/fms_contract.h"

enum { CONFIRM_SAMPLES = 3u };

static uint8_t dwell(uint8_t previous, bool evidence)
{
    return evidence ? (previous < CONFIRM_SAMPLES ? previous + 1u : previous) : 0u;
}

void battery_voltage_note_gap(BatteryVoltageDebounce *filter)
{
    filter->critical = 0u;
    filter->low = 0u;
    filter->normal = 0u;
}

uint8_t battery_voltage_update(BatteryVoltageDebounce *filter, uint32_t mv, bool armed,
                               uint32_t arm_mv, uint32_t low_mv, uint32_t critical_mv)
{
    const bool critical = mv <= critical_mv;
    const bool low = mv <= low_mv || (!armed && mv < arm_mv);
    filter->critical = dwell(filter->critical, critical);
    filter->low = dwell(filter->low, low);
    filter->normal = dwell(filter->normal, !low);

    /* A fresh unsafe voltage blocks arming immediately. In flight, count
     * low-or-worse samples together so alternation across the critical
     * threshold cannot indefinitely preserve a NORMAL classification. */
    if (filter->critical == CONFIRM_SAMPLES || (!armed && critical)) {
        filter->state = ENERGY_CRITICAL;
    } else if ((filter->low == CONFIRM_SAMPLES || (!armed && low)) &&
               filter->state != ENERGY_CRITICAL) {
        filter->state = ENERGY_LOW;
    } else if (filter->normal == CONFIRM_SAMPLES) {
        filter->state = ENERGY_NORMAL;
    }
    /* An unsafe sample awaiting confirmation must not extend the previous
     * NORMAL lease. The consumer can keep that evidence only until expiry. */
    if (low && filter->state == ENERGY_NORMAL)
        return ENERGY_UNKNOWN;
    return filter->state;
}
