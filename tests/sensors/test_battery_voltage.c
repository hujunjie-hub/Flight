#include "sample_acquisition/battery_voltage.h"
#include "fms_contract/fms_contract.h"
#include <assert.h>
#include <stdio.h>

static uint8_t step(BatteryVoltageDebounce *filter, uint32_t mv, bool armed)
{
    /* Synthetic thresholds for the debounce fixture. */
    return battery_voltage_update(filter, mv, armed, 12000u, 11000u, 10000u);
}

int main(void)
{
    BatteryVoltageDebounce filter = {0};
    assert(step(&filter, 12001u, false) == ENERGY_UNKNOWN);
    assert(step(&filter, 12001u, false) == ENERGY_UNKNOWN);
    assert(step(&filter, 12001u, false) == ENERGY_NORMAL);
    assert(step(&filter, 11999u, false) == ENERGY_LOW);
    assert(step(&filter, 9999u, false) == ENERGY_CRITICAL);
    for (unsigned sample = 0; sample < 3u; ++sample)
        (void)step(&filter, 12001u, true);
    assert(filter.state == ENERGY_NORMAL);
    assert(step(&filter, 9999u, true) == ENERGY_NORMAL);
    assert(step(&filter, 10001u, true) == ENERGY_NORMAL);
    assert(step(&filter, 9999u, true) == ENERGY_LOW);
    assert(step(&filter, 9999u, true) == ENERGY_LOW);
    assert(step(&filter, 9999u, true) == ENERGY_CRITICAL);
    puts("Battery voltage arm gate and mixed low/critical debounce: PASS");
}
