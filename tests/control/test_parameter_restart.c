#include "parameter_store.h"

#include <assert.h>
#include <stdio.h>

int main(void)
{
    ProductControllerConfigPayload initial = {0};
    initial.mass_kg = 2.0f;
    parameter_store_init(&initial);

    const int mag_ok = parameter_store_find("CAL_MAG_OK");
    const int mag_bias = parameter_store_find("CAL_MAG_X");
    const int rc_trim = parameter_store_find("RC_TRIM_1");
    const int mass = parameter_store_find("VEH_MASS");
    assert(mag_ok >= 0 && mag_bias >= 0 && rc_trim >= 0 && mass >= 0);
    assert(parameter_store_value((unsigned)mag_ok) == 0.0f);
    assert(parameter_store_store((unsigned)mag_ok, 1.0f));
    assert(parameter_store_store((unsigned)mag_bias, -9.25f));
    assert(parameter_store_store((unsigned)rc_trim, 1000.0f));
    assert(parameter_store_store((unsigned)mass, 3.0f));

    parameter_store_init(&initial);
    assert(parameter_store_value((unsigned)mag_ok) == 1.0f);
    assert(parameter_store_value((unsigned)mag_bias) == -9.25f);
    assert(parameter_store_value((unsigned)rc_trim) == 1000.0f);
    assert(parameter_store_value((unsigned)mass) == 2.0f);
    const uint32_t uid[] = {123u, 456u, 789u};
    const uint32_t other_uid[] = {123u, 456u, 790u};
    uint8_t stored[256];
    const size_t length = parameter_store_encode_calibration(uid, stored, sizeof(stored));
    assert(length > 0 && length <= sizeof(stored));
    assert(parameter_store_store((unsigned)mag_ok, 0.0f));
    assert(parameter_store_store((unsigned)mag_bias, 4.0f));
    assert(!parameter_store_restore_calibration(other_uid, stored, length));
    assert(!parameter_store_restore_calibration(uid, stored, length - 4u));
    assert(parameter_store_value((unsigned)mag_bias) == 4.0f);
    assert(parameter_store_restore_calibration(uid, stored, length));
    assert(parameter_store_value((unsigned)mag_ok) == 1.0f);
    assert(parameter_store_value((unsigned)mag_bias) == -9.25f);
    /* Corrupt the final value with NaN. Earlier fields must stay untouched. */
    stored[length - 4u] = 0u;
    stored[length - 3u] = 0u;
    stored[length - 2u] = 0xc0u;
    stored[length - 1u] = 0x7fu;
    assert(parameter_store_store((unsigned)mag_bias, 8.0f));
    assert(!parameter_store_restore_calibration(uid, stored, length));
    assert(parameter_store_value((unsigned)mag_bias) == 8.0f);
    puts("Runtime restart preserves board calibration and reinstalls the controller profile: PASS");
    return 0;
}
