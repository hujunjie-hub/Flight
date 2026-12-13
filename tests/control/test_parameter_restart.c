#include "parameter_store.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static float applied_mass;

static void set_word(uint8_t *bytes, uint32_t word)
{
    for (unsigned i = 0; i < 4u; ++i)
        bytes[i] = (uint8_t)(word >> (8u * i));
}

static Status apply_tuning(const ProductControllerConfigPayload *payload)
{
    applied_mass = payload->mass_kg;
    return STATUS_OK;
}

static Status reject_tuning(const ProductControllerConfigPayload *payload)
{
    (void)payload;
    return STATUS_INVALID_ARGUMENT;
}

int main(void)
{
    ProductControllerConfigPayload initial = {0};
    initial.mass_kg = 2.0f;
    parameter_store_init(&initial);

    const int mag_ok = parameter_store_find("CAL_MAG_OK");
    const int mag_bias = parameter_store_find("CAL_MAG_X");
    const int rc_trim = parameter_store_find("RC_TRIM_1");
    const int mass = parameter_store_find("VEH_MASS");
    const int rc_mode = parameter_store_find("RC_MODE_CH");
    const int rc_aux = parameter_store_find("RC_AUX_8");
    const int rc_reverse = parameter_store_find_exposed("RC_REV_1");
    assert(rc_mode >= 0 && rc_aux >= 0 && rc_reverse >= 0);
    assert(mag_ok >= 0 && mag_bias >= 0 && rc_trim >= 0 && mass >= 0);
    assert(parameter_store_value((unsigned)mag_ok) == 0.0f);
    assert(parameter_store_store((unsigned)mag_ok, 1.0f));
    assert(parameter_store_store((unsigned)mag_bias, -9.25f));
    assert(parameter_store_store((unsigned)rc_trim, 1000.0f));
    assert(!parameter_store_store((unsigned)mass, 3.0f));

    parameter_store_init(&initial);
    assert(parameter_store_value((unsigned)mag_ok) == 1.0f);
    assert(parameter_store_value((unsigned)mag_bias) == -9.25f);
    assert(parameter_store_value((unsigned)rc_trim) == 1000.0f);
    assert(parameter_store_value((unsigned)mass) == 2.0f);
    assert(!parameter_store_set((unsigned)rc_mode, 4.0f));
    assert(parameter_store_set((unsigned)rc_mode, 6.0f));
    assert(parameter_store_set((unsigned)rc_aux, 2.0f));
    assert(!parameter_store_set((unsigned)rc_reverse, 0.5f));
    assert(parameter_store_set((unsigned)rc_reverse, 1.0f));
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
    assert(parameter_store_store((unsigned)rc_reverse, 0.0f));
    assert(parameter_store_set((unsigned)rc_mode, 0.0f));
    assert(parameter_store_set((unsigned)rc_aux, 0.0f));
    assert(parameter_store_restore_calibration(uid, stored, length));
    assert(parameter_store_value((unsigned)rc_mode) == 6.0f);
    assert(parameter_store_value((unsigned)rc_aux) == 2.0f);
    assert(parameter_store_value((unsigned)rc_reverse) == 1.0f);
    stored[0] = 1u;
    assert(parameter_store_restore_calibration(uid, stored, 16u + 35u * 4u));
    assert(parameter_store_value((unsigned)mag_bias) == -9.25f);
    assert(parameter_store_value((unsigned)rc_mode) == 0.0f);
    assert(parameter_store_value((unsigned)rc_aux) == 0.0f);
    assert(parameter_store_value((unsigned)rc_reverse) == 0.0f);
    stored[0] = 2u;
    /* Corrupt the final value with NaN. Earlier fields must stay untouched. */
    stored[length - 4u] = 0u;
    stored[length - 3u] = 0u;
    stored[length - 2u] = 0xc0u;
    stored[length - 1u] = 0x7fu;
    assert(parameter_store_store((unsigned)mag_bias, 8.0f));
    assert(!parameter_store_restore_calibration(uid, stored, length));
    assert(parameter_store_value((unsigned)mag_bias) == 8.0f);
    const int gain = parameter_store_find_exposed("CTL_FB_KP_X");
    assert(gain >= 0);
    /* The fixture's zero-filled payload predates the tuning catalog. Give
     * each tuning field a valid value so the restore checks the whole set. */
    for (unsigned i = 0; i < parameter_store_count(); ++i)
        if (parameter_store_is_tuning(i) && i != (unsigned)mass)
            (void)parameter_store_set(i, 1.0f);
    const int delay = parameter_store_find_exposed("CTL_ACT_DLY");
    const int hover = parameter_store_find_exposed("CTL_HOVER_THR");
    assert(delay >= 0 && hover >= 0);
    assert(parameter_store_set((unsigned)delay, 0.01f));
    assert(parameter_store_set((unsigned)hover, 0.5f));
    assert(parameter_store_find_exposed("VEH_MASS") == mass);
    assert(!parameter_store_set((unsigned)mass, 3.0f));
    assert(parameter_store_set((unsigned)gain, 4.0f));
    const size_t tuning = parameter_store_encode_tuning(uid, 7u, stored, sizeof(stored));
    assert(tuning && tuning <= sizeof(stored));
    assert(stored[0] == 2u && tuning + 4u <= sizeof(stored));
    const int fence = parameter_store_find("SAF_GEOFENCE");
    assert(fence >= 0);
    uint8_t legacy[256];
    memcpy(legacy, stored, 24u);
    set_word(legacy, 1u);
    set_word(legacy + 4u, 0xb1bd679fu);
    set_word(legacy + 24u, 0x40400000u); /* V1 recorded 3 kg. */
    memcpy(legacy + 28u, stored + 24u, tuning - 24u);
    parameter_store_init(&initial);
    assert(!parameter_store_restore_tuning(other_uid, 7u, stored, tuning, apply_tuning));
    assert(!parameter_store_restore_tuning(uid, 8u, stored, tuning, apply_tuning));
    assert(!parameter_store_restore_tuning(uid, 7u, stored, tuning, reject_tuning));
    assert(parameter_store_value((unsigned)mass) == 2.0f);
    assert(parameter_store_restore_tuning(uid, 7u, legacy, tuning + 4u, apply_tuning));
    assert(applied_mass == 2.0f && parameter_store_value((unsigned)mass) == 2.0f);
    assert(parameter_store_value((unsigned)gain) == 4.0f);
    assert(parameter_store_value((unsigned)mag_bias) == 8.0f);
    assert(parameter_store_value((unsigned)fence) == 1.0f);
    assert(parameter_store_set((unsigned)gain, 9.0f));
    assert(parameter_store_restore_tuning(uid, 7u, stored, tuning, apply_tuning));
    assert(parameter_store_value((unsigned)gain) == 4.0f);
    assert(!parameter_store_restore_tuning(uid, 7u, stored, tuning - 24u, apply_tuning));
    memcpy(legacy, stored, tuning);
    set_word(legacy + 4u, 0x4ea207a5u); /* V2 with only the required controller fields. */
    assert(parameter_store_restore_tuning(uid, 7u, legacy, tuning - 24u, apply_tuning));
    assert(parameter_store_value((unsigned)fence) == 0.0f);
    assert(parameter_store_value((unsigned)gain) == 4.0f);
    memset(stored + tuning - 4u, 0xff, 4u);
    assert(!parameter_store_restore_tuning(uid, 7u, stored, tuning, apply_tuning));
    assert(parameter_store_value((unsigned)gain) == 4.0f);
    puts("Calibration and tuning restart, identity, compatibility and all-or-none restore: PASS");
    return 0;
}
