#include "parameter_store.h"
#include "mavlink/parameters/ground_parameters.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

static float values[GROUND_PARAMETER_COUNT];
static uint16_t exposed_indices[GROUND_PARAMETER_COUNT];
static unsigned exposed_count;
static bool catalog_initialized;
static int (*apply_hook)(const ProductControllerConfigPayload *payload);
static void (*value_hook)(unsigned index);

static int is_rc_setup(const char *name)
{
    return strncmp(name, "RC_MODE_", 8u) == 0 || strncmp(name, "RC_AUX_", 7u) == 0 ||
           strncmp(name, "RC_REV_", 7u) == 0;
}

/* Expose tuning and RC setup over MAVLink. Calibration results are owned by
 * the calibration commands, and geometry is part of the compiled model. */
static int parameter_is_exposed(unsigned index)
{
    const char *name = ground_parameters[index].name;
    return strncmp(name, "CTL_", 4u) == 0 || strcmp(name, "VEH_MASS") == 0 || is_rc_setup(name);
}

static void build_exposed_indices(void)
{
    exposed_count = 0;
    for (unsigned index = 0; index < GROUND_PARAMETER_COUNT; ++index) {
        if (parameter_is_exposed(index))
            exposed_indices[exposed_count++] = (uint16_t)index;
    }
}

void parameter_store_init(const ProductControllerConfigPayload *initial)
{
    /* Reinstall the controller payload at each runtime start. Calibrations
     * and RC setup belong to the board session and survive a software restart. */
    for (unsigned index = 0; index < GROUND_PARAMETER_COUNT; ++index) {
        const char *name = ground_parameters[index].name;
        if (catalog_initialized &&
            (strncmp(name, "CAL_", 4u) == 0 || strncmp(name, "RC_", 3u) == 0))
            continue;
        values[index] = ground_parameters[index].value;
    }
    ground_values_from_payload(values, initial);
    build_exposed_indices();
    apply_hook = 0;
    value_hook = 0;
    catalog_initialized = true;
}

unsigned parameter_store_exposed_count(void)
{
    if (exposed_count == 0u)
        build_exposed_indices();
    return exposed_count;
}

unsigned parameter_store_exposed_at(unsigned ordinal)
{
    if (exposed_count == 0u)
        build_exposed_indices();
    return ordinal < exposed_count ? exposed_indices[ordinal] : UINT16_MAX;
}

int parameter_store_find_exposed(const char *name)
{
    const int index = parameter_store_find(name);
    return index >= 0 && parameter_is_exposed((unsigned)index) ? index : -1;
}

int parameter_store_exposed_ordinal(unsigned index)
{
    if (exposed_count == 0u)
        build_exposed_indices();
    for (unsigned ordinal = 0; ordinal < exposed_count; ++ordinal) {
        if (exposed_indices[ordinal] == index)
            return (int)ordinal;
    }
    return -1;
}

unsigned parameter_store_count(void)
{
    return GROUND_PARAMETER_COUNT;
}

const char *parameter_store_name(unsigned index)
{
    return index < GROUND_PARAMETER_COUNT ? ground_parameters[index].name : "";
}

float parameter_store_value(unsigned index)
{
    return index < GROUND_PARAMETER_COUNT ? values[index] : 0.0f;
}

int parameter_store_writable(unsigned index)
{
    return index < GROUND_PARAMETER_COUNT && ground_parameters[index].writable;
}

int parameter_store_find(const char *name)
{
    for (unsigned index = 0; index < GROUND_PARAMETER_COUNT; ++index) {
        if (!strncmp(name, ground_parameters[index].name, 16))
            return (int)index;
    }
    return -1;
}

void parameter_store_set_apply_hook(int (*hook)(const ProductControllerConfigPayload *payload))
{
    apply_hook = hook;
}

void parameter_store_set_value_hook(void (*hook)(unsigned index))
{
    value_hook = hook;
}

int parameter_store_store(unsigned index, float value)
{
    if (index >= GROUND_PARAMETER_COUNT || !parameter_store_writable(index))
        return 0;
    if (!isfinite(value) || value < ground_parameters[index].minimum ||
        value > ground_parameters[index].maximum)
        return 0;
    values[index] = value;
    return 1;
}

static int valid_rc_setup(const char *name, float value)
{
    return value == truncf(value) && (strcmp(name, "RC_MODE_CH") != 0 || value == 0.0f || value >= 5.0f);
}

int parameter_store_set(unsigned index, float value)
{
    ProductControllerConfigPayload payload = {0};
    if (index >= GROUND_PARAMETER_COUNT || !parameter_store_writable(index))
        return 0;
    if (!isfinite(value) || value < ground_parameters[index].minimum ||
        value > ground_parameters[index].maximum)
        return 0;
    const char *name = ground_parameters[index].name;
    if (is_rc_setup(name)) {
        if (!valid_rc_setup(name, value))
            return 0;
        if (values[index] != value) {
            values[index] = value;
            if (value_hook)
                value_hook(index);
        }
        return 1;
    }
    if (values[index] == value)
        return 1;
    const float previous = values[index];
    values[index] = value;
    ground_payload_from_values(&payload, values);
    /* A rejected apply (armed, or an invalid combination such as a
     * non-positive-definite inertia tensor) rolls the single value back.
     * A deferred apply (runtime not started yet) keeps the session value; the
     * next runtime start consumes the compiled payload, so no active control
     * path ever sees an unapplied value. */
    const int applied = apply_hook ? apply_hook(&payload) : 0;
    if (applied == 1) {
        values[index] = previous;
        return 0;
    }
    if (value_hook)
        value_hook(index);
    return 1;
}

/* The version 1 prefix is immutable. Version 2 appends RC setup. */
static const char calibration_names[][16] = {
    "CAL_GYRO_X", "CAL_GYRO_Y", "CAL_GYRO_Z", "CAL_GYRO_OK",
    "CAL_ACC_X", "CAL_ACC_Y", "CAL_ACC_Z", "CAL_ACC_SX", "CAL_ACC_SY", "CAL_ACC_SZ", "CAL_ACC_OK",
    "CAL_MAG_X", "CAL_MAG_Y", "CAL_MAG_Z", "CAL_MAG_SX", "CAL_MAG_SY", "CAL_MAG_SZ", "CAL_MAG_OK",
    "CAL_LVL_ROLL", "CAL_LVL_PITCH", "CAL_LVL_OK", "CAL_BARO_P0",
    "RC_MIN_1", "RC_MAX_1", "RC_TRIM_1", "RC_MIN_2", "RC_MAX_2", "RC_TRIM_2",
    "RC_MIN_3", "RC_MAX_3", "RC_TRIM_3", "RC_MIN_4", "RC_MAX_4", "RC_TRIM_4", "RC_CAL_OK",
    "RC_REV_1", "RC_REV_2", "RC_REV_3", "RC_REV_4",
    "RC_MODE_CH", "RC_MODE_1", "RC_MODE_2", "RC_MODE_3", "RC_MODE_4", "RC_MODE_5", "RC_MODE_6",
    "RC_AUX_6", "RC_AUX_7", "RC_AUX_8", "RC_AUX_9", "RC_AUX_10", "RC_AUX_11",
    "RC_AUX_12", "RC_AUX_13", "RC_AUX_14", "RC_AUX_15", "RC_AUX_16",
};
enum {
    CALIBRATION_COUNT = sizeof(calibration_names) / sizeof(calibration_names[0]),
    CALIBRATION_HEADER = 16,
    CALIBRATION_V1_COUNT = 35,
    CALIBRATION_V1_BYTES = CALIBRATION_HEADER + 4 * CALIBRATION_V1_COUNT,
    CALIBRATION_BYTES = CALIBRATION_HEADER + 4 * CALIBRATION_COUNT
};
CONTRACT_STATIC_ASSERT(sizeof(float) == 4u, "calibration storage requires binary32");

static uint32_t calibration_word(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static void write_calibration_word(uint8_t *bytes, uint32_t word)
{
    for (unsigned i = 0; i < 4; ++i)
        bytes[i] = (uint8_t)(word >> (8u * i));
}

size_t parameter_store_encode_calibration(const uint32_t uid[3], uint8_t *bytes, size_t capacity)
{
    if (!catalog_initialized || !uid || !bytes || capacity < CALIBRATION_BYTES)
        return 0u;
    write_calibration_word(bytes, 2u);
    for (unsigned i = 0; i < 3; ++i)
        write_calibration_word(bytes + 4u * (i + 1u), uid[i]);
    for (unsigned i = 0; i < CALIBRATION_COUNT; ++i) {
        const int index = parameter_store_find(calibration_names[i]);
        if (index < 0)
            return 0u;
        uint32_t word;
        memcpy(&word, &values[index], sizeof(word));
        write_calibration_word(bytes + CALIBRATION_HEADER + 4u * i, word);
    }
    return CALIBRATION_BYTES;
}

int parameter_store_restore_calibration(const uint32_t uid[3], const uint8_t *bytes, size_t length)
{
    if (!catalog_initialized || !uid || !bytes || length < CALIBRATION_HEADER)
        return 0;
    const uint32_t version = calibration_word(bytes);
    const bool legacy = version == 1u && length == CALIBRATION_V1_BYTES;
    if (!legacy && (version != 2u || length != CALIBRATION_BYTES))
        return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (calibration_word(bytes + 4u * (i + 1u)) != uid[i])
            return 0;

    unsigned indices[CALIBRATION_COUNT];
    float restored[CALIBRATION_COUNT];
    for (unsigned i = 0; i < CALIBRATION_COUNT; ++i) {
        const int index = parameter_store_find(calibration_names[i]);
        const char *name = calibration_names[i];
        if (index < 0 || !parameter_store_writable((unsigned)index))
            return 0;
        if (legacy && i >= CALIBRATION_V1_COUNT) {
            restored[i] = ground_parameters[index].value;
        } else {
            const uint32_t word = calibration_word(bytes + CALIBRATION_HEADER + 4u * i);
            memcpy(&restored[i], &word, sizeof(word));
        }
        const float value = restored[i];
        if (!isfinite(value) || value < ground_parameters[index].minimum ||
            value > ground_parameters[index].maximum ||
            ((strstr(name, "_OK") || strncmp(name, "RC_REV_", 7u) == 0) &&
             value != 0.0f && value != 1.0f) ||
            (is_rc_setup(name) && !valid_rc_setup(name, value)))
            return 0;
        indices[i] = (unsigned)index;
    }
    /* Throttle legitimately uses a trim at the minimum endpoint. */
    for (unsigned i = CALIBRATION_V1_COUNT - 13u; i < CALIBRATION_V1_COUNT - 1u; i += 3u)
        if (restored[i] >= restored[i + 1u] ||
            restored[i + 2u] < restored[i] || restored[i + 2u] > restored[i + 1u])
            return 0;
    for (unsigned i = 0; i < CALIBRATION_COUNT; ++i)
        values[indices[i]] = restored[i];
    return 1;
}
