#ifndef PARAMETER_STORE_H
#define PARAMETER_STORE_H

#include <stddef.h>
#include "product_contract/product_contract.h"

EXTERN_C_BEGIN

/* Install the controller payload and preserve calibration/RC values in this
 * powered session. The first call loads catalog defaults for those values. */
void parameter_store_init(const ProductControllerConfigPayload *initial);

unsigned parameter_store_count(void);

/* MAVLink exposes controller tuning (CTL_*), read-only VEH_MASS, RC switch mapping
 * and reversal. Calibration results and compiled vehicle geometry stay internal. */
unsigned parameter_store_exposed_count(void);
unsigned parameter_store_exposed_at(unsigned ordinal);
int parameter_store_exposed_ordinal(unsigned index);
int parameter_store_find_exposed(const char *name);

const char *parameter_store_name(unsigned index);
float parameter_store_value(unsigned index);
int parameter_store_writable(unsigned index);
/* Returns the index or -1.  name may be the 16-byte MAVLink param_id. */
int parameter_store_find(const char *name);

/* The runtime installs this hook. It returns 0 when the payload was applied. */
void parameter_store_set_apply_hook(int (*hook)(const ProductControllerConfigPayload *payload));

/* Called after a value was accepted and applied, so services that are not part
 * of ProductControllerConfig (sensor calibration) can pick it up immediately. */
void parameter_store_set_value_hook(void (*hook)(unsigned index));

/* Returns 1 when the value is now active, 0 when it was rejected. */
int parameter_store_set(unsigned index, float value);

/* Store a validated value without running the controller/observer hooks.
 * Calibration services use this to publish a result atomically. */
int parameter_store_store(unsigned index, float value);

/* The tuning record restores writable CTL_* values. */
int parameter_store_is_tuning(unsigned index);
size_t parameter_store_encode_tuning(const uint32_t uid[3], uint32_t config_hash,
                                    uint8_t *bytes, size_t capacity);
int parameter_store_restore_tuning(const uint32_t uid[3], uint32_t config_hash,
                                   const uint8_t *bytes, size_t length,
                                   Status (*apply)(const ProductControllerConfigPayload *));

/* Versioned, board-bound calibration bytes. Restore validates the entire
 * record before changing any catalog value. */
size_t parameter_store_encode_calibration(const uint32_t uid[3], uint8_t *bytes, size_t capacity);
int parameter_store_restore_calibration(const uint32_t uid[3], const uint8_t *bytes, size_t length);

EXTERN_C_END

#endif
