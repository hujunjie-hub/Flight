#ifndef FMS_MODEL_H
#define FMS_MODEL_H

#include "ports/port_api.h"

/* Implemented by the model selected at build time. */
EXTERN_C_BEGIN
Status fms_model_validate(const ProductProfile *profile);
Status fms_model_init(const ProductFmsConfig *config);
Status fms_model_update(const FmsInputView *input, FmsOutputView *output);
void fms_model_confirm_revocation(const ActuationPermit *accepted);
Status fms_model_get_health(FmsHealth *output);
Status fms_model_stop(void);
uint32_t fms_model_policy_id(void);
void fms_model_default_config(ProductFmsConfig *config);
Status fms_model_authorize_origin_reset(const ContractHeader *candidate, uint32_t next_origin_id, EstimatorResetRequest *request);
Status fms_model_configure_product_geofence(const ProductGeofenceConfig *config);
#ifdef FLIGHT_GCS_SIGNING_ENABLED
Status fms_model_replace_operational_fences(const ProductGeofenceSnapshot *fences, uint16_t count,
                                            const NavigationSnapshot *nav);
#endif
#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Test-only bench hook (FLIGHT_BENCH_CLOSED_LOOP bench image only): while
 * enabled and the airframe stays DISARMED, M4 accepts a pilot mode, latches
 * pilot authority from fresh operator input and signs the CONTROL_ACTIVE
 * permit for the real M5 reference. Product builds never define the macro and
 * never link this symbol. */
void fms_model_bench_closed_loop(uint8_t enable);
#endif
EXTERN_C_END

#endif
