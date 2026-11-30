#ifndef FMS_MODEL_H
#define FMS_MODEL_H

#include "ports/port_api.h"

/* Implemented by the model selected at build time. */
EXTERN_C_BEGIN
Status fms_model_validate(const ProductProfile *profile);
Status fms_model_init(const ProductFmsConfig *config);
Status fms_model_update(const FmsInputView *input, FmsOutputView *output);
Status fms_model_get_health(FmsHealth *output);
Status fms_model_stop(void);
uint32_t fms_model_policy_id(void);
void fms_model_default_config(ProductFmsConfig *config);
Status fms_model_authorize_origin_reset(const ContractHeader *candidate, uint32_t next_origin_id, EstimatorResetRequest *request);
Status fms_model_configure_product_geofence(const ProductGeofenceConfig *config);
#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Test-only bench hook (FLIGHT_BENCH_CLOSED_LOOP bench image only): while
 * enabled and the airframe stays DISARMED, M4 accepts a pilot mode, latches
 * pilot authority from fresh operator input and signs the CONTROL_ACTIVE
 * permit for the real M5 reference. Product builds never define the macro and
 * never link this symbol. */
void fms_model_bench_closed_loop(uint8_t enable);
#endif
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
/* Supplied only by a local Host fixture with an independently surveyed pose
 * and verified stationary interval. No transport or M3 output provides this. */
typedef struct {
  NavigationSnapshot reference;
  uint64_t stationary_since_us;
} HostGroundRecoveryEvidence;
Status fms_model_authorize_host_ground_recovery(const NavigationSnapshot *current,
    const HostGroundRecoveryEvidence *evidence, EstimatorResetRequest *request);
#endif
EXTERN_C_END

#endif
