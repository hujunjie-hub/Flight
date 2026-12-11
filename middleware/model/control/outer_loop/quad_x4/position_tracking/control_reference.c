#include "attitude_rate_control/controller_internal.h"
#include <math.h>

/* The single local-time conversion used by production and by the M5-06 test
   hooks. `seconds_per_us` is normally 1e-6f; a test may pass a deliberately
   wrong scale to exercise the gamma_2 check. */
float control_reference_convert_local_time_ex(uint64_t local_us,
                                              float seconds_per_us,
                                              double additive_seconds)
{
  float base = (float)local_us * seconds_per_us;
  if (additive_seconds == 0.0) return base;
  return (float)((double)base + additive_seconds);
}

float control_reference_convert_local_time(uint64_t local_us,
                                           float seconds_per_us)
{
  return control_reference_convert_local_time_ex(local_us, seconds_per_us, 0.0);
}

/* C-side gamma_2 predicate. The exact reference is local_us/1e6. */
uint8_t control_reference_time_within_gamma2(float local_seconds,
                                             uint64_t local_us)
{
  double nu2 = 2.0 * 0x1p-24;
  double gamma2;
  double exact;
  double bound;
  nu2 = nextafter(nu2, INFINITY);
  gamma2 = nu2 / (1.0 - nu2);
  gamma2 = nextafter(gamma2, INFINITY);
  exact = (double)local_us / 1000000.0;
  bound = nextafter(gamma2 * exact, INFINITY);
  return (uint8_t)(fabs((double)local_seconds - exact) <= bound);
}

#ifndef FLIGHT_MBD_CONTROL_REFERENCE
Status control_reference_grid(const MotionReference *ref, uint32_t *step_us_out)
{
  if (!ref || !step_us_out || ref->point_count != PRODUCT_PREVIEW_COUNT ||
      ref->anchor.offset_us)
    return STATUS_INVALID_ARGUMENT;
  const uint32_t step_us = ref->points[0].offset_us;
  if (step_us != PRODUCT_PREVIEW_STEP_US && step_us != PRODUCT_ROUTE_PREVIEW_STEP_US)
    return STATUS_INVALID_ARGUMENT;
  for (unsigned i = 0; i < ref->point_count; ++i)
    if (ref->points[i].offset_us != (i + 1) * step_us)
      return STATUS_INVALID_ARGUMENT;
  *step_us_out = step_us;
  return STATUS_OK;
}

static Status locate_on_grid(const MotionReference *ref, uint64_t time,
                             uint32_t step_us, const MotionReferencePoint **a,
                             const MotionReferencePoint **b, float *local_seconds)
{
  if (time < ref->header.timestamp_sample_us)
    return STATUS_INVALID_ARGUMENT;
  const uint64_t offset = time - ref->header.timestamp_sample_us;
  const uint32_t horizon_us = step_us * ref->point_count;
  if (offset > horizon_us)
    return STATUS_STALE_DATA;
  const unsigned i = offset == horizon_us ? ref->point_count - 1u
                                         : (unsigned)offset / step_us;
  *a = i ? &ref->points[i - 1] : &ref->anchor;
  *b = &ref->points[i];
  if (((*a)->point.valid_mask & 31u) != 31u ||
      ((*b)->point.valid_mask & 31u) != 31u ||
      ((*a)->valid_mask & 31u) != 31u || ((*b)->valid_mask & 31u) != 31u)
    return STATUS_INVALID_ARGUMENT;
  if (!finite_array((*a)->point.position_ned_m, 11) ||
      !finite_array((*b)->point.position_ned_m, 11))
    return STATUS_NUMERIC_ERROR;
  *local_seconds = control_reference_convert_local_time(
      offset - (*a)->offset_us, 1e-6f);
  return STATUS_OK;
}

/* The M5-06 time-error hooks share the same segment and time calculations. */
Status control_reference_locate_segment(const MotionReference *ref, uint64_t time,
                                        const MotionReferencePoint **a,
                                        const MotionReferencePoint **b,
                                        float *local_seconds,
                                        uint32_t *step_us_out)
{
  uint32_t step_us;
  if (!a || !b || !local_seconds || !step_us_out)
    return STATUS_INVALID_ARGUMENT;
  Status status = control_reference_grid(ref, &step_us);
  if (status == STATUS_OK)
    status = locate_on_grid(ref, time, step_us, a, b, local_seconds);
  if (status == STATUS_OK)
    *step_us_out = step_us;
  return status;
}

/* Quintic Hermite coefficients in actual seconds. Production and the M5-06 test
   hooks both call this function, so there is exactly one coefficient formula. */
void control_reference_hermite_coefficients(const float p0[3], const float v0[3],
                                            const float a0[3], const float p1[3],
                                            const float v1[3], const float a1[3],
                                            float h, float c[3][6]) {
  unsigned j;
  for (j = 0; j < 3; ++j) {
    float d = (p1[j] - p0[j]) - h * v0[j] - .5f * h * h * a0[j];
    float v = v1[j] - v0[j] - h * a0[j];
    float ac = a1[j] - a0[j];
    c[j][0] = p0[j];
    c[j][1] = v0[j];
    c[j][2] = .5f * a0[j];
    c[j][3] = 10 * d / (h * h * h) - 4 * v / (h * h) + ac / (2 * h);
    c[j][4] = -15 * d / (h * h * h * h) + 7 * v / (h * h * h) - ac / (h * h);
    c[j][5] = 6 * d / (h * h * h * h * h) - 3 * v / (h * h * h * h) +
              ac / (2 * h * h * h);
  }
}

Status control_sample_reference_on_grid(const MotionReference *ref, uint64_t time,
                                        uint32_t step_us, ProductMotionPoint *out) {
  const MotionReferencePoint *a, *b;
  unsigned j;
  float s, h, c[3][6];
  Status status;
  if (!ref || !out ||
      (step_us != PRODUCT_PREVIEW_STEP_US && step_us != PRODUCT_ROUTE_PREVIEW_STEP_US))
    return STATUS_INVALID_ARGUMENT;
  status = locate_on_grid(ref, time, step_us, &a, &b, &s);
  if (status != STATUS_OK)
    return status;
  h = step_us * 1e-6f;
  memset(out, 0, sizeof(*out));
  out->valid_mask = 31;
  control_reference_hermite_coefficients(a->point.position_ned_m,
                                         a->point.velocity_ned_mps,
                                         a->point.acceleration_ned_mps2,
                                         b->point.position_ned_m,
                                         b->point.velocity_ned_mps,
                                         b->point.acceleration_ned_mps2,
                                         h, c);
  for (j = 0; j < 3; ++j) {
    out->position_ned_m[j] =
        ((((c[j][5] * s + c[j][4]) * s + c[j][3]) * s + c[j][2]) * s +
         c[j][1]) * s + c[j][0];
    out->velocity_ned_mps[j] =
        (((5 * c[j][5] * s + 4 * c[j][4]) * s + 3 * c[j][3]) * s +
         2 * c[j][2]) * s + c[j][1];
    out->acceleration_ned_mps2[j] =
        ((20 * c[j][5] * s + 12 * c[j][4]) * s + 6 * c[j][3]) * s +
        2 * c[j][2];
  }
  {
    float dy = remainderf(b->point.yaw_rad - a->point.yaw_rad, 6.28318530718f),
          z = s / h;
    float y0 = a->point.yaw_rad, w0 = a->point.yaw_rate_radps,
          w1 = b->point.yaw_rate_radps;
    out->yaw_rad = y0 + (3 * z * z - 2 * z * z * z) * dy +
                   (z - 2 * z * z + z * z * z) * h * w0 +
                   (-z * z + z * z * z) * h * w1;
    out->yaw_rate_radps = (6 * z - 6 * z * z) * dy / h +
                          (1 - 4 * z + 3 * z * z) * w0 +
                          (-2 * z + 3 * z * z) * w1;
  }
  return finite_array(out->position_ned_m, 11) ? STATUS_OK
                                                  : STATUS_NUMERIC_ERROR;
}

Status control_sample_reference(const MotionReference *ref, uint64_t time,
                                ProductMotionPoint *out)
{
  uint32_t step_us;
  const Status status = control_reference_grid(ref, &step_us);
  return status == STATUS_OK ? control_sample_reference_on_grid(ref, time, step_us, out)
                             : status;
}
#endif
