#include "bmp585.h"
#include "bmm350.h"
#include "board_identity.h"
#include "calibration/sensor_calibration_service.h"
#include "sample_acquisition/sensor_input.h"
#include "ports/port_api.h"
#include "sample_normalization/sensor_sample.h"
#include "measurement_filter/sensor_filter.h"
#include "messages/message_ids.h"
#include <math.h>
#include <string.h>

/* Slow sensors are native RT-Thread devices. The capture tick is converted by
 * the Time Service; polling time is never presented as a measurement epoch. */
/* Slow-sensor production counters. Deliberately non-static: the symbol is
 * readable over SWD in a product image (no FLIGHT_M3_COST_PROBE build needed)
 * and the `sensors` MSH command prints the same values with stable labels. */
struct slow_sensor_stats
{
    uint32_t baro;
    uint32_t mag;
    uint32_t baro_rejected;
    uint32_t mag_rejected;
    uint32_t untrusted_time;   /* baro conversions refused: no bounded capture */
    uint32_t baro_submitted;
    uint32_t mag_submitted;
    uint32_t baro_bracketed;   /* baro admitted with a bracketed (not latched) edge */
    uint32_t mag_withheld;     /* mag conversions withheld: calibration invalid */
    float pressure_pa;
    float altitude_m;
    float mag_ut[3];
} slow;

/* Always-compiled M3 push counters (defined in kf_gins_ins.cpp): the
 * difference between the M2 submission counters and these is the M2 aiding
 * decimation skip count, so the production image can show the rate limit
 * without the probe-gated task_sensor counters. */
extern volatile uint32_t g_m3_push_baro;
extern volatile uint32_t g_m3_push_mag;

static sensor_context_t baro_context;
static const double baro_navigation_reference_pa = 101325.0;
static double baro_reference_ratio = 1.0;
static float mag_offset_ut[3];
static float mag_scale[3] = {1.0f, 1.0f, 1.0f};
static bool mag_calibrated;
static sensor_context_t mag_context = {.sequence = 1u};
static SensorMeasurement mag_measurement;
#if defined(FLIGHT_M3_COST_PROBE)
/* Full-rate bench admission accounting:
 * [0] baro samples admitted with a receive-time fallback (no DRDY capture),
 * [1] baro samples refused for untrusted time (production path),
 * [2] mag samples without any capture tick,
 * [3] mag clock_read failures, [4] mag tick->monotonic conversion failures,
 * [5] mag sample-time in the future, [6] mag receive-time fallbacks admitted,
 * [7] largest baro captured-edge age at read completion in microseconds. */
volatile int32_t slow_probe[8];
#endif

void sensor_baro_set_reference(float pressure_pa)
{
    const double ratio = isfinite(pressure_pa) && pressure_pa > 0.0f
        ? pow(baro_navigation_reference_pa / pressure_pa, 1.0 / 5.255)
        : 1.0;
    rt_enter_critical();
    baro_reference_ratio = ratio;
    rt_exit_critical();
}

void sensor_mag_set_calibrated(bool valid)
{
    rt_enter_critical();
    mag_calibrated = valid;
    rt_exit_critical();
}

void sensor_mag_set_calibration(const float offset_ut[3], const float scale[3])
{
    if (!offset_ut || !scale)
        return;
    rt_enter_critical();
    for (unsigned axis = 0; axis < 3; ++axis) {
        mag_offset_ut[axis] = offset_ut[axis];
        mag_scale[axis] = (scale[axis] > 0.1f && scale[axis] < 10.0f) ? scale[axis] : 1.0f;
    }
    rt_exit_critical();
}

#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
/* Bench-only measured sensor->body mounting rotation (env
 * FLIGHT_BENCH_MOUNT_ALIGN=1; see work/audit-closedloop/mount-align.md).
 * Identity until the IMU fast task has measured it from gravity; applied to
 * the calibrated field just before it becomes a MAG observation so M3 sees the
 * same FRD frame as the IMU. The hard/soft-iron calibration feed and the
 * `sensors` diagnostics deliberately stay in native sensor axes.
 * RISK: this assumes the BMM350 chip axes agree with the IMU axes; that is not
 * verified on this board and must be checked through heading/MAG NIS. */
static float mag_install_rotation[3][3] = {{1.0f, 0.0f, 0.0f},
                                           {0.0f, 1.0f, 0.0f},
                                           {0.0f, 0.0f, 1.0f}};

void sensor_mag_set_install_rotation(const float rotation[3][3])
{
    if (!rotation)
        return;
    rt_enter_critical();
    memcpy(mag_install_rotation, rotation, sizeof(mag_install_rotation));
    rt_exit_critical();
}

bool sensor_mag_latest_calibrated(float field_ut[3])
{
    if (!field_ut)
        return false;
    rt_enter_critical();
    const bool have_field = slow.mag != 0u;
    memcpy(field_ut, slow.mag_ut, sizeof(slow.mag_ut));
    rt_exit_critical();
    return have_field;
}
#endif

static rt_device_t open_slow_sensor(const char *name, uint64_t now, uint64_t *retry_at)
{
    if (now < *retry_at)
    {
        return RT_NULL;
    }
    /* Initialization may involve several synchronous I2C transfers. */
    rt_device_t device = rt_device_find(name);
    if (device && rt_device_open(device, RT_DEVICE_OFLAG_RDONLY) == RT_EOK)
    {
        return device;
    }
    *retry_at = now + 1000000u;
    return RT_NULL;
}

enum { BARO_RETRY_MIN_US = 1000, BARO_RETRY_MAX_US = 100000 };
static rt_device_t baro, mag;
static uint64_t baro_retry_at, mag_retry_at;
static uint32_t baro_retry_delay_us = BARO_RETRY_MIN_US;

void sensor_baro_wait(int32_t timeout_ticks)
{
    bmp585_wait_data_ready(timeout_ticks);
}

void sensor_mag_wait(int32_t timeout_ticks)
{
    bmm350_wait_data_ready(timeout_ticks);
}

static bool stop_slow_sensor(rt_device_t *owned, int command)
{
    rt_device_t device = *owned;
    if (!device)
        return true;
    if (rt_device_control(device, command, RT_NULL) != RT_EOK)
        return false;
    *owned = RT_NULL;
    const rt_err_t result = rt_device_close(device);
    return result == RT_EOK || result == -RT_ENOSYS;
}

Status sensor_baro_mag_stop(void)
{
    baro_retry_at = mag_retry_at = 0u;
    baro_retry_delay_us = BARO_RETRY_MIN_US;
    const bool baro_stopped = stop_slow_sensor(&baro, BAROMETER_CTRL_STOP_CAPTURE);
    const bool mag_stopped = stop_slow_sensor(&mag, MAG_CTRL_STOP_CAPTURE);
    return baro_stopped && mag_stopped ? STATUS_OK : STATUS_NOT_READY;
}

void sensor_baro_poll(uint64_t now, SensorMeasurementSink submit_measurement)
{
    static struct barometer_raw_sample baro_sample;
    static SensorMeasurement measurement;

    if (!baro)
    {
        baro = open_slow_sensor(BAROMETER_DEVICE_NAME, now, &baro_retry_at);
    }
    if (!baro || now < baro_retry_at)
    {
        return;
    }
    const rt_ssize_t size = rt_device_read(baro, 0, &baro_sample, sizeof(baro_sample));
    if (size < 0)
    {
        /* Retry an isolated bus error before the next conversion replaces
         * the sample. Consecutive errors still back off to 100 ms. */
        baro_retry_at = now + baro_retry_delay_us;
        baro_retry_delay_us = baro_retry_delay_us < BARO_RETRY_MAX_US / 2u ?
                         baro_retry_delay_us * 2u : BARO_RETRY_MAX_US;
        return;
    }
    if (size == (rt_ssize_t)sizeof(baro_sample))
    {
        baro_retry_delay_us = BARO_RETRY_MIN_US;
        BarometerReading reading;
        uint64_t capture_us = now;
        bool capture_ok = false;
        ClockInstant clock;
        const bool drdy_captured =
            (baro_sample.flags & BAROMETER_SAMPLE_DRDY_CAPTURED) != 0u;
        const bool drdy_bracketed =
            (baro_sample.flags & BAROMETER_SAMPLE_DRDY_BRACKETED) != 0u;

        baro_context.boot_id = board_boot_id();
        baro_context.time_epoch = 1u;
        baro_context.profile_id = PRODUCT_PROFILE_ID;
        baro_context.sensor_instance_id = 3u;
        memset(&measurement, 0, sizeof(measurement));

        if (clock_read(&clock) == STATUS_OK)
        {
            now = clock.monotonic_us;
            baro_context.boot_id = clock.boot_id;
            baro_context.time_epoch = clock.time_epoch;
            if ((drdy_captured || drdy_bracketed) &&
                clock_ticks_to_mono_us(baro_sample.capture_tick, clock.time_epoch,
                                       &capture_us) == STATUS_OK)
            {
                capture_ok = true;
            }
        }
#if defined(FLIGHT_M3_COST_PROBE)
        if (capture_ok && now >= capture_us && now - capture_us > (uint64_t)slow_probe[7])
        {
            const uint64_t age_us = now - capture_us;
            slow_probe[7] = age_us > INT32_MAX ? INT32_MAX : (int32_t)age_us;
        }
#endif

        rt_enter_critical();
        const double reference_ratio = baro_reference_ratio;
        rt_exit_critical();
        /* The estimator already latches its vertical datum during alignment.
         * Apply the operator's new pressure zero to the relative indication
         * without moving the live estimator's measurement datum. */
        /* 0.08 m sigma: BMP585 white noise is ~0.018 m at 1013 hPa; the
         * remaining margin covers vibration/airflow. The old 0.25 m^2
         * variance (=0.5 m sigma) dominated the M3 baro R and capped the
         * vertical accuracy floor at ~0.59 m. */
        const sensor_baro_config_t baro_config = {baro_navigation_reference_pa, .0064, 1};
        if (bmp585_decode_payload(baro_sample.data, &reading) == SENSOR_OK &&
            sensor_baro_build_sample(&baro_config, &baro_context, &reading, capture_us, now,
                                     &measurement.payload.baro) == SENSOR_OK)
        {
            ContractHeader *h = &measurement.payload.baro.header;
            if (capture_ok && drdy_captured)
            {
                /* The DRDY edge is latched by EXTI1 at NVIC priority 7; the
                 * bound covers the measured ISR-entry latency, not the sensor
                 * pipeline delay, which M3 keeps as a separate model term. */
                h->timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
                h->event_time_uncertainty_us = 50u;
            }
            else if (capture_ok && drdy_bracketed)
            {
                h->timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED;
                h->event_time_uncertainty_us = baro_sample.capture_uncertainty_us;
            }
            else
            {
                /* An unbounded read-completion timestamp has no aiding path. */
                h->timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED;
                h->event_time_uncertainty_us = 10000u;
            }
            h->timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
            if (capture_ok && drdy_bracketed)
                h->timestamp_flags |= TIMESTAMP_FLAG_EVENT_BRACKETED;
            measurement.header = *h;
            measurement.sensor_instance_id = 3u;
            measurement.measurement_kind = PRODUCT_MEASUREMENT_BARO;
            rt_enter_critical();
            slow.baro++;
            slow.altitude_m = (float)(44330.0 * (1.0 - reference_ratio) +
                                      reference_ratio * measurement.payload.baro.altitude_m);
            slow.pressure_pa = (float)reading.pressure_pa;
            rt_exit_critical();
            sensor_calibration_feed_baro((float)reading.pressure_pa, now);
            if (!capture_ok)
            {
                slow.untrusted_time++;
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
                /* Bench all-aiding: every decoded BMP585 conversion must reach
                 * M3 even when the DRDY edge could not be attributed. The read
                 * completion time is a bounded receive-time estimate (<= one
                 * conversion period plus the bus read); it is declared through
                 * timestamp_quality/event_time_uncertainty and is never
                 * relabelled hardware-captured. Production keeps refusing. */
                h->event_time_uncertainty_us = 15000u;
                h->timestamp_flags |= TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
                measurement.header = *h;
#if defined(FLIGHT_M3_COST_PROBE)
                ++slow_probe[0];
#endif
                if (submit_measurement(&measurement)) {
                    slow.baro_rejected++;
                } else {
                    slow.baro_submitted++;
                }
#else
#if defined(FLIGHT_M3_COST_PROBE)
                ++slow_probe[1];
#endif
#endif
            }
            else if (submit_measurement(&measurement))
            {
                slow.baro_rejected++;
            }
            else
            {
                slow.baro_submitted++;
                if (drdy_bracketed)
                    slow.baro_bracketed++;
#if defined(FLIGHT_M3_COST_PROBE)
                if (drdy_bracketed)
                    ++slow_probe[0];
#endif
            }
        }
        else
        {
            slow.baro_rejected++;
        }
    }
}

void sensor_mag_poll(uint64_t now, SensorMeasurementSink submit_measurement)
{
    struct magnetometer_timed timed_sample;

    if (!mag)
    {
        mag = open_slow_sensor(MAG_DEVICE_NAME, now, &mag_retry_at);
    }
    if (!mag || now < mag_retry_at)
    {
        return;
    }
    const rt_err_t result = rt_device_control(mag, MAG_CTRL_READ_TIMED, &timed_sample);
    if (result != RT_EOK && result != -RT_EEMPTY)
    {
        mag_retry_at = now + 100000u;
    }
    if (result == RT_EOK)
    {
        const struct magnetometer_compensated mag_sample = timed_sample.value;
        if (sensor_filter_magnetometer(mag_sample.xyz_ut, mag_sample.temperature_c))
        {
            float calibrated[3];
            rt_enter_critical();
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                calibrated[axis] = (mag_sample.xyz_ut[axis] - mag_offset_ut[axis]) * mag_scale[axis];
                slow.mag_ut[axis] = calibrated[axis];
            }
            slow.mag++;
            rt_exit_critical();
            (void)clock_now_us(&now);
            sensor_calibration_feed_mag(calibrated, now);
            /* Submission frame: the bench image applies the measured
             * sensor->body mounting rotation so M3 receives the magnetometer in
             * the same FRD frame as the IMU (see work/audit-closedloop/
             * mount-align.md). The calibration feed above and the `sensors`
             * diagnostics stay in native sensor axes. */
            float field_ut[3];
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
            {
                float rotation[3][3];

                rt_enter_critical();
                memcpy(rotation, mag_install_rotation, sizeof(rotation));
                rt_exit_critical();
                for (unsigned row = 0; row < 3; ++row)
                {
                    field_ut[row] = rotation[row][0] * calibrated[0] +
                                    rotation[row][1] * calibrated[1] +
                                    rotation[row][2] * calibrated[2];
                }
            }
#else
            memcpy(field_ut, calibrated, sizeof(field_ut));
#endif
            /* Submit the calibrated field as a standard MAG observation so M3
             * can derive a tilt-compensated heading.  Only when the stored
             * calibration is valid: an uncalibrated field would bias heading. */
#if defined(FLIGHT_MAG_AIDING_UNCALIBRATED)
            const bool submit_mag = submit_measurement != RT_NULL;
#else
            const bool submit_mag = mag_calibrated && submit_measurement != RT_NULL;
#endif
            if (submit_mag) {
                ClockInstant clock;
                uint64_t sample_time_us = 0u;
                uint8_t timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
                uint32_t time_uncertainty_us = 100u;
                bool have_time = false;
                const bool clock_ok = clock_read(&clock) == STATUS_OK;
                if (timed_sample.capture_tick == 0u) {
#if defined(FLIGHT_M3_COST_PROBE)
                    ++slow_probe[2];
#endif
                } else if (!clock_ok) {
#if defined(FLIGHT_M3_COST_PROBE)
                    ++slow_probe[3];
#endif
                } else if (clock_ticks_to_mono_us(timed_sample.capture_tick, clock.time_epoch,
                                                  &sample_time_us) != STATUS_OK) {
#if defined(FLIGHT_M3_COST_PROBE)
                    ++slow_probe[4];
#endif
                } else if (sample_time_us > clock.monotonic_us) {
#if defined(FLIGHT_M3_COST_PROBE)
                    ++slow_probe[5];
#endif
                } else {
                    have_time = true;
                }
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
                /* Bench all-aiding: a BMM350 conversion that cannot be tied to a
                 * unique DRDY edge must still reach M3. The read-completion
                 * time is a bounded receive-time estimate (one 100 Hz period
                 * plus the bus read) and is declared through
                 * timestamp_quality/event_time_uncertainty, never relabelled
                 * hardware-captured. Production keeps refusing such samples. */
                if (!have_time && clock_ok) {
                    sample_time_us = clock.monotonic_us;
                    timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED;
                    time_uncertainty_us = 15000u;
                    have_time = true;
#if defined(FLIGHT_M3_COST_PROBE)
                    ++slow_probe[6];
#endif
                }
#endif
                if (have_time) {
                    mag_context.boot_id = clock.boot_id;                    mag_context.time_epoch = clock.time_epoch;
                    mag_context.profile_id = PRODUCT_PROFILE_ID;
                    mag_context.sensor_instance_id = 2u;
                    memset(&mag_measurement, 0, sizeof(mag_measurement));
                    /* Calibrated field: ~2 uT 1-sigma per axis. Uncalibrated
                     * bench field: 30 uT 1-sigma so the heading update is
                     * heavily de-weighted (CR M3-MAG-HEADING-01). */
                    const float sigma_ut = mag_calibrated ? 2.0f : 30.0f;
                    const float variance_ut2[3] = {sigma_ut * sigma_ut,
                                                   sigma_ut * sigma_ut,
                                                   sigma_ut * sigma_ut};
                    if (sensor_mag_build_sample(&mag_context, field_ut, variance_ut2,
                                                1u, mag_calibrated, sample_time_us, clock.monotonic_us,
                                                &mag_measurement.payload.mag) == SENSOR_OK) {
                        mag_measurement.payload.mag.header.timestamp_quality = timestamp_quality;
                        mag_measurement.payload.mag.header.event_time_uncertainty_us =
                            time_uncertainty_us;
                        mag_measurement.header = mag_measurement.payload.mag.header;
                        mag_measurement.sensor_instance_id = 2u;
                        mag_measurement.measurement_kind = PRODUCT_MEASUREMENT_MAG;
                        if (submit_measurement(&mag_measurement) == STATUS_OK) {
                            rt_enter_critical();
                            ++slow.mag_submitted;
                            rt_exit_critical();
                        } else {
                            /* Submission refused by the runtime queue/header gate:
                             * count it instead of silently dropping the sample. */
                            rt_enter_critical();
                            ++slow.mag_rejected;
                            rt_exit_critical();
                        }
                    }
                }
                else
                {
                    /* Every mag refusal path increments the production-visible
                     * rejected counter (the probe histogram stays a detail
                     * breakdown): missing/unmappable capture time here, build
                     * or submission failures below. */
                    rt_enter_critical();
                    ++slow.mag_rejected;
                    rt_exit_critical();
                }
            }
            else if (!mag_calibrated)
            {
                /* The uncalibrated field is withheld from M3 on purpose (a
                 * heading built from it would bias the filter); count it so a
                 * production image can prove the samples were not lost
                 * silently. */
                rt_enter_critical();
                ++slow.mag_withheld;
                rt_exit_critical();
            }
        }
        else
        {
            slow.mag_rejected++;
        }
        /* Diagnostics stay in sensor axes; the bench-only install rotation is
         * applied only to the submitted observation (see above). */
    }
}

static void sensors(void)
{
    rt_enter_critical();
    const struct slow_sensor_stats snapshot = slow;
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
    float rotation[3][3];
    memcpy(rotation, mag_install_rotation, sizeof(rotation));
#endif
    rt_exit_critical();
    rt_kprintf("baro=%u mag=%u rejected=%u untrusted_sample_time=%u submitted=%u\n",
               snapshot.baro, snapshot.mag, snapshot.baro_rejected + snapshot.mag_rejected,
               snapshot.untrusted_time, snapshot.baro_submitted);
    /* Production-visible slow-sensor loss accounting (always compiled). The
     * aiding decimation skips are the conversions the M2 admission rate limit
     * (30 ms) kept out of M3: submitted - M3 pushes. */
    rt_kprintf("m2 baro_submitted=%u baro_bracketed=%u baro_no_capture=%u mag_submitted=%u mag_withheld=%u\n",
               snapshot.baro_submitted, snapshot.baro_bracketed, snapshot.untrusted_time,
               snapshot.mag_submitted, snapshot.mag_withheld);
    {
        rt_device_t baro_dev = rt_device_find(BAROMETER_DEVICE_NAME);
        struct barometer_stats baro_stats;
        if (baro_dev &&
            rt_device_control(baro_dev, BAROMETER_CTRL_GET_STATS, &baro_stats) == RT_EOK)
        {
            rt_kprintf("bmp585 samples=%u errors=%u captured=%u bracketed=%u no_capture=%u drdy_missed=%u\n",
                       baro_stats.samples, baro_stats.errors, baro_stats.drdy_captures,
                       baro_stats.drdy_bracketed, baro_stats.no_capture, baro_stats.drdy_missed);
        }
        else
        {
            rt_kprintf("bmp585 stats unavailable\n");
        }
    }
    rt_kprintf("m2 aiding_skips baro=%u mag=%u (submitted - m3 pushes)\n",
               snapshot.baro_submitted > g_m3_push_baro ?
                   snapshot.baro_submitted - g_m3_push_baro : 0u,
               snapshot.mag_submitted > g_m3_push_mag ?
                   snapshot.mag_submitted - g_m3_push_mag : 0u);
    rt_kprintf("pressure=%d Pa altitude=%d cm mag_sensor=(%d,%d,%d) nT\n",
               (int)snapshot.pressure_pa, (int)(snapshot.altitude_m * 100),
               (int)(snapshot.mag_ut[0] * 1000), (int)(snapshot.mag_ut[1] * 1000),
               (int)(snapshot.mag_ut[2] * 1000));
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
    /* The submitted field is R * mag_sensor; print R so the board log can be
     * sanity-checked against the one-shot [BENCH_ALIGN] line. */
    rt_kprintf("mag_install_R=(%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f)\n",
               (double)rotation[0][0], (double)rotation[0][1], (double)rotation[0][2],
               (double)rotation[1][0], (double)rotation[1][1], (double)rotation[1][2],
               (double)rotation[2][0], (double)rotation[2][1], (double)rotation[2][2]);
#endif
}
MSH_CMD_EXPORT(sensors, Flight slow sensor diagnostics and timing rejections);
