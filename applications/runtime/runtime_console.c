/*
 * Runtime diagnostics and bench-only console commands.
 *
 * Shell presentation is deliberately kept out of the runtime lifecycle
 * coordinator. Bench parameter writes remain restricted to the inhibited
 * output policy and writable controller tuning parameters.
 */
#include "runtime_internal.h"
#include "calibration/sensor_calibration_service.h"
#include "fms_contract/fms_contract.h"
#include "output_guard/actuator_guard.h"
#include "parameter_store.h"

#include <finsh.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef FLIGHT_BENCH_TUNING
#include "task_config.h"
#if defined(FINSH_THREAD_PRIORITY) && FINSH_THREAD_PRIORITY <= TASK_MPC_PRIORITY
#error "The bench console must run below the control owners"
#endif
#endif

/* Always-compiled M3 loss counters (defined in kf_gins_ins.cpp, task-11).
 * They are plain globals so the same values are readable over SWD in a
 * product image; this console prints them with stable labels. Per-kind closure:
 * admitted = committed + replay discards + epoch invalidations + pending. */
extern volatile uint32_t g_m3_admitted;
extern volatile uint32_t g_m3_committed;
extern volatile uint32_t g_m3_discard_gnss_pos;
extern volatile uint32_t g_m3_discard_gnss_vel;
extern volatile uint32_t g_m3_discard_baro;
extern volatile uint32_t g_m3_discard_mag;
extern volatile uint32_t g_m3_epoch_invalidated[4];
extern volatile uint32_t g_m3_retry_exhausted;
extern volatile uint32_t g_m3_replay_deadline;
extern volatile uint32_t g_m3_replay_numeric;
extern volatile uint32_t g_m3_commit_stale;
extern volatile uint32_t g_m3_span_rejects;
/* Always-compiled NIS diagnostics (defined in kf_gins_ins.cpp): total
 * rejections, split horizontal/vertical rejections and accepted updates. */
extern void ins_model_get_nis_counts(unsigned out[8]);

static void flight_status(void) {
  RuntimeStats s; runtime_get_stats(&s);
  rt_kprintf("runtime=%u provisional=%u imu=%u reject=%u nav=%u ctl=%u reject=%u plan=%u mpc=%u\n",
      s.started,s.provisional_parameters,s.imu_batches,s.imu_rejected,s.nav_updates,
      s.control_updates,s.control_rejected,s.planning_updates,s.mpc_updates);
  rt_kprintf("status nav=%d ctl=%d plan=%d queue_overrun=%u M7=%u (output inhibited)\n",
      s.navigation_status,s.control_status,s.planning_status,s.queue_overruns,(unsigned)actuator_guard_state());
  /* M3 admitted-record loss accounting (always compiled, not probe-gated). */
  rt_kprintf("loss m3 admitted=%u committed=%u discarded pos=%u vel=%u baro=%u mag=%u\n",
      (unsigned)g_m3_admitted, (unsigned)g_m3_committed,
      (unsigned)g_m3_discard_gnss_pos, (unsigned)g_m3_discard_gnss_vel,
      (unsigned)g_m3_discard_baro, (unsigned)g_m3_discard_mag);
  rt_kprintf("loss m3 epoch_invalidated pos=%u vel=%u baro=%u mag=%u\n",
      (unsigned)g_m3_epoch_invalidated[0], (unsigned)g_m3_epoch_invalidated[1],
      (unsigned)g_m3_epoch_invalidated[2], (unsigned)g_m3_epoch_invalidated[3]);
  rt_kprintf("loss m3 retry_exhausted=%u deadline=%u numeric=%u stale=%u span=%u\n",
      (unsigned)g_m3_retry_exhausted, (unsigned)g_m3_replay_deadline,
      (unsigned)g_m3_replay_numeric, (unsigned)g_m3_commit_stale,
      (unsigned)g_m3_span_rejects);
  {
    unsigned nis[8];
    ins_model_get_nis_counts(nis);
    rt_kprintf("nis reject=%u pos_h=%u pos_v=%u vel_h=%u vel_v=%u pos_ok=%u vel_ok=%u baro_ok=%u\n",
        nis[0], nis[1], nis[2], nis[3], nis[4], nis[5], nis[6], nis[7]);
  }
}
MSH_CMD_EXPORT(flight_status, Flight pipeline diagnostics);

#ifdef FLIGHT_BENCH_TUNING
static int flight_cal(int argc, char **argv)
{
    if (argc == 1 || (argc == 2 && strcmp(argv[1], "status") == 0)) {
        SensorCalibrationStatus status;
        sensor_calibration_get_status(&status);
        rt_kprintf("cal kind=%u state=%u faces=0x%x progress=%u samples=%u %s\n",
                   (unsigned)status.kind, (unsigned)status.state, (unsigned)status.face_mask,
                   (unsigned)status.progress_permille, (unsigned)status.sample_count, status.message);
        return RT_EOK;
    }

    const uint64_t now = runtime_now_us();
    FmsStateSnapshot fms = {0};
    PreArmCheckResult prearm = {0};
    if (!runtime_running() || !runtime_bench_inhibit_active() ||
        runtime_get_fms(&fms, &prearm) != STATUS_OK ||
        !runtime_data_header_is_current(&fms.header, now) ||
        fms.arm_state != ARM_STATE_DISARMED) {
        rt_kprintf("Calibration requires a running inhibited bench in DISARMED state.\n");
        return -RT_ERROR;
    }

    char error[64] = "Usage: flight_cal [gyro|accel|mag|level|baro|face 0-5|cancel]";
    bool accepted = false;
    if (argc == 2 && strcmp(argv[1], "cancel") == 0) {
        sensor_calibration_cancel(now);
        accepted = true;
    } else if (argc == 3 && strcmp(argv[1], "face") == 0 &&
               argv[2][0] >= '0' && argv[2][0] < '0' + SENSOR_CAL_ACCEL_FACES &&
               argv[2][1] == '\0') {
        accepted = sensor_calibration_capture_accel_face((uint8_t)(argv[2][0] - '0'), now,
                                                         error, sizeof(error));
    } else if (argc == 2) {
        static const struct { const char *name; uint8_t kind; } procedures[] = {
            {"gyro", SENSOR_CAL_GYRO}, {"accel", SENSOR_CAL_ACCEL}, {"mag", SENSOR_CAL_MAG},
            {"level", SENSOR_CAL_LEVEL}, {"baro", SENSOR_CAL_BARO},
        };
        for (unsigned i = 0; i < sizeof(procedures) / sizeof(procedures[0]); ++i) {
            if (strcmp(argv[1], procedures[i].name) == 0) {
                accepted = sensor_calibration_start(procedures[i].kind, now, error, sizeof(error));
                break;
            }
        }
    }
    rt_kprintf("%s\n", accepted ? "Calibration command accepted." : error);
    return accepted ? RT_EOK : -RT_ERROR;
}
MSH_CMD_EXPORT(flight_cal, Run sensor calibration on an inhibited bench);

static bool bench_parameter_writable(unsigned index)
{
    return parameter_store_writable(index) &&
           strncmp(parameter_store_name(index), "CTL_", 4u) == 0;
}

static bool set_bench_parameter(unsigned index, float value)
{
    return runtime_running() && runtime_bench_inhibit_active() &&
           bench_parameter_writable(index) && runtime_set_tuning_parameter(index, value);
}

static void print_bench_parameter(unsigned index)
{
    const float value = parameter_store_value(index);
    const double magnitude = fabs((double)value);
    if (magnitude >= UINT32_MAX)
    {
        rt_kprintf("%s outside display range\n", parameter_store_name(index));
        return;
    }
    const unsigned whole = (unsigned)magnitude;
    const unsigned fractional = (unsigned)((magnitude - whole) * 1000000.0 + 0.5);
    rt_kprintf("%s %s%u.%06u%s\n", parameter_store_name(index), value < 0 ? "-" : "",
               whole + fractional / 1000000u, fractional % 1000000u,
               bench_parameter_writable(index) ? "" : " (read only)");
}

static int flight_param(int argc, char **argv)
{
    if (!runtime_running())
    {
        rt_kprintf("Flight runtime is not ready.\n");
        return -RT_ERROR;
    }
    if (argc == 1)
    {
        for (unsigned index = 0; index < parameter_store_count(); ++index)
        {
            if (bench_parameter_writable(index))
            {
                print_bench_parameter(index);
                rt_thread_mdelay(5);
            }
        }
        return RT_EOK;
    }
    const int index = parameter_store_find(argv[1]);
    if (argc > 3 || index < 0)
    {
        rt_kprintf("flight_param [NAME [VALUE]]\n");
        return -RT_EINVAL;
    }
    if (argc == 3)
    {
        char *end;
        const float value = strtof(argv[2], &end);
        if (end == argv[2] || *end || !set_bench_parameter((unsigned)index, value))
        {
            rt_kprintf("Parameter unchanged. Check the range and bench state.\n");
            print_bench_parameter((unsigned)index);
            return -RT_ERROR;
        }
    }
    print_bench_parameter((unsigned)index);
    return RT_EOK;
}
MSH_CMD_EXPORT(flight_param, Read or adjust controller parameters while disarmed on the bench);
#endif

#if defined(FINSH_USING_MSH) && (defined(FLIGHT_LOGGER_ENABLE) || defined(FLIGHT_NOR_LOG_ENABLE))
static int flight_storage(int argc, char **argv)
{
    RuntimeStats stats;
    (void)argc;
    (void)argv;
    runtime_get_stats(&stats);
    rt_kprintf("SD recording=%u event_drops=%u write_errors=%u unmount_errors=%u\n",
               stats.sd_recording, stats.log_event_drops, stats.sd_write_errors, stats.sd_unmount_errors);
    rt_kprintf("NOR recording=%u critical_drops=%u io_errors=%u\n",
               stats.nor_recording, stats.critical_event_drops, stats.nor_io_errors);
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    runtime_calibration_storage_print();
#endif
    return RT_EOK;
}
MSH_CMD_EXPORT(flight_storage, Show SD and NOR recording status);
#endif
