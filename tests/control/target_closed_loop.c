/*
 * Bench closed-loop acceptance fixture (FLIGHT_BENCH_CLOSED_LOOP image only).
 *
 * This file is compiled into the bench acceptance image and called once per
 * FMS cycle from the mission owner. It does not touch the algorithms: it only
 * submits a fresh, authenticated OperatorInput through the same public runtime
 * mailbox a protocol adapter uses, and enables the M4 test path that lets the
 * real M4 -> M5 -> M6 -> M7 chain run while the airframe stays DISARMED.
 *
 * The default adapter is a dry run. The native real-adapter variant requires
 * an explicit, time-limited console session before it supplies a permit.
 */
#include <rtthread.h>
#include <string.h>
#include "runtime_internal.h"
#include "product_contract/product_contract.h"
#include "messages/common_messages.h"
#include "messages/message_ids.h"
#include "fms_contract/fms_contract.h"
#include "parameter_store.h"

/* Defined by the selected FMS policy (quad_x4_fms.c) under the same macro. */
extern void fms_model_bench_closed_loop(uint8_t enable);

/* Freshness budget of the injected RC frame. The mission cycle is 20 ms; the
 * wider 60 ms TTL keeps a scheduling hiccup from ageing out one frame while
 * staying well below the RC-lost timeout. */
#define FLIGHT_BENCH_OPERATOR_TTL_US 60000u
/* Declared conversion/transport uncertainty of the synthetic RC input. */
#define FLIGHT_BENCH_OPERATOR_UNCERTAINTY_US 50u

enum {
  FLIGHT_BENCH_TICKS = 0,     /* fixture calls */
  FLIGHT_BENCH_OPERATOR_FRAMES,  /* OperatorInput frames accepted by runtime */
  FLIGHT_BENCH_OPERATOR_ERRORS,  /* rejected submissions (not running/stale) */
  FLIGHT_BENCH_ENABLE_WRITES,    /* fms_model_bench_closed_loop(1) first write */
  FLIGHT_BENCH_LAST_NOW_US,      /* timestamp of the last accepted frame (low 32) */
  FLIGHT_BENCH_CALIBRATION_OK,   /* measured bench calibration seeded once */
  FLIGHT_BENCH_COUNT
};

/* Exported for the acceptance probe / debugger (no public ABI). */
volatile uint32_t flight_bench_closed_loop_probe[FLIGHT_BENCH_COUNT];

static uint32_t bench_sequence;
static uint8_t bench_enabled;
static uint8_t bench_seeded;

#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
#include <finsh.h>
#include "device_adapter/actuator_device.h"

static volatile rt_tick_t bench_dshot_end;
static volatile bool bench_dshot_started;
static volatile bool bench_dshot_cancelled;

bool flight_bench_dshot_output_active(void)
{
  return bench_dshot_started && !bench_dshot_cancelled &&
      (rt_int32_t)(bench_dshot_end - rt_tick_get()) > 0;
}

static int bench_dshot_start(void)
{
  if (bench_dshot_started || bench_dshot_cancelled || !runtime_running())
    return -RT_EBUSY;
  bench_dshot_end = rt_tick_get() + rt_tick_from_millisecond(210000u);
  bench_dshot_started = true;
  rt_kprintf("DShot bench session enabled for 210 seconds\n");
  return RT_EOK;
}
MSH_CMD_EXPORT(bench_dshot_start, Start the one-shot props-off DShot session);

static void bench_dshot_stop(void)
{
  const rt_base_t level = rt_hw_interrupt_disable();
  bench_dshot_cancelled = true;
  actuator_device_inhibit();
  rt_hw_interrupt_enable(level);
}
MSH_CMD_EXPORT(bench_dshot_stop, Inhibit DShot and end the bench session);
#endif

/* Seed the same-board measured calibration values that the earlier bench
 * sessions persisted through the fixture image. Without CAL_MAG_OK the M2
 * acquisition path withholds every magnetometer sample and M3 can never
 * publish NAV_VALID_HEADING, so POS_HOLD would fail closed. These values were
 * measured on this exact board (sensor frame, before the mount rotation): the
 * hard/soft-iron fit and the IMU bias/scale runs. */
static int flight_bench_seed_calibration(void)
{
  static const struct {
    const char *name;
    float value;
  } measured[] = {
    {"CAL_GYRO_X", -0.015433385036885738f},
    {"CAL_GYRO_Y", 0.2751939296722412f},
    {"CAL_GYRO_Z", -0.12382587045431137f},
    {"CAL_ACC_X", -0.00006530033529878841f},
    {"CAL_ACC_Y", -0.0037120651895015573f},
    {"CAL_ACC_Z", 0.000643996768328474f},
    {"CAL_ACC_SX", 1.0021748022569612f},
    {"CAL_ACC_SY", 1.001605992778532f},
    {"CAL_ACC_SZ", 1.000368458658562f},
    {"CAL_GYRO_OK", 1.0f},
    {"CAL_ACC_OK", 1.0f},
    {"CAL_MAG_X", -9.670415878295898f},
    {"CAL_MAG_Y", -17.87916374206543f},
    {"CAL_MAG_Z", 1.197366714477539f},
    {"CAL_MAG_SX", 0.9439532160758972f},
    {"CAL_MAG_SY", 1.1178315877914429f},
    {"CAL_MAG_SZ", 0.9559895992279053f},
    {"CAL_MAG_OK", 1.0f},
  };
  for (unsigned i = 0; i < sizeof(measured) / sizeof(measured[0]); ++i)
  {
    const int index = parameter_store_find(measured[i].name);
    if (index < 0 || !parameter_store_set((unsigned)index, measured[i].value))
    {
      return 0;
    }
  }
  return 1;
}

static void flight_bench_fill_header(OperatorInput *op, const ClockInstant *clock,
                                     uint64_t now)
{
  op->header.schema_major = CONTRACT_SCHEMA_MAJOR;
  op->header.schema_minor = CONTRACT_SCHEMA_MINOR;
  op->header.message_type = MSG_OPERATOR_INPUT;
  op->header.source_id = SOURCE_RC;
  op->header.sequence = ++bench_sequence;
  op->header.profile_id = PRODUCT_PROFILE_ID;
  op->header.frame_id = FRAME_LOCAL_NED;
  op->header.boot_id = clock->boot_id;
  op->header.clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
  op->header.time_epoch = clock->time_epoch;
  op->header.timestamp_sample_us = now;
  op->header.timestamp_publish_us = now;
  op->header.valid_until_us = now + FLIGHT_BENCH_OPERATOR_TTL_US;
  op->header.event_time_uncertainty_us = FLIGHT_BENCH_OPERATOR_UNCERTAINTY_US;
  op->header.timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
  op->header.timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
  op->header.validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
}

void flight_bench_closed_loop_tick(void)
{
  ClockInstant clock;
  OperatorInput op;
  Status status;
  uint64_t now;

  ++flight_bench_closed_loop_probe[FLIGHT_BENCH_TICKS];
  if (!runtime_running())
    return;

  /* Seed the measured same-board calibration once, before any operator frame:
   * MAG aiding stays withheld by M2 until CAL_MAG_OK exists, and POS_HOLD
   * requires NAV_VALID_HEADING. */
  if (bench_seeded == 0u)
  {
    bench_seeded = 1u;
    flight_bench_closed_loop_probe[FLIGHT_BENCH_CALIBRATION_OK] =
        (uint32_t)flight_bench_seed_calibration();
  }

#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
  if (!flight_bench_dshot_output_active()) {
    fms_model_bench_closed_loop(0u);
    return;
  }
#endif

  /* Re-assert every cycle: a boot/clock-epoch engine re-initialisation clears
   * the test flag, and this write is a single byte. */
  fms_model_bench_closed_loop(1u);
  if (bench_enabled == 0u)
  {
    bench_enabled = 1u;
    ++flight_bench_closed_loop_probe[FLIGHT_BENCH_ENABLE_WRITES];
  }

  if (clock_read(&clock) != STATUS_OK)
  {
    ++flight_bench_closed_loop_probe[FLIGHT_BENCH_OPERATOR_ERRORS];
    return;
  }
  now = clock.monotonic_us;

  memset(&op, 0, sizeof(op));
  flight_bench_fill_header(&op, &clock, now);
  op.input_layout_id = PRODUCT_OPERATOR_INPUT_LAYOUT_ID;
  op.valid_axis_mask = PRODUCT_AXIS_VALID_ROLL | PRODUCT_AXIS_VALID_PITCH |
                       PRODUCT_AXIS_VALID_YAW | PRODUCT_AXIS_VALID_THROTTLE;
  /* Neutral sticks: POS_HOLD builds the hold reference from navigation, not
   * from the stick deflection. */
  op.payload.roll_norm = 0.0f;
  op.payload.pitch_norm = 0.0f;
  op.payload.yaw_norm = 0.0f;
  op.payload.throttle_norm = 0.5f;
  /* Mapped mode position + explicit takeover edge + POS_HOLD. The edge bit is
   * held; M4 only reacts to its 0 -> 1 transition. */
  op.payload.mode_switch_bits = PRODUCT_MODE_SWITCH_MAPPED |
                                PRODUCT_MODE_TAKEOVER_EDGE |
                                FLIGHT_MODE_POS_HOLD;
  op.payload.aux_switch_bits = 0u;

  status = runtime_submit_operator(&op);
  if (status == STATUS_OK)
  {
    ++flight_bench_closed_loop_probe[FLIGHT_BENCH_OPERATOR_FRAMES];
    flight_bench_closed_loop_probe[FLIGHT_BENCH_LAST_NOW_US] = (uint32_t)now;
  }
  else
  {
    ++flight_bench_closed_loop_probe[FLIGHT_BENCH_OPERATOR_ERRORS];
  }
}
