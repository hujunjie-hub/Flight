/*
 * Application task descriptors and scheduling constants.
 *
 * This layer owns only RT-Thread thread stacks, priorities and periods. Every
 * application scheduling detail stays here. Each task owns its cycle.
 */
#ifndef TASK_CONFIG_H
#define TASK_CONFIG_H

#include <rtthread.h>

typedef struct {
    const char *name;
    void (*entry)(void *parameter);
    rt_uint8_t *stack;
    rt_uint32_t stack_size;
    rt_uint8_t priority;
} TaskDescriptor;

/* RT-Thread: a numerically lower value runs first. */
#define TASK_ACTUATOR_PRIORITY 6u
#define TASK_SENSOR_PRIORITY 7u
#define TASK_MISSION_PRIORITY 12u
#define TASK_MPC_PRIORITY 13u
#define TASK_SIM_PRIORITY 17u
#define TASK_COMMUNICATION_PRIORITY 18u
/* Spec/07 §2.1 logical M2SlowSensorTask priority 10 with a 10 ms deadline.
 * The poll threads run above mission/MPC so a multi-millisecond navigation
 * replay burst or a long critical section cannot delay a 2 ms poll past the
 * 8 ms DRDY association window (measured H723 bench: 10 BMP585 and 14 BMM350
 * samples lost attribution in 120 s at priority 19). Sensor/control tasks (<=7)
 * still preempt this poll, so IMU/M3 timing is unchanged. */
#define TASK_SLOW_SENSOR_PRIORITY 10u
#define TASK_SUPERVISOR_PRIORITY 20u
#define TASK_LOGGER_PRIORITY 24u
#define TASK_FLASH_PRIORITY 25u

/* Periods / event waits in milliseconds. */
#define TASK_SENSOR_PERIOD_MS 1u
#define TASK_MISSION_PERIOD_MS 20u
#define TASK_MPC_PERIOD_MS 20u
#define TASK_ACTUATOR_PERIOD_MS 1u
#define TASK_SIM_PERIOD_MS 1u
#define TASK_COMMUNICATION_PERIOD_MS 4u
#define TASK_SUPERVISOR_PERIOD_MS 100u
#define TASK_LOGGER_PERIOD_MS 50u
#define TASK_FLASH_PERIOD_MS 50u

extern const TaskDescriptor task_sensor;
extern const TaskDescriptor task_mission;
extern const TaskDescriptor task_mpc;
extern const TaskDescriptor task_actuator;
extern const TaskDescriptor task_sim;
extern const TaskDescriptor task_communication;
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
extern const TaskDescriptor task_barometer;
extern const TaskDescriptor task_magnetometer;
#endif
extern const TaskDescriptor task_supervisor;
#ifdef FLIGHT_LOGGER_ENABLE
extern const TaskDescriptor task_logger;
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
extern const TaskDescriptor task_flash;
#endif

#endif /* TASK_CONFIG_H */
