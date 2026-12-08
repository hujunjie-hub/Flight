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
/* The short, interrupt-driven I2C transactions must get service before the
 * next conversion overwrites the latched registers. Both remain below the
 * ADIS DMA owner and the actuator guard. */
#define TASK_SLOW_SENSOR_PRIORITY 7u
#define TASK_SENSOR_PRIORITY 8u
/* The planning event releases a bounded solver burst. The DMA ingest and
 * M7 guard remain above it. The DRDY threads share its time slice, and the
 * IMU software queue retains frames while the solver is running. */
#define TASK_MPC_PRIORITY TASK_SLOW_SENSOR_PRIORITY
/* UART4 dispatch shares the I/O time slice ahead of replay. A received PVT
 * can have only a few milliseconds left in its 50 ms admission window. */
#define TASK_GNSS_PRIORITY TASK_SLOW_SENSOR_PRIORITY
/* The HIL model supplies the fast-loop samples ahead of slower mission work. */
#define TASK_SIM_PRIORITY 10u
/* Mission shares the 1 ms time slice with the INS and UART4 owners. The
 * Permit renewal must run even when M3 has consecutive runnable slices. */
#define TASK_MISSION_PRIORITY TASK_SENSOR_PRIORITY
#define TASK_COMMUNICATION_PRIORITY 12u
/* Watchdog service + heartbeat audit. The audit is timestamp based, so this
 * task only has to run often enough to feed the 2 s IWDG. It must therefore
 * stay above every data-plane owner: at full closed-loop load the 1 kHz
 * sensor/actuator/mission/MPC work can otherwise keep a priority-20 thread
 * from ever being scheduled (measured on the H723 bench: supervisor audits
 * froze while the CPU stayed busy, IWDG reset the board ~2 s into closed loop).
 * Keeping it just below g_imu (2) costs one ~20 us preemption per 100 ms. */
#define TASK_SUPERVISOR_PRIORITY 3u
#define TASK_LOGGER_PRIORITY 24u
#define TASK_FLASH_PRIORITY 25u

/* Periods / event waits in milliseconds. */
#define TASK_SENSOR_PERIOD_MS 1u
#define TASK_MISSION_PERIOD_MS 20u
#define TASK_MPC_PERIOD_MS 20u
#define TASK_ACTUATOR_PERIOD_MS 1u
#define TASK_SIM_PERIOD_MS 1u
#define TASK_COMMUNICATION_PERIOD_MS 4u
#define TASK_GNSS_PERIOD_MS 2u
#define TASK_SLOW_SENSOR_POLL_MS 2u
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
extern const TaskDescriptor task_gnss;
#endif
extern const TaskDescriptor task_supervisor;
extern const TaskDescriptor task_power;
#ifdef FLIGHT_LOGGER_ENABLE
extern const TaskDescriptor task_logger;
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
extern const TaskDescriptor task_flash;
#endif

#endif /* TASK_CONFIG_H */
