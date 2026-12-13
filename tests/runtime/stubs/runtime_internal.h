#ifndef FLIGHT_TEST_RUNTIME_INTERNAL_H
#define FLIGHT_TEST_RUNTIME_INTERNAL_H
#include <rtthread.h>

typedef enum {
    STATUS_OK = 0,
    STATUS_NOT_READY = 1,
    STATUS_NOT_PERMITTED = 2,
    STATUS_DEADLINE_MISSED = 3
} Status;

typedef struct {
    struct rt_semaphore imu_event;
    struct rt_semaphore plan_event;
    struct rt_semaphore mpc_event;
} RuntimeData;

typedef struct {
    Status last_error;
} RuntimeStats;

extern RuntimeData runtime_data;
extern RuntimeStats runtime_stats;

int runtime_prepare_start(void);
void runtime_cancel_start(void);
int runtime_start_cancelled(void);
int runtime_mark_running(void);
int runtime_start(void);
int runtime_initialize(void);
void runtime_request_stop(void);
Status runtime_rollback_start(void);
int runtime_shutdown_pending(void);
Status runtime_service(void);
int runtime_running(void);
int task_manager_can_start(void);
int task_manager_unexpected_exit(void);
Status task_manager_stop(void);

#endif
