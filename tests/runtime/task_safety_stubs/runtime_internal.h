#ifndef TEST_TASK_SAFETY_RUNTIME_INTERNAL_H
#define TEST_TASK_SAFETY_RUNTIME_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>
#include <rtthread.h>

typedef enum {
    STATUS_OK = 0,
    STATUS_NOT_READY = 1,
    STATUS_NOT_PERMITTED = 2,
    STATUS_DEADLINE_MISSED = 3
} Status;

typedef enum {
    RUNTIME_OWNER_SENSOR = 0,
    RUNTIME_OWNER_MISSION,
    RUNTIME_OWNER_MPC,
    RUNTIME_OWNER_ACTUATOR,
    RUNTIME_OWNER_COMMUNICATION,
    RUNTIME_OWNER_COUNT
} RuntimeOwner;

enum { SOURCE_PLATFORM = 7u };
enum {
    RUNTIME_EVENT_SUPERVISOR = 3u, RUNTIME_SUPERVISOR_TASK_EXIT = 1u,
    RUNTIME_SUPERVISOR_CLOCK_FAILED = 2u, RUNTIME_SUPERVISOR_WATCHDOG_FAILED = 3u,
    RUNTIME_SUPERVISOR_HEARTBEAT_BASE = 16u
};

typedef struct {
    uint32_t message_type;
} ContractHeader;

typedef struct {
    ContractHeader header;
    uint64_t certificate_expires_at_us;
    uint32_t placeholder;
} GroundStopCertificate;

typedef struct { uint32_t placeholder; } ActuatorDemand;
typedef struct { uint32_t placeholder; } ActuationPermit;
typedef struct { uint32_t placeholder; } ActuatorStatus;
typedef struct { uint32_t placeholder; } ActuatorCapability;
typedef struct { uint32_t placeholder; } ActuatorCommitReceipt;

typedef struct {
    ActuationPermit permit;
} ControlPlan;

typedef struct {
    uint8_t bundle_ready;
    uint8_t have_demand;
    ControlPlan control_plan;
    GroundStopCertificate ground_stop_certificate;
    ActuatorDemand demand;
    ActuatorStatus actuator;
    ActuatorCapability actuator_cap;
    ActuatorCommitReceipt receipt;
} RuntimeData;

typedef struct {
    uint32_t deadline_misses;
    Status last_error;
} RuntimeStats;

extern RuntimeData runtime_data;
extern RuntimeStats runtime_stats;

uint64_t runtime_now_us(void);
int runtime_running(void);
void runtime_request_stop(void);
void runtime_record_shutdown_fault(unsigned reason, uint64_t now);
int task_manager_unexpected_exit(void);
void runtime_data_mark_heartbeat(RuntimeOwner owner, uint64_t now);
uint64_t runtime_data_get_heartbeat(RuntimeOwner owner);
int runtime_data_lock(rt_int32_t wait);
void runtime_data_unlock(void);
void runtime_data_record_event(unsigned source, unsigned ns, unsigned reason,
                               unsigned severity, uint64_t now);
bool runtime_bench_inhibit_active(void);

#endif
