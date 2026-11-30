#ifndef RUNTIME_DATA_LIFECYCLE_TEST_STUB_H
#define RUNTIME_DATA_LIFECYCLE_TEST_STUB_H
#include <stdbool.h>
#include <stdint.h>
#include <rtthread.h>

typedef int32_t Status;
enum { STATUS_OK = 0, STATUS_NOT_READY = -2 };
typedef struct { uint8_t bytes[24]; } RuntimeEvent;
typedef struct { uint8_t bytes[32]; } OperationRequest;
typedef struct { uint8_t bytes[40]; } SensorMeasurement;
typedef struct {
    struct rt_mutex mutex;
    struct rt_semaphore imu_event;
    struct rt_semaphore plan_event;
    struct rt_semaphore mpc_event;
} RuntimeData;
typedef struct { uint32_t unused; } RuntimeStats;

#define RUNTIME_OWNER_COUNT 6u
#define RUNTIME_MEASUREMENT_CAPACITY 8u
#define PRODUCT_MAX_PENDING_OPERATION_REQUESTS 16u

extern RuntimeData runtime_data;
extern RuntimeStats runtime_stats;
int runtime_data_init(uint64_t start_us);
Status runtime_data_deinit(void);
#endif
