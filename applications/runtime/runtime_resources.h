#ifndef FLIGHT_RUNTIME_RESOURCES_H
#define FLIGHT_RUNTIME_RESOURCES_H

#include "runtime.h"

/* The startup owner publishes readiness only after resource acquisition. */
bool runtime_publish_initialized(void);
void runtime_signal_imu_ready(void);

/* Called with the teardown claim held. A retry resumes from retained owners. */
Status runtime_release_resources(void);

#ifdef FLIGHT_RUNTIME_SHUTDOWN_TEST
void runtime_test_seed_resources(void);
#endif

#endif
