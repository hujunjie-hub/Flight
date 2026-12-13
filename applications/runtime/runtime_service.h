#ifndef FLIGHT_RUNTIME_SERVICE_H
#define FLIGHT_RUNTIME_SERVICE_H

int runtime_service_init(void);
void runtime_service_notify(void);
/* A zero poll interval lets the coordinator sleep until a stop is requested. */
void runtime_service_wait(unsigned poll_ms);

#endif
