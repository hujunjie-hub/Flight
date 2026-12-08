/* Current monitor transport on I2C2. */
#ifndef PMU_H
#define PMU_H

#include <rtthread.h>
#include <stdint.h>

/* RT_NAME_MAX is 12 on this BSP; keep the object name within 11 chars. */
#define CURRENT_MONITOR_DEVICE_NAME "current"

#define CURRENT_MONITOR_CTRL_READ_REGISTERS (RT_DEVICE_CTRL_BASE(Miscellaneous) + 0x10)
#define CURRENT_MONITOR_CTRL_WRITE_REGISTER (RT_DEVICE_CTRL_BASE(Miscellaneous) + 0x11)

struct current_monitor_request
{
    uint8_t address;
    uint8_t reg;
    uint16_t length;
    uint8_t *data;
};

#endif /* PMU_H */
