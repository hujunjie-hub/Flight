#include "ports/watchdog.h"
#include "drivers/dev_watchdog.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static struct rt_device watchdog;
static bool present, opened;
static int failing_command;
static unsigned opens, closes, starts, refreshes;

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, "wdt") == 0);
    return present ? &watchdog : NULL;
}

rt_err_t rt_device_open(rt_device_t device, int flags)
{
    assert(device == &watchdog && flags == RT_DEVICE_OFLAG_RDWR && !opened);
    opened = true;
    ++opens;
    return RT_EOK;
}

rt_err_t rt_device_close(rt_device_t device)
{
    assert(device == &watchdog && opened);
    opened = false;
    ++closes;
    return RT_ERROR; /* RT-Thread drops the reference before IWDG rejects STOP. */
}

rt_err_t rt_device_control(rt_device_t device, int cmd, void *arg)
{
    assert(device == &watchdog && opened);
    if (cmd == RT_DEVICE_CTRL_WDT_SET_TIMEOUT)
        assert(arg && *(rt_uint32_t *)arg == 2u);
    if (cmd == RT_DEVICE_CTRL_WDT_START)
        ++starts;
    if (cmd == RT_DEVICE_CTRL_WDT_KEEPALIVE)
        ++refreshes;
    return cmd == failing_command ? RT_ERROR : RT_EOK;
}

int main(void)
{
    assert(!watchdog_keepalive());
    assert(opens == 0u && refreshes == 0u);
    present = true;
    failing_command = RT_DEVICE_CTRL_WDT_START;
    assert(!watchdog_keepalive());
    assert(opens == 1u && closes == 1u && starts == 1u && refreshes == 0u);
    failing_command = RT_DEVICE_CTRL_WDT_KEEPALIVE;
    assert(!watchdog_keepalive());
    assert(opens == 2u && starts == 2u && refreshes == 1u);
    failing_command = 0;
    assert(watchdog_keepalive());
    assert(opens == 2u && starts == 2u && refreshes == 2u);
    puts("Watchdog adapter: unavailable device, start retry and refresh error propagation PASS");
    return 0;
}
