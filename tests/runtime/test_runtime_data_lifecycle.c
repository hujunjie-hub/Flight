#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "runtime_internal.h"

typedef struct { const char *name; unsigned active; } ResourceRecord;
static const char *fail_init_name;
static const char *fail_wakeup_limit_name;
static const char *fail_detach_name;
static unsigned detach_calls;
static bool quiesce_on_mutex_take;
static const char *const resource_names[] = {
    "nor_event", "log_event", "fltmeas", "fltreq",
    "fltevent", "mpc_event", "plan_event", "imu_event", "runtime_data"
};
enum { RESOURCE_COUNT = sizeof(resource_names) / sizeof(resource_names[0]) };
static ResourceRecord resources[RESOURCE_COUNT];

static ResourceRecord *record_for(const char *name)
{
    for (unsigned i = 0u; i < RESOURCE_COUNT; ++i)
        if (resources[i].name && strcmp(resources[i].name, name) == 0)
            return &resources[i];
    for (unsigned i = 0u; i < RESOURCE_COUNT; ++i)
        if (!resources[i].name) { resources[i].name = name; return &resources[i]; }
    assert(0 && "resource record capacity exceeded");
    return RT_NULL;
}
static int resource_active(const char *name) { return record_for(name)->active != 0u; }
static rt_err_t mark_init(const char *name)
{
    if (fail_init_name && strcmp(fail_init_name, name) == 0) return RT_EIO;
    record_for(name)->active = 1u;
    return RT_EOK;
}
static rt_err_t mark_detach(const char *name)
{
    ResourceRecord *record = record_for(name);
    ++detach_calls;
    if (fail_detach_name && strcmp(fail_detach_name, name) == 0) return RT_EIO;
    record->active = 0u;
    return RT_EOK;
}
rt_err_t rt_mutex_init(struct rt_mutex *mutex, const char *name, unsigned flag)
{
    rt_err_t result;
    (void)flag;
    result = mark_init(name);
    if (result == RT_EOK) { mutex->name = name; mutex->initialized = 1; }
    return result;
}
rt_err_t rt_mutex_detach(struct rt_mutex *mutex)
{
    assert(mutex->count == 0u);
    rt_err_t result = mark_detach(mutex->name);
    if (result == RT_EOK) mutex->initialized = 0;
    return result;
}
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { assert(level == 0); }
rt_err_t rt_mutex_take(struct rt_mutex *mutex, rt_int32_t wait)
{
    (void)wait;
    assert(mutex->initialized && mutex->count == 0u);
    if (quiesce_on_mutex_take) {
        assert(!runtime_data_quiesce());
        assert(runtime_data_deinit() == STATUS_NOT_READY);
        return RT_ERROR;
    }
    ++mutex->count;
    return RT_EOK;
}
rt_err_t rt_mutex_release(struct rt_mutex *mutex)
{
    assert(mutex->initialized && mutex->count == 1u);
    --mutex->count;
    return RT_EOK;
}
rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name, unsigned value, unsigned flag)
{
    rt_err_t result;
    (void)flag;
    result = mark_init(name);
    if (result == RT_EOK) { sem->name = name; sem->count = value; sem->initialized = 1; }
    return result;
}
rt_err_t rt_sem_control(struct rt_semaphore *sem, int cmd, void *arg)
{
    assert(cmd == RT_IPC_CMD_SET_VLIMIT);
    assert((uintptr_t)arg == 1u);
    return fail_wakeup_limit_name && strcmp(fail_wakeup_limit_name, sem->name) == 0
        ? RT_EIO : RT_EOK;
}
rt_err_t rt_sem_detach(struct rt_semaphore *sem)
{
    rt_err_t result = mark_detach(sem->name);
    if (result == RT_EOK) sem->initialized = 0;
    return result;
}
rt_err_t rt_mq_init(struct rt_messagequeue *mq, const char *name, void *pool,
                    rt_size_t msg_size, rt_size_t pool_size, unsigned flag)
{
    rt_err_t result;
    (void)pool; (void)msg_size; (void)pool_size; (void)flag;
    result = mark_init(name);
    if (result == RT_EOK) { mq->name = name; mq->initialized = 1; }
    return result;
}
rt_err_t rt_mq_detach(struct rt_messagequeue *mq)
{
    rt_err_t result = mark_detach(mq->name);
    if (result == RT_EOK) mq->initialized = 0;
    return result;
}

static void assert_active_suffix(unsigned first)
{
    for (unsigned i = 0u; i < RESOURCE_COUNT; ++i)
        assert(resource_active(resource_names[i]) == (i >= first));
}
static void test_each_ipc_detach_failure_stops_the_suffix(void)
{
    for (unsigned fail_index = 0u; fail_index < RESOURCE_COUNT; ++fail_index)
    {
        unsigned before;
        assert(runtime_data_init(1000u + fail_index) == RT_EOK);
        assert_active_suffix(0u);

        fail_detach_name = resource_names[fail_index];
        before = detach_calls;
        assert(runtime_data_deinit() == STATUS_NOT_READY);
        assert(detach_calls - before == fail_index + 1u);
        assert_active_suffix(fail_index);
        assert(runtime_data_init(2000u + fail_index) == -RT_EBUSY);

        fail_detach_name = RT_NULL;
        before = detach_calls;
        assert(runtime_data_deinit() == STATUS_OK);
        assert(detach_calls - before == RESOURCE_COUNT - fail_index);
        assert_active_suffix(RESOURCE_COUNT);

        before = detach_calls;
        assert(runtime_data_deinit() == STATUS_OK);
        assert(detach_calls == before);
    }
}

static void test_each_ipc_init_failure_unwinds_acquired_resources(void)
{
    for (unsigned fail_index = 0u; fail_index < RESOURCE_COUNT; ++fail_index)
    {
        const unsigned before = detach_calls;
        fail_init_name = resource_names[fail_index];
        assert(runtime_data_init(1000u) == RT_EIO);
        assert(detach_calls - before == RESOURCE_COUNT - fail_index - 1u);
        assert_active_suffix(RESOURCE_COUNT);
    }
    fail_init_name = RT_NULL;

    const unsigned before = detach_calls;
    fail_wakeup_limit_name = "plan_event";
    assert(runtime_data_init(2000u) == RT_EIO);
    assert(detach_calls - before == 3u);
    assert_active_suffix(RESOURCE_COUNT);
    fail_wakeup_limit_name = RT_NULL;
}

static void test_partial_init_cleanup_failure_remains_owned(void)
{
    unsigned before;
    fail_init_name = "fltreq";
    fail_detach_name = "fltevent";
    before = detach_calls;
    assert(runtime_data_init(3000u) != RT_EOK);
    assert(detach_calls - before == 1u);
    assert(resource_active("fltevent"));
    assert(resource_active("mpc_event"));
    assert(resource_active("plan_event"));
    assert(resource_active("imu_event"));
    assert(resource_active("runtime_data"));
    assert(runtime_data_init(3001u) == -RT_EBUSY);

    fail_init_name = RT_NULL;
    fail_detach_name = RT_NULL;
    assert(runtime_data_deinit() == STATUS_OK);
    assert(!resource_active("fltevent"));
    assert(!resource_active("mpc_event"));
    assert(!resource_active("plan_event"));
    assert(!resource_active("imu_event"));
    assert(!resource_active("runtime_data"));
}

static void test_quiesce_drains_holders_and_waiters(void)
{
    assert(runtime_data_init(1000u) == RT_EOK);
    assert(runtime_data_lock(0));
    assert(!runtime_data_quiesce());
    assert(!runtime_data_lock(0));
    const unsigned before = detach_calls;
    assert(runtime_data_deinit() == STATUS_NOT_READY && detach_calls == before);
    runtime_data_unlock();
    assert(runtime_data_quiesce());
    assert(runtime_data_deinit() == STATUS_OK);

    assert(runtime_data_init(2000u) == RT_EOK);
    quiesce_on_mutex_take = true;
    assert(!runtime_data_lock(1));
    quiesce_on_mutex_take = false;
    assert(!runtime_data_lock(0));
    assert(runtime_data_deinit() == STATUS_OK);
    assert_active_suffix(RESOURCE_COUNT);
}
int main(void)
{
    test_each_ipc_init_failure_unwinds_acquired_resources();
    test_each_ipc_detach_failure_stops_the_suffix();
    test_partial_init_cleanup_failure_remains_owned();
    test_quiesce_drains_holders_and_waiters();
    puts("RuntimeData IPC lifecycle tests: PASS");
    return 0;
}
