#include "runtime_internal.h"
#include "logger/task_log_storage.h"
#include "sample_acquisition/sensor_input.h"
#include "task_config.h"
#include <assert.h>
#include <dfs_file.h>
#include <dfs_fs.h>
#include <string.h>
#include <sys/statfs.h>

RuntimeStats runtime_stats;
RuntimeData runtime_data;
static bool mounted;
static bool fail_close, running;
static unsigned mount_calls, unmount_calls, unmount_failures;
static unsigned event_writes, event_pops;
static uint64_t now_us = 1000000u;
static char first_event[160];

int dfs_mount(const char *device, const char *path, const char *type,
              unsigned long flags, const void *data)
{
    assert(!mounted && strcmp(device, "sd") == 0 && strcmp(path, "/") == 0);
    assert(strcmp(type, "elm") == 0 && flags == 0u && !data);
    ++mount_calls;
    mounted = true;
    return 0;
}

int dfs_unmount(const char *path)
{
    assert(mounted && strcmp(path, "/") == 0);
    ++unmount_calls;
    if (unmount_failures) {
        --unmount_failures;
        return -1;
    }
    mounted = false;
    return 0;
}

int dfs_file_close(struct dfs_file *file)
{
    assert(file->kind);
    file->kind = 0u;
    return fail_close ? -1 : 0;
}

void fd_init(struct dfs_file *file) { *file = (struct dfs_file){0}; }

int dfs_file_open(struct dfs_file *file, const char *path, int flags)
{
    assert(mounted && path[0] == '/');
    if (flags & O_DIRECTORY)
        file->kind = 1u;
    else if (strstr(path, "EVENTS.CSV"))
        file->kind = 2u;
    else {
        assert(strstr(path, "STATE.CSV"));
        file->kind = 3u;
    }
    return 0;
}

ssize_t dfs_file_write(struct dfs_file *file, const void *buffer, size_t count)
{
    assert(file->kind == 2u || file->kind == 3u);
    const char *row = buffer;
    if (file->kind == 3u || row[0] == 'b')
        return (ssize_t)count;
    assert(count < sizeof(first_event) && event_pops == 1u);
    if (++event_writes == 1u) {
        memcpy(first_event, row, count);
        return (ssize_t)(count - 1u);
    }
    assert(event_writes == 2u && memcmp(row, first_event, count) == 0);
    return (ssize_t)count;
}

int dfs_file_flush(struct dfs_file *file) { assert(file->kind); return 0; }
int dfs_statfs(const char *path, struct statfs *info) { (void)path; (void)info; return -1; }
int runtime_running(void) { return running; }
int runtime_data_lock(rt_int32_t wait) { assert(wait == 0); return 1; }
void runtime_data_unlock(void) {}
bool runtime_data_take_log_event(RuntimeEvent *event)
{
    if (event_pops)
        return false;
    ++event_pops;
    *event = (RuntimeEvent){.boot_id = 2u, .time_us = now_us, .event_id = 1u};
    return true;
}

rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { assert(level == 0); }
rt_tick_t rt_tick_get(void) { return (rt_tick_t)(now_us / 1000u); }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }
rt_err_t rt_thread_mdelay(rt_int32_t ms) { now_us += (uint64_t)ms * 1000u; return RT_EOK; }
rt_err_t rt_thread_delay_until(rt_tick_t *last, rt_tick_t period)
{
    (void)last;
    (void)period;
    assert(event_writes == 2u);
    running = false;
    return RT_EOK;
}

Status clock_now_us(uint64_t *now) { *now = now_us; return STATUS_OK; }
Status clock_read(ClockInstant *clock)
{
    *clock = (ClockInstant){.boot_id = 2u, .monotonic_us = now_us, .time_epoch = 1u};
    return STATUS_OK;
}
Status time_get_status(TimeServiceStatus *out) { (void)out; return STATUS_NOT_READY; }
Status time_get_local_discipline_status(LocalTimebaseDisciplineStatus *out)
{ (void)out; return STATUS_NOT_READY; }
void sensor_gnss_log_status(GnssLogStatus *out) { *out = (GnssLogStatus){0}; }

int main(void)
{
    assert(task_log_storage_release() == STATUS_OK && unmount_calls == 0u);
    assert(task_log_storage_mount());
    struct dfs_file file = {.kind = 1u};
    fail_close = true;
    task_log_storage_close(&file);
    fail_close = false;
    assert(!file.kind && runtime_stats.sd_write_errors == 1u);

    unmount_failures = 2u;
    assert(task_log_storage_release() == STATUS_NOT_READY); /* Logger exit. */
    assert(!task_log_storage_mount() && mount_calls == 1u);
    assert(task_log_storage_release() == STATUS_NOT_READY); /* Main retry. */
    assert(task_log_storage_release() == STATUS_OK);
    assert(runtime_stats.sd_unmount_errors == 2u && unmount_calls == 3u);
    assert(task_log_storage_release() == STATUS_OK && unmount_calls == 3u);
    assert(task_log_storage_mount() && mount_calls == 2u);
    assert(task_log_storage_release() == STATUS_OK && !mounted);

    running = true;
    task_logger.entry(NULL);
    assert(!mounted && mount_calls == 4u && event_writes == 2u && event_pops == 1u);
    assert(runtime_stats.sd_write_errors == 2u && runtime_stats.log_event_drops == 0u);
    puts("SD recorder: close/mount recovery and event retry after short write PASS");
    return 0;
}
