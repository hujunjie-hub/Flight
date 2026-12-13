#include "task_log_storage.h"
#include "runtime_internal.h"
#include <dfs_file.h>
#include <dfs_fs.h>

/* Mount ownership outlives the recorder stack if unmount fails at exit. */
static bool sd_mounted;

bool task_log_storage_mount(void)
{
    if (sd_mounted || dfs_mount("sd", "/", "elm", 0, RT_NULL) != 0)
        return false;
    sd_mounted = true;
    return true;
}

void task_log_storage_close(struct dfs_file *file)
{
    /* DFS v1 consumes the vnode even when FatFs reports a flush/close error. */
    if (dfs_file_close(file) != 0)
        ++runtime_stats.sd_write_errors;
}

Status task_log_storage_release(void)
{
    if (!sd_mounted)
        return STATUS_OK;
    if (dfs_unmount("/") != 0) {
        ++runtime_stats.sd_unmount_errors;
        return STATUS_NOT_READY;
    }
    sd_mounted = false;
    return STATUS_OK;
}
