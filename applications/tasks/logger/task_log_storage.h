#ifndef FLIGHT_TASK_LOG_STORAGE_H
#define FLIGHT_TASK_LOG_STORAGE_H

#include "ports/port_api.h"
#include <stdbool.h>

struct dfs_file;

bool task_log_storage_mount(void);
void task_log_storage_close(struct dfs_file *file);
/* The logger owns the volume while it runs. Runtime may retry after the join. */
Status task_log_storage_release(void);

#endif
