#ifndef FLIGHT_TEST_DFS_FS_H
#define FLIGHT_TEST_DFS_FS_H

int dfs_mount(const char *device, const char *path, const char *type,
              unsigned long flags, const void *data);
int dfs_unmount(const char *path);
struct statfs;
int dfs_statfs(const char *path, struct statfs *info);

#endif
