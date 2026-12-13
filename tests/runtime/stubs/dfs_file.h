#ifndef FLIGHT_TEST_DFS_FILE_H
#define FLIGHT_TEST_DFS_FILE_H

#include <fcntl.h>
#include <stddef.h>
#include <stdio.h>
#include <sys/stat.h>
#include <sys/types.h>

#define rt_snprintf snprintf
#define DT_DIR 4u

struct dirent {
    unsigned d_type, d_namlen;
    char d_name[32];
};

struct dfs_file {
    off_t pos;
    unsigned kind;
};

void fd_init(struct dfs_file *fd);
int dfs_file_open(struct dfs_file *fd, const char *path, int flags);
int dfs_file_close(struct dfs_file *fd);
int dfs_file_getdents(struct dfs_file *fd, struct dirent *entry, size_t bytes);
int dfs_file_stat(const char *path, struct stat *info);
off_t dfs_file_lseek(struct dfs_file *fd, off_t offset);
ssize_t dfs_file_read(struct dfs_file *fd, void *buffer, size_t count);
ssize_t dfs_file_write(struct dfs_file *fd, const void *buffer, size_t count);
int dfs_file_flush(struct dfs_file *fd);

#endif
