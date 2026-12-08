#include "runtime_internal.h"
#include "fms_contract/fms_contract.h"
#include "task_log_export.h"
#include "telemetry_link/telemetry_link.h"
#include <assert.h>
#include <dfs_file.h>
#include <stdio.h>
#include <string.h>

static uint64_t now = 1000000u;
static uint16_t arm_state = ARM_STATE_DISARMED;
static bool fresh = true;
static unsigned open_count, response_count, critical_depth;
static bool tx_idle = true;
static uint8_t response[FLIGHT_LOG_DATA_LEN], response_id;

int runtime_running(void) { return 1; }
Status clock_now_us(uint64_t *time) { *time = now; return STATUS_OK; }
rt_base_t rt_enter_critical(void) { return ++critical_depth; }
void rt_exit_critical(void) { assert(critical_depth); --critical_depth; }
Status runtime_get_fms(FmsStateSnapshot *fms, PreArmCheckResult *prearm)
{
    (void)prearm;
    fms->arm_state = arm_state;
    return STATUS_OK;
}
int runtime_data_header_is_current(const ContractHeader *header, uint64_t when)
{
    assert(header && when == now);
    return fresh;
}

bool telemetry_link_tx_idle(void) { return tx_idle; }
bool telemetry_link_send_authenticated(uint32_t session, uint32_t id, uint8_t crc,
                                       const uint8_t *payload, size_t size)
{
    assert(session == 17u && tx_idle);
    assert((id == FLIGHT_LOG_ENTRY && size == FLIGHT_LOG_ENTRY_LEN && crc == FLIGHT_LOG_ENTRY_CRC) ||
           (id == FLIGHT_LOG_DATA && size == FLIGHT_LOG_DATA_LEN && crc == FLIGHT_LOG_DATA_CRC) ||
           (id == 253u && size == 51u && crc == 83u));
    memcpy(response, payload, size);
    response_id = (uint8_t)id;
    ++response_count;
    return true;
}

void fd_init(struct dfs_file *fd) { *fd = (struct dfs_file){0}; }

int dfs_file_open(struct dfs_file *fd, const char *path, int flags)
{
    /* The fixture has no mutation API. Every open must also be read-only. */
    if (strcmp(path, "/LOG") == 0) {
        assert(flags == (O_RDONLY | O_DIRECTORY));
        fd->kind = 1u;
    } else {
        assert(flags == O_RDONLY);
        assert(strcmp(path, "/LOG/F0000002/STATE.CSV") == 0);
        fd->kind = 2u;
    }
    ++open_count;
    return 0;
}

int dfs_file_close(struct dfs_file *fd)
{
    assert(fd->kind && open_count);
    fd->kind = 0;
    --open_count;
    return 0;
}

int dfs_file_getdents(struct dfs_file *fd, struct dirent *entry, size_t bytes)
{
    static const char *const names[] = {"F0000001", "f0000002", "..", "F000000z"};
    assert(fd->kind == 1u && bytes == sizeof(*entry));
    if ((size_t)fd->pos >= sizeof(names) / sizeof(names[0]))
        return 0;
    const char *name = names[fd->pos++];
    strcpy(entry->d_name, name);
    entry->d_namlen = (unsigned)strlen(name);
    entry->d_type = DT_DIR;
    return (int)sizeof(*entry);
}

int dfs_file_stat(const char *path, struct stat *info)
{
    if (!strcmp(path, "/LOG/F0000002/EVENTS.CSV"))
        return -1;
    assert(!strcmp(path, "/LOG/F0000002/STATE.CSV"));
    info->st_mode = S_IFREG;
    info->st_size = 185u;
    return 0;
}

off_t dfs_file_lseek(struct dfs_file *fd, off_t offset)
{
    assert(fd->kind == 2u && offset < 185);
    return fd->pos = offset;
}

ssize_t dfs_file_read(struct dfs_file *fd, void *buffer, size_t count)
{
    uint8_t *bytes = buffer;
    assert(fd->kind == 2u && fd->pos + (off_t)count <= 185 && count <= FLIGHT_LOG_CHUNK);
    for (size_t i = 0; i < count; ++i)
        bytes[i] = (uint8_t)fd->pos++;
    return (ssize_t)count;
}

static void tick(unsigned cycles)
{
    for (unsigned i = 0; i < cycles; ++i) {
        now += 4000u;
        log_export_worker_step(1u);
        log_export_publish();
    }
}

static void list(uint32_t session, uint8_t target)
{
    uint8_t p[] = {0, 0, 0xff, 0xff, target, 1};
    assert(log_export_receive(FLIGHT_LOG_REQUEST_LIST, p, session));
}

static void request_data(uint32_t offset, uint32_t count)
{
    uint8_t p[12] = {0};
    wire_u32(p, offset);
    wire_u32(p + 4, count);
    p[10] = p[11] = 1u;
    assert(log_export_receive(FLIGHT_LOG_REQUEST_DATA, p, 17u));
}

int main(void)
{
    log_export_reset();
    list(0u, 1u);
    list(17u, 0u);
    arm_state = ARM_STATE_ARMED;
    list(17u, 1u);
    tick(6);
    assert(!open_count && !response_count);
    arm_state = ARM_STATE_DISARMED;
    assert(!log_export_receive(121u, (uint8_t[]){1, 1}, 17u)); /* LOG_ERASE */
    list(17u, 1u);
    tick(2);
    list(17u, 1u); /* A retry must not restart the directory iterator. */
    tick(3);
    assert(response_count == 1u && response_id == FLIGHT_LOG_ENTRY && !open_count);
    assert(mavlink_log_u32(response + 4) == 185u);
    assert(mavlink_log_u16(response + 8) == 0u && mavlink_log_u16(response + 10) == 1u);

    request_data(0u, UINT32_MAX);
    tx_idle = false;
    tick(4);
    assert(open_count == 1u && response_count == 1u);
    tx_idle = true;
    tick(1);
    assert(response_id == FLIGHT_LOG_DATA && mavlink_log_u32(response) == 0u && response[6] == 90u);
    tick(1);
    assert(mavlink_log_u32(response) == 90u && response[6] == 90u && response[7] == 90u);
    tick(1);
    assert(mavlink_log_u32(response) == 180u && response[6] == 5u && !open_count);
    request_data(UINT32_MAX, UINT32_MAX);
    tick(1);
    assert(mavlink_log_u32(response) == UINT32_MAX && response[6] == 0u && !open_count);

    request_data(0u, 185u);
    tick(1);
    assert(open_count == 1u);
    const unsigned sent = response_count;
    fresh = false;
    tick(3);
    assert(!open_count && response_count == sent);
    fresh = true;
    list(17u, 1u);
    tick(5);
    request_data(0u, 185u);
    tick(1);
    const uint8_t end[] = {1, 1};
    assert(log_export_receive(FLIGHT_LOG_REQUEST_END, end, 17u));
    tick(3);
    assert(!open_count && !critical_depth);
    puts("Signed SD log list, bounded read, retries, cancellation and write/erase isolation: PASS");
}
