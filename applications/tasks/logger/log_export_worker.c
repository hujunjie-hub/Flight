#include "runtime_internal.h"
#include "task_log_export.h"

#if defined(FLIGHT_GCS_SIGNING_ENABLED) && defined(FLIGHT_LOGGER_ENABLE)
#include <dfs_file.h>
#include <string.h>

enum { EXPORT_FILES = 256, EXPORT_SCAN_LIMIT = 4096, EXPORT_MAX_FILE = 64 * 1024 * 1024 };
typedef struct {
    uint32_t directory, size;
    bool events;
} LogFile;

static struct {
    struct dfs_file fd;
    LogFile files[EXPORT_FILES];
    uint32_t generation, session, catalog_epoch, remaining, offset;
    unsigned scanned, seen, count, next, last;
    uint16_t read_id;
    bool open, scanning, catalog_valid, sending_list, sending_data;
} export;

static void close_file(void)
{
    if (export.open)
        (void)dfs_file_close(&export.fd);
    export.open = false;
}

void log_export_worker_close(void)
{
    close_file();
    export.session = 0;
    export.generation = 0;
    export.scanning = export.catalog_valid = export.sending_list = export.sending_data = false;
}

static bool parse_directory(const struct dirent *entry, uint32_t *directory)
{
    if (entry->d_type != DT_DIR || entry->d_namlen != 8u ||
        (entry->d_name[0] != 'F' && entry->d_name[0] != 'f'))
        return false;
    uint32_t id = 0;
    for (unsigned i = 1; i < 8u; ++i) {
        const unsigned c = (unsigned char)entry->d_name[i];
        if (c >= '0' && c <= '9')
            id = id * 16u + c - '0';
        else if ((c | 32u) >= 'a' && (c | 32u) <= 'f')
            id = id * 16u + (c | 32u) - 'a' + 10u;
        else
            return false;
    }
    *directory = id;
    return true;
}

static void path_for_file(char *path, size_t size, uint32_t directory, bool events)
{
    rt_snprintf(path, size, "/LOG/F%07x/%s", (unsigned)directory, events ? "EVENTS.CSV" : "STATE.CSV");
}

static void scan_entry(const struct dirent *entry, uint32_t active)
{
    uint32_t directory;
    if (!parse_directory(entry, &directory) || directory == active)
        return;
    for (unsigned i = 0; i < 2u; ++i) {
        char path[sizeof("/LOG/F1234567/EVENTS.CSV")];
        struct stat info;
        path_for_file(path, sizeof(path), directory, i != 0u);
        if (dfs_file_stat(path, &info) != 0 || !S_ISREG(info.st_mode) ||
            info.st_size <= 0 || info.st_size > EXPORT_MAX_FILE)
            continue;
        export.files[export.seen++ % EXPORT_FILES] =
            (LogFile){directory, (uint32_t)info.st_size, i != 0u};
    }
}

static const LogFile *file_for_id(unsigned id)
{
    return &export.files[(export.seen - export.count + id) % EXPORT_FILES];
}

static void list_range(const FlightLogRequest *request)
{
    export.next = request->first;
    export.last = request->last < export.count ? (unsigned)request->last + 1u : export.count;
}

static void reply_error(uint32_t generation, const char *message)
{
    LogExportReply reply = {.generation = generation, .message = 253, .crc = 83, .length = 51};
    reply.data[0] = 4u;
    memcpy(reply.data + 1, message, strlen(message));
    (void)log_export_worker_reply(&reply);
}

static void step_list(uint32_t active, const FlightLogRequest *request)
{
    if (export.scanning) {
        struct dirent entry;
        const int result = dfs_file_getdents(&export.fd, &entry, sizeof(entry));
        if (result == (int)sizeof(entry))
            scan_entry(&entry, active);
        if (result > 0 && ++export.scanned < EXPORT_SCAN_LIMIT)
            return;
        close_file();
        export.scanning = false;
        if (result < 0) {
            export.sending_list = false;
            reply_error(export.generation, "Flight: SD log listing failed");
            return;
        }
        export.count = export.seen < EXPORT_FILES ? export.seen : EXPORT_FILES;
        export.catalog_valid = true;
        list_range(request);
    }
    LogExportReply reply = {.generation = export.generation, .message = FLIGHT_LOG_ENTRY,
                            .crc = FLIGHT_LOG_ENTRY_CRC, .length = FLIGHT_LOG_ENTRY_LEN};
    const bool found = export.next < export.last;
    if (found) {
        wire_u32(reply.data + 4, file_for_id(export.next)->size);
        wire_u16(reply.data + 8, (uint16_t)export.next);
        wire_u16(reply.data + 10, (uint16_t)export.count);
        wire_u16(reply.data + 12, (uint16_t)(export.count - 1u));
    }
    if (log_export_worker_reply(&reply) && (!found || ++export.next >= export.last))
        export.sending_list = false;
}

static void step_data(void)
{
    LogExportReply reply = {.generation = export.generation, .message = FLIGHT_LOG_DATA,
                            .crc = FLIGHT_LOG_DATA_CRC, .length = FLIGHT_LOG_DATA_LEN};
    const LogFile *file = file_for_id(export.read_id);
    const uint8_t count = mavlink_log_chunk_size(file->size, export.offset, export.remaining);
    wire_u32(reply.data, export.offset);
    wire_u16(reply.data + 4, export.read_id);
    reply.data[6] = count;
    if (count && (!export.open ||
        (uint32_t)export.fd.pos != export.offset ||
        dfs_file_read(&export.fd, reply.data + 7, count) != (ssize_t)count)) {
        close_file();
        export.sending_data = false;
        reply_error(export.generation, "Flight: SD log read failed");
        return;
    }
    if (!log_export_worker_reply(&reply))
        return;
    export.offset += count;
    export.remaining -= count;
    if (!count || !export.remaining || export.offset == file->size) {
        close_file();
        export.sending_data = false;
    }
}

static void begin_request(const LogExportInput *input, uint32_t active_directory)
{
    const FlightLogRequest *request = &input->request;
    export.generation = input->generation;
    export.sending_data = false;
    export.sending_list = input->message == FLIGHT_LOG_REQUEST_LIST;
    /* A repeated list while scanning updates the requested ID range without
     * rewinding the FAT iterator. Any other request closes the previous file. */
    if (export.sending_list && export.scanning)
        return;
    close_file();
    export.scanning = false;
    if (export.sending_list) {
        if (export.catalog_valid) {
            list_range(request);
            return;
        }
        export.seen = export.scanned = 0u;
        fd_init(&export.fd);
        export.open = dfs_file_open(&export.fd, "/LOG", O_RDONLY | O_DIRECTORY) >= 0;
        export.scanning = export.open;
        if (!export.open) {
            export.sending_list = false;
            reply_error(export.generation, "Flight: SD log directory unavailable");
        }
        return;
    }
    if (!export.catalog_valid || request->id >= export.count) {
        reply_error(export.generation, "Flight: list SD logs before requesting data");
        return;
    }
    const LogFile *file = file_for_id(request->id);
    if (file->directory == active_directory) {
        reply_error(export.generation, "Flight: log is still open for recording");
        return;
    }
    export.read_id = request->id;
    export.offset = request->offset;
    export.remaining = request->count;
    if (mavlink_log_chunk_size(file->size, export.offset, export.remaining)) {
        char path[sizeof("/LOG/F1234567/EVENTS.CSV")];
        path_for_file(path, sizeof(path), file->directory, file->events);
        fd_init(&export.fd);
        export.open = dfs_file_open(&export.fd, path, O_RDONLY) >= 0;
        if (!export.open || dfs_file_lseek(&export.fd, (off_t)export.offset) != (off_t)export.offset) {
            close_file();
            reply_error(export.generation, "Flight: unable to open or seek in SD log");
            return;
        }
    }
    export.sending_data = true;
}

bool log_export_worker_step(uint32_t active_directory)
{
    LogExportInput input;
    bool reply_pending;
    if (!log_export_worker_input(&input, &reply_pending) || !log_export_permitted()) {
        if (export.session)
            log_export_worker_close();
        return false;
    }
    if (export.session != input.session || export.catalog_epoch != input.catalog_epoch) {
        log_export_worker_close();
        export.session = input.session;
        export.catalog_epoch = input.catalog_epoch;
    }
    if (export.generation != input.generation)
        begin_request(&input, active_directory);
    if (reply_pending)
        return true;
    if (export.sending_list)
        step_list(active_directory, &input.request);
    else if (export.sending_data)
        step_data();
    return export.sending_list || export.sending_data;
}
#endif
