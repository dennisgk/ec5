#include "sd_record.h"
#include "autoconfig.h"
#include "capture_bridge.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "record_name.h"
#include "serial_frame.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define DIRECTORY "/sdcard/records"
#define LATEST DIRECTORY "/latest.id"
#define QUEUE_ITEMS 2048
#define BLOCK_ITEMS 128

static QueueHandle_t queue;
static SemaphoreHandle_t finished;
static TaskHandle_t task;
static atomic_bool active, busy;
static atomic_uint error_code, discarded;
static FILE *output, *download;
static uint8_t header[SD_RECORD_HEADER];
static uint32_t identifier, download_id, download_offset;
static unsigned download_credits;
static uint64_t started;
static portMUX_TYPE producer_guard = portMUX_INITIALIZER_UNLOCKED;

static void put_time(uint8_t *out, uint64_t time)
{
    write_u32(&out, (uint32_t)time);
    write_u32(&out, (uint32_t)(time >> 32));
}

static int path_for(uint32_t id, char path[64])
{
    // Download credit requests repeatedly look up one ID. Avoid a directory
    // traversal per BLE chunk while retaining validation of the opened header.
    static uint32_t cached_id;
    static char cached_path[64];
    struct stat st;
    if (id && id == cached_id && stat(cached_path, &st) == 0) {
        memcpy(path, cached_path, sizeof(cached_path));
        return 1;
    }
    DIR *directory = opendir(DIRECTORY);
    if (!directory) {
        return -1;
    }
    int found = 0;
    struct dirent *entry;
    while (true) {
        errno = 0;
        entry = readdir(directory);
        if (!entry) {
            if (errno) {
                found = -1;
            }
            break;
        }
        uint32_t sequence, candidate;
        if (record_name_parse(entry->d_name, &sequence, &candidate) && candidate == id) {
            int length = snprintf(path, 64, DIRECTORY "/%s", entry->d_name);
            found = length > 0 && length < 64 ? 1 : -1;
            break;
        }
    }
    closedir(directory);
    if (found == 1) {
        cached_id = id;
        memcpy(cached_path, path, sizeof(cached_path));
    }
    return found;
}

static bool reserve_sequence(uint32_t *next)
{
    nvs_handle_t storage;
    if (nvs_open("recordings", NVS_READWRITE, &storage) != ESP_OK) {
        return false;
    }
    uint32_t last = 0;
    esp_err_t status = nvs_get_u32(storage, "last_seq", &last);
    DIR *directory = NULL;
    bool good = status == ESP_OK || status == ESP_ERR_NVS_NOT_FOUND;
    if (good) {
        directory = opendir(DIRECTORY);
        good = directory != NULL;
    }
    if (directory) {
        struct dirent *entry;
        while (true) {
            errno = 0;
            entry = readdir(directory);
            if (!entry) {
                good = errno == 0;
                break;
            }
            uint32_t sequence, id;
            if (record_name_parse(entry->d_name, &sequence, &id) && sequence > last) {
                last = sequence;
            }
        }
        closedir(directory);
    }
    good = good && last != UINT32_MAX;
    if (good) {
        *next = last + 1;
        // Reserve durably BEFORE creating/admitting a recording. A failed
        // start consumes its number; deleting a recording does not recycle it.
        good = nvs_set_u32(storage, "last_seq", *next) == ESP_OK && nvs_commit(storage) == ESP_OK;
    }
    nvs_close(storage);
    return good;
}

static void enqueue(const uint8_t item[SD_RECORD_ITEM])
{
    if (xQueueSend(queue, item, 0) != pdTRUE) {
        atomic_fetch_add(&discarded, 1);
        unsigned expected = 0;
        atomic_compare_exchange_strong(&error_code, &expected, 1);
    }
}

static void writer(void *unused)
{
    (void)unused;
    static uint8_t block[BLOCK_ITEMS * SD_RECORD_ITEM];
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t crc = read_u32(header + 60);
        uint64_t bytes = SD_RECORD_HEADER + read_u16(header + 14);
        uint64_t last_sync = (uint64_t)esp_timer_get_time();
        while (atomic_load(&busy)) {
            unsigned count = 0;
            while (count < BLOCK_ITEMS && xQueueReceive(queue, block + count * SD_RECORD_ITEM, 0)) {
                ++count;
            }
            if (count && atomic_load(&error_code) < 2) {
                size_t size = count * SD_RECORD_ITEM;
                if (bytes + size > 0x7ffff000u || fwrite(block, 1, size, output) != size) {
                    atomic_store(&error_code, 2);
                    atomic_store(&active, false);
                } else {
                    crc = serial_crc(crc, block, size);
                    bytes += size;
                }
            }
            uint64_t now = (uint64_t)esp_timer_get_time();
            if (now - last_sync >= 1000000 && atomic_load(&error_code) < 2) {
                if (fflush(output) || fsync(fileno(output))) {
                    atomic_store(&error_code, 3);
                    atomic_store(&active, false);
                }
                last_sync = now;
            }
            if (!atomic_load(&active) && !uxQueueMessagesWaiting(queue)) {
                put_time(header + 40, capture_bridge_now_us());
                uint8_t *out = header + 48;
                write_u32(&out, atomic_load(&discarded));
                write_u32(&out, atomic_load(&error_code));
                write_u32(&out, atomic_load(&error_code) < 2);
                write_u32(&out, crc);
                bool good = !fseek(output, 0, SEEK_SET) &&
                            fwrite(header, 1, sizeof(header), output) == sizeof(header);
                good = !fflush(output) && good;
                good = !fsync(fileno(output)) && good;
                good = !fclose(output) && good;
                output = NULL;
                if (!good) {
                    atomic_store(&error_code, 3);
                }
                portENTER_CRITICAL(&producer_guard);
                atomic_store(&busy, false);
                xSemaphoreGive(finished);
                portEXIT_CRITICAL(&producer_guard);
                break;
            }
            if (count < BLOCK_ITEMS) {
                // Deliberate batching; neither acquisition nor BLE performs these writes.
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
            }
        }
    }
}

uint8_t sd_record_start(unsigned slot, const mobile_profile *profile, uint64_t host_unix_us)
{
    if (atomic_load(&busy)) {
        return STATUS_NOT_READY;
    }
    sd_record_download_close();
    if (!sd_mount_card() || (mkdir(DIRECTORY, 0777) && errno != EEXIST)) {
        return STATUS_STORAGE;
    }
    if (!queue) {
        queue = xQueueCreate(QUEUE_ITEMS, SD_RECORD_ITEM);
    }
    if (!finished) {
        finished = xSemaphoreCreateBinary();
    }
    if (!queue || !finished ||
        (!task && xTaskCreate(writer, "sd_record", 8192, NULL, 3, &task) != pdPASS)) {
        return STATUS_INTERNAL;
    }
    char path[64];
    uint32_t sequence;
    if (!reserve_sequence(&sequence)) {
        return STATUS_STORAGE;
    }
    for (unsigned attempt = 0; attempt < 16; ++attempt) {
        identifier = esp_random();
        int found = path_for(identifier, path);
        if (found < 0) {
            return STATUS_STORAGE;
        }
        if (identifier && !found) {
            break;
        }
        identifier = 0;
    }
    char name[32];
    if (!identifier || !record_name_format(name, sizeof(name), sequence, identifier)) {
        return STATUS_STORAGE;
    }
    snprintf(path, sizeof(path), DIRECTORY "/%s", name);
    int descriptor = open(path, O_CREAT | O_EXCL | O_RDWR, 0666);
    if (descriptor < 0) {
        return STATUS_STORAGE;
    }
    output = fdopen(descriptor, "w+b");
    if (!output) {
        close(descriptor);
        return STATUS_STORAGE;
    }
    setvbuf(output, NULL, _IOFBF, 4096);
    memset(header, 0, sizeof(header));
    memcpy(header, "EC5REC01", 8);
    uint8_t *out = header + 8;
    write_u16(&out, 2);
    write_u16(&out, SD_RECORD_HEADER + profile->size);
    write_u16(&out, SD_RECORD_ITEM);
    write_u16(&out, profile->size);
    write_u32(&out, identifier);
    header[20] = slot;
    out = header + 24;
    write_u32(&out, profile->revision);
    out = header + 28;
    write_u32(&out, 1); // Clock domain: LP acquisition clock, boot-calibrated microseconds.
    put_time(header + 64, host_unix_us);
    out = header + 60;
    write_u32(&out, serial_crc(0, profile->bytes, profile->size));
    bool good = fwrite(header, 1, sizeof(header), output) == sizeof(header) &&
                fwrite(profile->bytes, 1, profile->size, output) == profile->size;
    good = !fflush(output) && good;
    good = !fsync(fileno(output)) && good;
    FILE *latest = good ? fopen(LATEST, "wb") : NULL;
    if (latest) {
        good = fwrite(header + 16, 1, 4, latest) == 4;
        good = !fflush(latest) && good;
        good = !fsync(fileno(latest)) && good;
        good = !fclose(latest) && good;
    } else {
        good = false;
    }
    if (!good) {
        fclose(output);
        output = NULL;
        return STATUS_STORAGE;
    }
    xQueueReset(queue);
    xSemaphoreTake(finished, 0);
    atomic_store(&discarded, 0);
    atomic_store(&error_code, 0);
    // All slow SD preparation is complete. Establish time zero and the initial
    // manual value together before admitting acquisition records. The final
    // header is committed by the writer on Stop; an unfinished file stays invalid.
    uint8_t initial[SD_RECORD_ITEM] = {1};
    portENTER_CRITICAL(&producer_guard);
    started = capture_bridge_now_us();
    put_time(header + 32, started);
    put_time(header + 72, (uint64_t)esp_timer_get_time());
    put_time(initial + 4, started);
    enqueue(initial);
    atomic_store(&busy, true);
    atomic_store(&active, true);
    portEXIT_CRITICAL(&producer_guard);
    xTaskNotifyGive(task);
    return STATUS_OK;
}

uint8_t sd_record_stop(void)
{
    if (atomic_load(&busy)) {
        portENTER_CRITICAL(&producer_guard);
        atomic_store(&active, false);
        portEXIT_CRITICAL(&producer_guard);
        xTaskNotifyGive(task);
        if (xSemaphoreTake(finished, pdMS_TO_TICKS(7000)) != pdTRUE) {
            return STATUS_NOT_READY;
        }
    }
    return atomic_load(&error_code) ? STATUS_STORAGE : STATUS_OK;
}

bool sd_record_busy(void)
{
    return atomic_load(&busy);
}
bool sd_record_active(void)
{
    return atomic_load(&active);
}
unsigned sd_record_error(void)
{
    return atomic_load(&error_code);
}
uint32_t sd_record_dropped(void)
{
    return atomic_load(&discarded);
}
uint32_t sd_record_id(void)
{
    return identifier;
}
uint64_t sd_record_started(void)
{
    return started;
}

void sd_record_sample(unsigned board, const emg_sample *sample)
{
    if (!atomic_load(&active) || sample->time_us < started) {
        return;
    }
    uint8_t item[SD_RECORD_ITEM] = {0, (uint8_t)board};
    put_time(item + 4, sample->time_us);
    uint8_t *out = item + 12;
    write_u32(&out, sample->sequence);
    write_u32(&out, (uint32_t)sample->raw);
    portENTER_CRITICAL(&producer_guard);
    if (atomic_load(&active)) {
        enqueue(item);
    }
    portEXIT_CRITICAL(&producer_guard);
}

uint8_t sd_record_manual(uint32_t id, int step, uint64_t host_elapsed, uint64_t *device_time)
{
    if (step < -4 || step > 4 || id != identifier || !atomic_load(&active)) {
        return STATUS_NOT_READY;
    }
    uint8_t item[SD_RECORD_ITEM] = {1, 0, (uint8_t)(int8_t)step};
    *device_time = capture_bridge_now_us();
    put_time(item + 4, *device_time);
    put_time(item + 12, host_elapsed);
    if (xQueueSend(queue, item, 0) != pdTRUE) {
        atomic_fetch_add(&discarded, 1);
        unsigned expected = 0;
        atomic_compare_exchange_strong(&error_code, &expected, 1);
        return STATUS_STORAGE;
    }
    return STATUS_OK;
}

uint8_t sd_record_info(uint32_t id, uint8_t reply[14])
{
    if (atomic_load(&busy) || !sd_mount_card()) {
        return STATUS_NOT_READY;
    }
    if (!id) {
        FILE *latest = fopen(LATEST, "rb");
        uint8_t bytes[4];
        if (!latest) {
            return STATUS_STORAGE;
        }
        bool good = fread(bytes, 1, 4, latest) == 4;
        fclose(latest);
        if (!good) {
            return STATUS_STORAGE;
        }
        id = read_u32(bytes);
    }
    char path[64];
    if (path_for(id, path) != 1) {
        return STATUS_STORAGE;
    }
    FILE *file = fopen(path, "rb");
    uint8_t bytes[SD_RECORD_HEADER];
    if (!file) {
        return STATUS_STORAGE;
    }
    bool good = fread(bytes, 1, sizeof(bytes), file) == sizeof(bytes) &&
                !memcmp(bytes, "EC5REC01", 8) && read_u32(bytes + 16) == id &&
                !fseek(file, 0, SEEK_END);
    long size = good ? ftell(file) : -1;
    fclose(file);
    if (size < SD_RECORD_HEADER) {
        return STATUS_STORAGE;
    }
    write_u32(&reply, id);
    write_u32(&reply, (uint32_t)size);
    *reply++ = (uint8_t)read_u32(bytes + 52);
    *reply++ = read_u32(bytes + 56) == 1;
    write_u32(&reply, read_u32(bytes + 48));
    return STATUS_OK;
}

void sd_record_download_close(void)
{
    if (download) {
        fclose(download);
    }
    download = NULL;
    download_credits = 0;
}

uint8_t sd_record_download(uint32_t id, uint32_t offset, unsigned credits)
{
    if (credits > 32 || atomic_load(&busy)) {
        return STATUS_NOT_READY;
    }
    if (!credits) {
        sd_record_download_close();
        return STATUS_OK;
    }
    uint8_t info[14];
    uint8_t status = sd_record_info(id, info);
    if (status || offset >= read_u32(info + 4)) {
        return status ? status : STATUS_INVALID;
    }
    if (!download || download_id != id) {
        sd_record_download_close();
        char path[64];
        if (path_for(id, path) != 1) {
            return STATUS_STORAGE;
        }
        download = fopen(path, "rb");
        if (!download) {
            return STATUS_STORAGE;
        }
        download_id = id;
    }
    if (fseek(download, (long)offset, SEEK_SET)) {
        sd_record_download_close();
        return STATUS_STORAGE;
    }
    download_offset = offset;
    download_credits = credits;
    return STATUS_OK;
}

bool sd_record_downloading(void)
{
    return download_credits != 0;
}

size_t sd_record_download_next(uint8_t *packet, size_t capacity)
{
    if (!download_credits || !download || capacity <= 10) {
        return 0;
    }
    size_t count = fread(packet + 10, 1, capacity - 10, download);
    if (!count) {
        download_credits = 0;
        return 0;
    }
    uint8_t *out = packet;
    *out++ = 2;
    *out++ = 16;
    write_u32(&out, download_id);
    write_u32(&out, download_offset);
    download_offset += count;
    --download_credits;
    return count + 10;
}
