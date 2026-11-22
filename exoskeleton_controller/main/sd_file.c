#include "autoconfig.h"
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <io.h>
#define SYNC(file) _commit(_fileno(file))
#else
#include <unistd.h>
#define SYNC(file) fsync(fileno(file))
#endif

static bool verified(const char *path, const uint8_t *data, size_t size)
{
    FILE *file = fopen(path, "rb");
    if (!file) {
        return false;
    }
    uint8_t bytes[256];
    bool good = true;
    while (size && good) {
        size_t count = size < sizeof(bytes) ? size : sizeof(bytes);
        good = fread(bytes, 1, count, file) == count && !memcmp(bytes, data, count);
        data += count;
        size -= count;
    }
    good = good && fgetc(file) == EOF && !ferror(file);
    return fclose(file) == 0 && good;
}

bool sd_replace_file(const char *path, const char *temp, const char *backup, const void *data,
                     size_t size)
{
    FILE *file = fopen(temp, "wb");
    if (!file) {
        return false;
    }
    bool good = fwrite(data, 1, size, file) == size;
    good = fflush(file) == 0 && good;
    good = SYNC(file) == 0 && good;
    good = fclose(file) == 0 && good;
    if (!good || !verified(temp, data, size)) {
        return false;
    }
    struct stat st;
    if (stat(path, &st) == 0) {
        if (backup) {
            good = (remove(backup) == 0 || errno == ENOENT) && rename(path, backup) == 0;
        } else {
            // The caller already recovered from backup. Preserve that copy.
            good = remove(path) == 0;
        }
    } else {
        good = errno == ENOENT;
    }
    return good && rename(temp, path) == 0;
}
