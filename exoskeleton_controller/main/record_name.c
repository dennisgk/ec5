#include "record_name.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

bool record_name_parse(const char *name, uint32_t *sequence, uint32_t *id)
{
    size_t length = strlen(name);
    uint32_t number = 0, identifier = 0;
    const char *hex = name;
    if (length != 12) {
        const char *separator = strchr(name, '_');
        if (!separator || separator == name || separator - name > 10 ||
            strlen(separator + 1) != 12) {
            return false;
        }
        for (const char *p = name; p != separator; ++p) {
            if (*p < '0' || *p > '9') {
                return false;
            }
            uint32_t digit = (uint32_t)(*p - '0');
            if (number > (UINT32_MAX - digit) / 10) {
                return false;
            }
            number = number * 10 + digit;
        }
        if (!number) {
            return false;
        }
        hex = separator + 1;
    }
    if (strcmp(hex + 8, ".bin")) {
        return false;
    }
    for (unsigned i = 0; i < 8; ++i) {
        unsigned char c = (unsigned char)hex[i];
        uint32_t digit;
        if (c >= '0' && c <= '9') {
            digit = c - '0';
        } else if (c >= 'a' && c <= 'f') {
            digit = c - 'a' + 10u;
        } else if (c >= 'A' && c <= 'F') {
            digit = c - 'A' + 10u;
        } else {
            return false;
        }
        identifier = (identifier << 4) | digit;
    }
    if (!identifier) {
        return false;
    }
    *sequence = number;
    *id = identifier;
    return true;
}

bool record_name_format(char *name, size_t capacity, uint32_t sequence, uint32_t id)
{
    if (!sequence || !id) {
        return false;
    }
    int count = snprintf(name, capacity, "%04" PRIu32 "_%08" PRIx32 ".bin", sequence, id);
    return count > 0 && (size_t)count < capacity;
}
