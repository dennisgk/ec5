#include "mobile_profile.h"
#include "autoconfig.h"
#include "emg_signal.h"
#include "serial_frame.h"
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef EC5_PROFILE_DIRECTORY
#define EC5_PROFILE_DIRECTORY "/sdcard"
#endif
#define CATALOG_PATH EC5_PROFILE_DIRECTORY "/profiles.dat"
#define CATALOG_TEMP EC5_PROFILE_DIRECTORY "/profiles.tmp"
#define CATALOG_BACKUP EC5_PROFILE_DIRECTORY "/profiles.bak"
#define CATALOG_MAX (9 + MOBILE_PROFILE_COUNT * (6 + MOBILE_PROFILE_BYTES))

/* Allocate occupied slots only; raising the limit must not reserve 58 KiB upfront. */
static mobile_profile *profiles[MOBILE_PROFILE_COUNT];
static unsigned count;
static bool loaded, loaded_from_backup;

static void clear_profiles(void)
{
    for (unsigned n = 0; n < MOBILE_PROFILE_COUNT; ++n) {
        free(profiles[n]);
        profiles[n] = NULL;
    }
    count = 0;
}

static bool valid_name(const uint8_t *name, size_t length)
{
    if (!length || length > 32 || name[0] == ' ' || name[length - 1] == ' ') {
        return false;
    }
    for (size_t i = 0; i < length;) {
        unsigned c = name[i++], extra = 0, minimum = 0;
        if (c >= 0xc2 && c <= 0xdf) {
            c &= 0x1f;
            extra = 1;
            minimum = 0x80;
        } else if (c >= 0xe0 && c <= 0xef) {
            c &= 0x0f;
            extra = 2;
            minimum = 0x800;
        } else if (c >= 0xf0 && c <= 0xf4) {
            c &= 7;
            extra = 3;
            minimum = 0x10000;
        } else if (c < 32 || c >= 127) {
            return false;
        }
        if (extra > length - i) {
            return false;
        }
        for (unsigned n = 0; n < extra; ++n) {
            if ((name[i] & 0xc0) != 0x80) {
                return false;
            }
            c = (c << 6) | (name[i++] & 0x3f);
        }
        if (c < minimum || c > 0x10ffff || (c >= 0xd800 && c <= 0xdfff) ||
            (c >= 0x80 && c <= 0x9f)) {
            return false;
        }
    }
    return true;
}

static bool decode_board(const uint8_t **cursor, const uint8_t *end, emg_profile_board *board)
{
    const uint8_t *p = *cursor;
    if (end - p < 7) {
        return false;
    }
    board->hardware = (board_config){.ina_gain = p[0],
                                     .adc_gain = p[1],
                                     .high_pass = read_u16(p + 2),
                                     .low_pass = read_u16(p + 4)};
    unsigned notches = p[6];
    p += 7;
    if (emg_gain_code(board->hardware.ina_gain) < 0 ||
        emg_gain_code(board->hardware.adc_gain) < 0 || board->hardware.high_pass < 33 ||
        board->hardware.high_pass > 709 || board->hardware.low_pass < 1520 ||
        board->hardware.low_pass > 4500 || notches > MAX_NOTCH_FILTERS ||
        (size_t)(end - p) < 6 * notches + 1) {
        return false;
    }
    board->processing.notch_enabled = notches != 0;
    board->processing.notch_count = (uint8_t)notches;
    for (unsigned n = 0; n < notches; ++n, p += 6) {
        uint16_t hz = read_u16(p), width = read_u16(p + 2);
        int16_t db = (int16_t)read_u16(p + 4);
        if (hz < 10 || hz > 4990 || width < 1 || width > 1000 || width >= 2 * hz ||
            width >= 2 * (5000 - hz) || db < -600 || db > -1) {
            return false;
        }
        board->processing.notches[n] = (notch_filter_config){true, hz, width, db};
    }
    board->range_count = *p++;
    if (board->range_count > MAX_IGNORE_RANGES || (size_t)(end - p) < 8 * board->range_count + 12) {
        return false;
    }
    for (unsigned n = 0; n < board->range_count; ++n, p += 8) {
        float low = read_float(p), high = read_float(p + 4);
        if (!isfinite(low) || !isfinite(high) || low < 0 || low >= high || high > 500) {
            return false;
        }
        board->ranges[n] = (ignore_range){true, low, high};
    }
    emg_detection_config *curve = &board->curve;
    curve->threshold = read_float(p);
    curve->maximum = read_float(p + 4);
    curve->velocity = (int16_t)read_u16(p + 8);
    curve->maximum_velocity = (int16_t)read_u16(p + 10);
    *cursor = p + 12;
    int min = curve->velocity, max = curve->maximum_velocity;
    return isfinite(curve->threshold) && isfinite(curve->maximum) && curve->threshold > 0 &&
           curve->maximum > curve->threshold && abs(min) <= 500 && abs(max) <= 500 &&
           min * max >= 0;
}

bool mobile_profile_decode(const uint8_t *data, size_t size, mobile_profile_settings *s)
{
    if (size < 2 || size > MOBILE_PROFILE_BYTES || data[0] < 1 || data[0] > 19 ||
        data[1] > size - 2 || !valid_name(data + 2, data[1])) {
        return false;
    }
    unsigned version = data[0];
    const uint8_t *p = data + 2 + data[1], *end = data + size;
    *s = (mobile_profile_settings){0};
    if (version >= 4) {
        if (end - p != (version == 19 ? 30 : version >= 13 ? 24 : version >= 11 ? 15 : 11)) {
            return false;
        }
        s->emg.detector_type = (uint8_t)(version >= 13 ? version - 7 : version >= 11 ? version - 5 : version - 3);
        s->emg.flexion_confidence = version >= 11 ? read_u16(p + 11) : 500;
        s->emg.extension_confidence = version >= 11 ? read_u16(p + 13) : 500;
        if (s->emg.flexion_confidence > 999 || s->emg.extension_confidence > 999) {
            return false;
        }
        s->emg.board_mask = 3;
        s->emg.flexion_maximum = (int16_t)read_u16(p);
        s->emg.extension_minimum = (int16_t)read_u16(p + 2);
        s->maximum_angle = read_float(p + 4);
        if (version == 19) {
            s->emg.blend_a = p[24];
            s->emg.blend_b = p[25];
            s->emg.blend_weight_a = read_u16(p + 26);
            s->emg.blend_weight_b = read_u16(p + 28);
            if (p[24] < 8 || p[24] > 11 || p[25] < 8 || p[25] > 11 || p[24] == p[25] ||
                s->emg.blend_weight_a > 1000 || s->emg.blend_weight_b > 1000 ||
                s->emg.blend_weight_a + s->emg.blend_weight_b == 0) {
                return false;
            }
        }
        if (version >= 13) {
            if (p[15] > 1) {
                return false;
            }
            s->emg.angle_confidence = (emg_angle_confidence){
                .enabled = p[15] != 0,
                .maximum_angle = s->maximum_angle,
                .flexion_zero = read_u16(p + 16),
                .flexion_maximum = read_u16(p + 18),
                .extension_zero = read_u16(p + 20),
                .extension_maximum = read_u16(p + 22)};
            const emg_angle_confidence *a = &s->emg.angle_confidence;
            if (a->flexion_zero > 999 || a->flexion_maximum > 999 ||
                a->extension_zero > 999 || a->extension_maximum > 999) {
                return false;
            }
        }
        uint16_t interval = read_u16(p + 9);
        if (s->emg.flexion_maximum < 0 || s->emg.flexion_maximum > 500 ||
            s->emg.extension_minimum > 0 || s->emg.extension_minimum < -500 || p[8] > 1 ||
            interval < 100 || !isfinite(s->maximum_angle) || s->maximum_angle <= 0 ||
            s->maximum_angle > 180) {
            return false;
        }
        s->resend_ms = p[8] ? interval : 0;
        for (unsigned b = 0; b < 2; ++b) {
            s->emg.boards[b].hardware = (board_config){.ina_gain = version >= 9 ? 4 : 16,
                                                       .adc_gain = version >= 9 ? 4 : 1,
                                                       .high_pass = version == 8 ? 709 : 200,
                                                       .low_pass = version == 8 ? 1520 : 4500};
            s->emg.boards[b].processing = (processing_config){
                .integration_ms = 100, .hop = 128, .window = 1, .remove_mean = true};
            s->emg.boards[b].curve = (emg_detection_config){.threshold = 0.001f, .maximum = 0.01f};
        }
        return true;
    }
    if (version < 3) {
        if (p == end || *p > 1) {
            return false;
        }
        unsigned board = *p++;
        s->emg.board_mask = 1u << board;
        if (!decode_board(&p, end, &s->emg.boards[board])) {
            return false;
        }
    } else {
        s->emg.board_mask = 3;
        if (!decode_board(&p, end, &s->emg.boards[0]) ||
            !decode_board(&p, end, &s->emg.boards[1])) {
            return false;
        }
        emg_detection_config a = s->emg.boards[0].curve, b = s->emg.boards[1].curve;
        if (!a.maximum_velocity || !b.maximum_velocity || a.velocity * b.velocity >= 0) {
            return false;
        }
    }
    unsigned tail = version == 1 ? 10 : version == 2 ? 13 : 15;
    if ((size_t)(end - p) != tail) {
        return false;
    }
    uint16_t integration = read_u16(p), hop = read_u16(p + 2);
    if (integration < 10 || integration > 1000 || (hop != 64 && hop != 128 && hop != 256) ||
        p[4] > 1 || p[5] > 1) {
        return false;
    }
    for (unsigned b = 0; b < 2; ++b) {
        processing_config *processing = &s->emg.boards[b].processing;
        processing->integration_ms = integration;
        processing->hop = hop;
        processing->window = p[4];
        processing->remove_mean = p[5];
    }
    s->maximum_angle = read_float(p + 6);
    if (version >= 2) {
        uint16_t interval = read_u16(p + 11);
        if (p[10] > 1 || interval < 100) {
            return false;
        }
        s->resend_ms = p[10] ? interval : 0;
    }
    if (version == 3) {
        s->emg.absolute_velocity_minimum = read_u16(p + 13);
        if (s->emg.absolute_velocity_minimum > 500) {
            return false;
        }
    }
    return isfinite(s->maximum_angle) && s->maximum_angle > 0 && s->maximum_angle <= 180;
}

static int read_catalog(const char *path)
{
    FILE *file = fopen(path, "rb");
    if (!file) {
        return errno == ENOENT ? 0 : -1;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return -1;
    }
    long length_on_disk = ftell(file);
    if (length_on_disk < 9 || length_on_disk > CATALOG_MAX || fseek(file, 0, SEEK_SET) != 0) {
        fclose(file);
        return -1;
    }
    size_t capacity = (size_t)length_on_disk + 1;
    uint8_t *data = malloc(capacity);
    if (!data) {
        fclose(file);
        return -1;
    }
    size_t size = fread(data, 1, capacity, file);
    bool good = !ferror(file) && size == (size_t)length_on_disk && !memcmp(data, "BFP1", 4) &&
                data[4] <= MOBILE_PROFILE_COUNT &&
                read_u32(data + size - 4) == serial_crc(0, data, size - 4);
    fclose(file);
    const uint8_t *p = data + 5, *end = good ? data + size - 4 : p;
    for (unsigned n = 0; good && n < data[4]; ++n) {
        if (end - p < 6) {
            good = false;
            break;
        }
        uint32_t revision = read_u32(p);
        uint16_t length = read_u16(p + 4);
        p += 6;
        mobile_profile_settings settings;
        if (!revision || (size_t)(end - p) < length ||
            !mobile_profile_decode(p, length, &settings)) {
            good = false;
            break;
        }
        for (unsigned i = 0; i < n; ++i) {
            const uint8_t *previous = profiles[i]->bytes;
            if (previous[1] == p[1] && !memcmp(previous + 2, p + 2, p[1])) {
                good = false;
                break;
            }
        }
        if (!good || !(profiles[n] = malloc(sizeof(*profiles[n])))) {
            good = false;
            break;
        }
        profiles[n]->size = length;
        profiles[n]->revision = revision;
        memcpy(profiles[n]->bytes, p, length);
        p += length;
    }
    good = good && p == end;
    count = good ? data[4] : 0;
    free(data);
    if (!good) {
        clear_profiles();
    }
    return good ? 1 : -1;
}

uint8_t mobile_profiles_open(void)
{
    if (loaded) {
        return STATUS_OK;
    }
    if (!sd_mount_card()) {
        return STATUS_STORAGE;
    }
    int primary = read_catalog(CATALOG_PATH);
    if (primary == 1) {
        loaded = true;
    } else {
        int backup = read_catalog(CATALOG_BACKUP);
        loaded_from_backup = backup == 1;
        loaded = backup == 1 || (primary == 0 && backup == 0);
    }
    return loaded ? STATUS_OK : STATUS_STORAGE;
}

unsigned mobile_profiles_count(void)
{
    return count;
}

const mobile_profile *mobile_profile_get(unsigned slot)
{
    return slot && slot <= count ? profiles[slot - 1] : NULL;
}

uint8_t mobile_profile_save(unsigned slot, uint32_t expected_revision, const uint8_t *data,
                            size_t size, uint8_t *saved_slot, uint32_t *saved_revision)
{
    mobile_profile_settings settings;
    if (!mobile_profile_decode(data, size, &settings)) {
        return STATUS_INVALID;
    }
    if (!slot && expected_revision == 0 && count < MOBILE_PROFILE_COUNT) {
        slot = count + 1;
    } else if (!slot || slot > count || profiles[slot - 1]->revision != expected_revision ||
               expected_revision == UINT32_MAX) {
        return STATUS_CANCELLED;
    }
    for (unsigned n = 0; n < count; ++n) {
        const uint8_t *other = profiles[n]->bytes;
        if (n + 1 != slot && other[1] == data[1] && !memcmp(other + 2, data + 2, data[1])) {
            return STATUS_INVALID;
        }
    }
    bool appending = slot > count;
    mobile_profile *profile = appending ? malloc(sizeof(*profile)) : profiles[slot - 1];
    if (!profile) {
        return STATUS_INTERNAL;
    }
    size_t image_size = 9 + 6 + size;
    for (unsigned n = 1; n <= count; ++n) {
        if (n != slot) {
            image_size += 6 + profiles[n - 1]->size;
        }
    }
    uint8_t *image = malloc(image_size);
    if (!image) {
        if (appending) {
            free(profile);
        }
        return STATUS_INTERNAL;
    }
    memcpy(image, "BFP1", 4);
    unsigned next_count = slot > count ? slot : count;
    image[4] = (uint8_t)next_count;
    uint8_t *out = image + 5;
    for (unsigned n = 1; n <= next_count; ++n) {
        const mobile_profile *existing = profiles[n - 1];
        bool changed = n == slot;
        uint16_t length = changed ? (uint16_t)size : existing->size;
        write_u32(&out, changed ? expected_revision + 1 : existing->revision);
        write_u16(&out, length);
        memcpy(out, changed ? data : existing->bytes, length);
        out += length;
    }
    uint32_t crc = serial_crc(0, image, out - image);
    write_u32(&out, crc);
    bool saved = sd_replace_file(CATALOG_PATH, CATALOG_TEMP,
                                 loaded_from_backup ? NULL : CATALOG_BACKUP, image, out - image);
    free(image);
    if (!saved) {
        if (appending) {
            free(profile);
        }
        return STATUS_STORAGE;
    }
    loaded_from_backup = false;
    profiles[slot - 1] = profile;
    profile->size = (uint16_t)size;
    profile->revision = expected_revision + 1;
    memcpy(profile->bytes, data, size);
    count = next_count;
    *saved_slot = (uint8_t)slot;
    *saved_revision = profile->revision;
    return STATUS_OK;
}
