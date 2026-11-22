#include "autoconfig.h"
#include "mobile_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

bool sd_mount_card(void)
{
    return true;
}

static size_t fixture(const char *path, uint8_t data[256])
{
    FILE *file = fopen(path, "r");
    assert(file);
    unsigned byte;
    size_t size = 0;
    while (fscanf(file, "%x", &byte) == 1) {
        assert(byte <= 255 && size < 256);
        data[size++] = (uint8_t)byte;
    }
    fclose(file);
    return size;
}

static void save(unsigned slot, uint32_t expected, uint8_t *data, size_t size)
{
    uint8_t saved_slot;
    uint32_t saved_revision;
    assert(mobile_profile_save(slot, expected, data, size, &saved_slot, &saved_revision) ==
           STATUS_OK);
    assert(saved_slot == 1 && saved_revision == expected + 1);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    uint8_t data[256];
    size_t size = fixture("tests/mobile_profile_vector.txt", data);
    mobile_profile_settings settings;
    assert(mobile_profile_decode(data, size, &settings));
    assert(!mobile_profile_decode(data, size - 1, &settings));
    assert(mobile_profile_decode(data, size, &settings));
    assert(settings.board == 1 && settings.hardware.ina_gain == 16);
    assert(settings.processing.notch_count == 1 &&
           settings.processing.notches[0].attenuation == -30);
    assert(settings.curve.velocity == -10 && settings.curve.maximum_velocity == -30);
    assert(settings.maximum_angle == 120 && settings.range_count == 1);
    assert(settings.resend_ms == 0);
    uint8_t resend_data[256];
    size_t resend_size = fixture("tests/mobile_profile_resend_vector.txt", resend_data);
    assert(mobile_profile_decode(resend_data, resend_size, &settings));
    assert(settings.resend_ms == 1000);
    assert(!mobile_profile_decode(resend_data, resend_size - 1, &settings));
    resend_data[resend_size - 3] = 0;
    assert(mobile_profile_decode(resend_data, resend_size, &settings) && settings.resend_ms == 0);
    resend_data[resend_size - 2] = 99;
    resend_data[resend_size - 1] = 0;
    assert(!mobile_profile_decode(resend_data, resend_size, &settings));
    if (!strcmp(argv[1], "seed")) {
        remove(EC5_PROFILE_DIRECTORY "/profiles.dat");
        remove(EC5_PROFILE_DIRECTORY "/profiles.bak");
        remove(EC5_PROFILE_DIRECTORY "/profiles.tmp");
        assert(mobile_profiles_open() == STATUS_OK && mobile_profiles_count() == 0);
        save(0, 0, data, size);
        uint8_t slot;
        uint32_t revision;
        assert(mobile_profile_save(0, 0, data, size, &slot, &revision) == STATUS_INVALID);
        assert(mobile_profile_save(1, 0, data, size, &slot, &revision) == STATUS_CANCELLED);
        resend_size = fixture("tests/mobile_profile_resend_vector.txt", resend_data);
        resend_data[2] = 'B';
        save(1, 1, resend_data, resend_size);
    } else if (!strcmp(argv[1], "corrupt")) {
        assert(mobile_profiles_open() == STATUS_OK && mobile_profiles_count() == 1);
        const mobile_profile *profile = mobile_profile_get(1);
        assert(profile && profile->revision == 2 && profile->bytes[2] == 'B');
        assert(mobile_profile_decode(profile->bytes, profile->size, &settings));
        assert(settings.resend_ms == 1000);
        FILE *file = fopen(EC5_PROFILE_DIRECTORY "/profiles.dat", "wb");
        assert(file);
        assert(fputc('X', file) == 'X');
        assert(fclose(file) == 0);
    } else if (!strcmp(argv[1], "recover")) {
        assert(mobile_profiles_open() == STATUS_OK && mobile_profiles_count() == 1);
        const mobile_profile *profile = mobile_profile_get(1);
        assert(profile && profile->revision == 1 && profile->bytes[2] == 'T');
        data[2] = 'C';
        save(1, 1, data, size);
        FILE *backup = fopen(EC5_PROFILE_DIRECTORY "/profiles.bak", "rb");
        assert(backup && fgetc(backup) == 'B');
        assert(fclose(backup) == 0);
    } else {
        assert(mobile_profiles_open() == STATUS_OK && mobile_profiles_count() == 1);
        const mobile_profile *profile = mobile_profile_get(1);
        assert(profile && profile->revision == 2 && profile->bytes[2] == 'C');
        remove(EC5_PROFILE_DIRECTORY "/profiles.dat");
        remove(EC5_PROFILE_DIRECTORY "/profiles.bak");
        puts("Mobile profile C/Rust wire fixture, save, revision checks, and backup recovery "
             "passed");
    }
    return 0;
}
