#include "autoconfig.h"
#include "mobile_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

bool sd_mount_card(void)
{
    return true;
}

static size_t fixture(const char *path, uint8_t data[MOBILE_PROFILE_BYTES])
{
    FILE *file = fopen(path, "r");
    assert(file);
    unsigned byte;
    size_t size = 0;
    while (fscanf(file, "%x", &byte) == 1) {
        assert(byte <= 255 && size < MOBILE_PROFILE_BYTES);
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

static void test_combined_velocity(void)
{
    emg_profile_decision a = {true, 2, 120}, b = {true, -2.1f, 110};
    emg_profile_decision c = emg_profile_combine(a, b, 5);
    assert(c.valid && c.velocity == 0 && c.published_us == 110);
    b.velocity = -2;
    assert(emg_profile_combine(a, b, 5).velocity == 0);
    a.velocity = 2.4f;
    b.velocity = -1.9f;
    assert(emg_profile_combine(a, b, 5).velocity == 0);
    assert(emg_profile_combine(b, a, 5).velocity == 0);
    b.velocity = -1;
    assert(fabsf(emg_profile_combine(a, b, 5).velocity - 1.4f) < 0.0001f);
    b.velocity = -4;
    assert(fabsf(emg_profile_combine(a, b, 5).velocity + 1.6f) < 0.0001f);
    b.valid = false;
    assert(!emg_profile_combine(a, b, 5).valid);
    assert(!emg_profile_combine(b, a, 5).valid);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "capacity") || !strcmp(argv[1], "capacity_verify")) {
        if (!strcmp(argv[1], "capacity")) {
            remove(EC5_PROFILE_DIRECTORY "/profiles.dat");
            remove(EC5_PROFILE_DIRECTORY "/profiles.bak");
        }
        assert(mobile_profiles_open() == STATUS_OK);
        uint8_t bytes[MOBILE_PROFILE_BYTES];
        size_t length = fixture("tests/mobile_profile_blend_vector.txt", bytes);
        if (!strcmp(argv[1], "capacity")) {
            for (unsigned n = 1; n <= MOBILE_PROFILE_COUNT; ++n) {
                char name[6];
                assert(snprintf(name, sizeof(name), "P%04u", n) == 5);
                memcpy(bytes + 2, name, 5);
                uint8_t slot;
                uint32_t revision;
                assert(mobile_profile_save(0, 0, bytes, length, &slot, &revision) == STATUS_OK);
                assert(slot == n && revision == 1);
            }
            uint8_t slot;
            uint32_t revision;
            assert(mobile_profile_save(0, 0, bytes, length, &slot, &revision) == STATUS_CANCELLED);
        }
        assert(MOBILE_PROFILE_COUNT == 128 && MOBILE_PROFILE_ACTIVE_SLOT > MOBILE_PROFILE_COUNT);
        assert(mobile_profiles_count() == 128);
        for (unsigned n = 1; n <= 128; ++n) {
            const mobile_profile *p = mobile_profile_get(n);
            mobile_profile_settings settings;
            char name[6];
            assert(snprintf(name, sizeof(name), "P%04u", n) == 5);
            assert(p && p->revision == 1 && !memcmp(p->bytes + 2, name, 5));
            assert(mobile_profile_decode(p->bytes, p->size, &settings));
            assert(settings.emg.detector_type == 12 && settings.emg.blend_weight_b == 750);
        }
        assert(!mobile_profile_get(MOBILE_PROFILE_ACTIVE_SLOT));
        puts("128 profile save/reload and distinct active-profile slot passed");
        return 0;
    }
    test_combined_velocity();
    uint8_t blend[MOBILE_PROFILE_BYTES];
    size_t blend_size = fixture("tests/mobile_profile_blend_vector.txt", blend);
    mobile_profile_settings blend_settings;
    assert(mobile_profile_decode(blend, blend_size, &blend_settings));
    assert(blend_settings.emg.detector_type == 12 && blend_settings.emg.blend_a == 10 &&
           blend_settings.emg.blend_b == 9 && blend_settings.emg.blend_weight_a == 250 &&
           blend_settings.emg.blend_weight_b == 750);
    assert(!mobile_profile_decode(blend, blend_size - 1, &blend_settings));
    blend[blend_size - 5] = 10;
    assert(!mobile_profile_decode(blend, blend_size, &blend_settings));
    blend[blend_size - 5] = 3;
    assert(!mobile_profile_decode(blend, blend_size, &blend_settings));
    blend[blend_size - 5] = 9;
    memset(blend + blend_size - 4, 0, 4);
    assert(!mobile_profile_decode(blend, blend_size, &blend_settings));
    uint8_t learned[MOBILE_PROFILE_BYTES];
    size_t learned_size = fixture("tests/mobile_profile_learned_vector.txt", learned);
    for (unsigned kind = 1; kind <= 7; ++kind) {
        learned[0] = (uint8_t)(3 + kind);
        mobile_profile_settings decoded;
        assert(mobile_profile_decode(learned, learned_size, &decoded));
        assert(decoded.emg.detector_type == kind && decoded.emg.board_mask == 3);
        assert(decoded.emg.flexion_maximum == 30 && decoded.emg.extension_minimum == -20);
        assert(decoded.emg.flexion_confidence == 500 && decoded.emg.extension_confidence == 500);
        assert(!decoded.emg.angle_confidence.enabled);
        assert(decoded.maximum_angle == 120 && decoded.resend_ms == 1000);
        for (unsigned b = 0; b < 2; ++b) {
            assert(decoded.emg.boards[b].hardware.ina_gain == (kind >= 6 ? 4 : 16));
            assert(decoded.emg.boards[b].hardware.adc_gain == (kind >= 6 ? 4 : 1));
            assert(decoded.emg.boards[b].hardware.high_pass == (kind == 5 ? 709 : 200));
            assert(decoded.emg.boards[b].hardware.low_pass == (kind == 5 ? 1520 : 4500));
        }
        assert(!mobile_profile_decode(learned, learned_size - 1, &decoded));
        learned[11] = 20;
        learned[12] = 0; // Positive extension cap must be rejected, not flipped.
        assert(!mobile_profile_decode(learned, learned_size, &decoded));
        learned[11] = 0xec;
        learned[12] = 0xff;
    }
    uint8_t confidence[MOBILE_PROFILE_BYTES];
    size_t confidence_size = fixture("tests/mobile_profile_confidence_vector.txt", confidence);
    mobile_profile_settings confidence_settings;
    for (unsigned version = 11; version <= 12; ++version) {
        confidence[0] = (uint8_t)version;
        assert(mobile_profile_decode(confidence, confidence_size, &confidence_settings));
        assert(confidence_settings.emg.detector_type == version - 5);
        assert(confidence_settings.emg.flexion_confidence == 700);
        assert(confidence_settings.emg.extension_confidence == 650);
        assert(confidence_settings.emg.boards[0].hardware.ina_gain == 4);
        assert(!mobile_profile_decode(confidence, confidence_size - 1, &confidence_settings));
    }
    confidence[confidence_size - 2] = 0xe8;
    confidence[confidence_size - 1] = 0x03;
    assert(!mobile_profile_decode(confidence, confidence_size, &confidence_settings));
    uint8_t angle_confidence[MOBILE_PROFILE_BYTES];
    size_t angle_size = fixture("tests/mobile_profile_angle_confidence_vector.txt", angle_confidence);
    for (unsigned version = 13; version <= 18; ++version) {
        angle_confidence[0] = (uint8_t)version;
        assert(mobile_profile_decode(angle_confidence, angle_size, &confidence_settings));
        const emg_angle_confidence *a = &confidence_settings.emg.angle_confidence;
        assert(confidence_settings.emg.detector_type == version - 7);
        assert(a->enabled && a->maximum_angle == 120);
        assert(a->flexion_zero == 400 && a->flexion_maximum == 700);
        assert(a->extension_zero == 700 && a->extension_maximum == 400);
        assert(!mobile_profile_decode(angle_confidence, angle_size - 1, &confidence_settings));
    }
    angle_confidence[24] = 2;
    assert(!mobile_profile_decode(angle_confidence, angle_size, &confidence_settings));
    angle_confidence[24] = 1;
    angle_confidence[angle_size - 2] = 0xe8;
    angle_confidence[angle_size - 1] = 0x03;
    assert(!mobile_profile_decode(angle_confidence, angle_size, &confidence_settings));
    uint8_t data[MOBILE_PROFILE_BYTES];
    size_t size = fixture("tests/mobile_profile_vector.txt", data);
    mobile_profile_settings settings;
    assert(mobile_profile_decode(data, size, &settings));
    assert(!mobile_profile_decode(data, size - 1, &settings));
    assert(mobile_profile_decode(data, size, &settings));
    emg_profile_board *board = &settings.emg.boards[1];
    assert(settings.emg.board_mask == 2 && board->hardware.ina_gain == 16);
    assert(board->processing.notch_count == 1 && board->processing.notches[0].attenuation == -30);
    assert(board->curve.velocity == -10 && board->curve.maximum_velocity == -30);
    assert(settings.maximum_angle == 120 && board->range_count == 1);
    assert(settings.resend_ms == 0);
    uint8_t resend_data[MOBILE_PROFILE_BYTES];
    size_t resend_size = fixture("tests/mobile_profile_resend_vector.txt", resend_data);
    assert(mobile_profile_decode(resend_data, resend_size, &settings));
    assert(settings.resend_ms == 1000);
    assert(!mobile_profile_decode(resend_data, resend_size - 1, &settings));
    resend_data[resend_size - 3] = 0;
    assert(mobile_profile_decode(resend_data, resend_size, &settings) && settings.resend_ms == 0);
    resend_data[resend_size - 2] = 99;
    resend_data[resend_size - 1] = 0;
    assert(!mobile_profile_decode(resend_data, resend_size, &settings));
    uint8_t dual[MOBILE_PROFILE_BYTES];
    size_t dual_size = fixture("tests/mobile_profile_double_vector.txt", dual);
    assert(mobile_profile_decode(dual, dual_size, &settings));
    assert(!mobile_profile_decode(dual, dual_size - 1, &settings));
    assert(mobile_profile_decode(dual, dual_size, &settings));
    assert(settings.emg.board_mask == 3 && settings.emg.absolute_velocity_minimum == 5);
    assert(settings.emg.boards[0].hardware.adc_gain == 2 && board->hardware.adc_gain == 1);
    assert(settings.emg.boards[0].ranges[0].low == 100 && board->ranges[0].low == 50);
    assert(settings.emg.boards[0].processing.hop == 128 && board->processing.hop == 128);
    assert(settings.emg.boards[0].curve.velocity == 20 && board->curve.velocity == -10);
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
        dual[2] = 'B';
        save(1, 1, dual, dual_size);
    } else if (!strcmp(argv[1], "corrupt")) {
        assert(mobile_profiles_open() == STATUS_OK && mobile_profiles_count() == 1);
        const mobile_profile *profile = mobile_profile_get(1);
        assert(profile && profile->revision == 2 && profile->bytes[2] == 'B');
        assert(mobile_profile_decode(profile->bytes, profile->size, &settings));
        assert(settings.resend_ms == 1000 && settings.emg.board_mask == 3);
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
