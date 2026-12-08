#pragma once
#include "emg.h"

#define MOBILE_PROFILE_COUNT 128
#define MOBILE_PROFILE_ACTIVE_SLOT 0xff
#define MOBILE_PROFILE_BYTES 448

typedef struct {
    uint16_t size;
    uint32_t revision;
    uint8_t bytes[MOBILE_PROFILE_BYTES];
} mobile_profile;

typedef struct {
    emg_profile_config emg;
    float maximum_angle;
    uint16_t resend_ms;
} mobile_profile_settings;

bool mobile_profile_decode(const uint8_t *data, size_t size, mobile_profile_settings *settings);
uint8_t mobile_profiles_open(void);
unsigned mobile_profiles_count(void);
const mobile_profile *mobile_profile_get(unsigned slot);
uint8_t mobile_profile_save(unsigned slot, uint32_t expected_revision, const uint8_t *data,
                            size_t size, uint8_t *saved_slot, uint32_t *saved_revision);
