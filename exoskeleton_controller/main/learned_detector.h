#pragma once
#include "learned_models.h"
#include <stdbool.h>
#include <stdint.h>

#define LEARNED_RING 256
#define LEARNED_HISTORY 51

typedef struct {
    bool ready;
    float command, probability[3];
    uint64_t time_us;
    uint32_t frames, resets;
} learned_result;

// One instance, owned only by the HP processing task. No heap allocation.
typedef struct {
    unsigned kind;
    const learned_model *model;
    float samples[2][LEARNED_RING], filter_state[2][5][2];
    uint64_t times[2][LEARNED_RING], first[2], latest[2], next_frame, cutoff;
    uint32_t sequence[2], head[2], count[2];
    float history[LEARNED_HISTORY][12];
    uint32_t frame;
    float hann[LEARNED_MAX_WINDOW], twiddle_re[LEARNED_MAX_WINDOW / 2];
    float twiddle_im[LEARNED_MAX_WINDOW / 2], hann_energy;
    float real[LEARNED_MAX_WINDOW], imaginary[LEARNED_MAX_WINDOW];
    float window[LEARNED_MAX_WINDOW], features[LEARNED_FEATURES];
    float feature_ema[LEARNED_FEATURES];
    bool feature_ema_ready;
    float selected[LEARNED_SELECTED], hidden[24], second[12], posterior[3];
    float confidence[3];
    int8_t pending_direction;
    uint8_t pending_frames;
    const learned_model *blend_model;
    unsigned blend_kind;
    uint16_t blend_weight_a, blend_weight_b;
    float blend_fraction, blend_posterior[3];
    int8_t blend_pending_direction;
    uint8_t blend_pending_frames;
    learned_result result;
} learned_detector;

void learned_configure(learned_detector *state, unsigned kind);
bool learned_blend_valid(unsigned a, unsigned b, unsigned weight_a, unsigned weight_b);
bool learned_configure_blend(learned_detector *state, unsigned a, unsigned b,
                             unsigned weight_a, unsigned weight_b);
bool learned_set_confidences(learned_detector *state, float extension, float flexion);
float learned_confidence_speed(float confidence, float threshold);
float learned_angle_threshold(float degrees, float maximum_degrees, float at_zero, float at_maximum);
float learned_push(learned_detector *state, unsigned board, float millivolts, uint64_t time_us,
                   uint32_t sequence);
bool learned_poll(learned_detector *state);
// Exposed for coefficient/inference golden-vector tests; uses current features.
void learned_classify(learned_detector *state);
float learned_velocity(float normalized, int16_t flexion_tenths, int16_t extension_tenths);
