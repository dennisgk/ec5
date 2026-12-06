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
    float selected[LEARNED_SELECTED], hidden[16], posterior[3];
    learned_result result;
} learned_detector;

void learned_configure(learned_detector *state, unsigned kind);
float learned_push(learned_detector *state, unsigned board, float millivolts, uint64_t time_us,
                   uint32_t sequence);
bool learned_poll(learned_detector *state);
// Exposed for coefficient/inference golden-vector tests; uses current features.
void learned_classify(learned_detector *state);
float learned_velocity(float normalized, int16_t flexion_tenths, int16_t extension_tenths);
