#pragma once
#include <stdint.h>

#define LEARNED_FEATURES 78
#define LEARNED_SELECTED 24
#define LEARNED_MAX_WINDOW 128
#define LEARNED_BLEND_KIND 12

typedef struct {
    unsigned hidden;
    const float *hidden_weights, *hidden_bias, *output_weights;
    float output_bias;
} learned_binary_head;

typedef struct {
    float threshold, value;
    int16_t left, right;
    int8_t feature;
} learned_node;

typedef struct {
    const char *name;
    unsigned window, hidden, hidden_second, trees;
    const float (*sos)[6];
    const uint8_t *features;
    const float *mean, *scale, *magnitude;
    float magnitude_bias, confidence, smoothing;
    float feature_smoothing;
    unsigned direction_only;
    unsigned confidence_velocity;
    const float *weights, *bias, *hidden_weights, *hidden_bias;
    const float *second_weights, *second_bias;
    const learned_node *nodes;
    const uint16_t *roots;
    float learning_rate;
    const learned_binary_head *dual_heads;
    float extension_confidence, flexion_confidence;
    unsigned onset_frames;
} learned_model;

extern const learned_model learned_models[];
extern const unsigned learned_model_count;
