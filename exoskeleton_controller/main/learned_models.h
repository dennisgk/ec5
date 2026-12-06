#pragma once
#include <stdint.h>

#define LEARNED_FEATURES 78
#define LEARNED_SELECTED 24
#define LEARNED_MAX_WINDOW 128

typedef struct {
    float threshold, value;
    int16_t left, right;
    int8_t feature;
} learned_node;

typedef struct {
    const char *name;
    unsigned window, hidden, trees;
    const float (*sos)[6];
    const uint8_t *features;
    const float *mean, *scale, *magnitude;
    float magnitude_bias, confidence, smoothing;
    const float *weights, *bias, *hidden_weights, *hidden_bias;
    const learned_node *nodes;
    const uint16_t *roots;
    float learning_rate;
} learned_model;

extern const learned_model learned_models[3];
