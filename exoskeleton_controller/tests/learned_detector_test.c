#include "learned_detector.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static learned_detector state;
static float reference[200][4];

static void test_weighted_blend(void)
{
    static learned_detector a, b, blend;
    static const unsigned cases[][4] = {
        {10, 9, 250, 750}, {8, 11, 1000, 0}, {8, 11, 0, 1000},
        {8, 9, 500, 500}, {10, 11, 1, 3}};
    assert(!learned_blend_valid(3, 10, 500, 500));
    assert(!learned_blend_valid(8, 8, 500, 500));
    assert(!learned_blend_valid(8, 9, 0, 0));
    assert(!learned_blend_valid(8, 9, 1001, 1));
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        const unsigned *c = cases[i];
        learned_configure(&a, c[0]);
        learned_configure(&b, c[1]);
        assert(learned_configure_blend(&blend, c[0], c[1], c[2], c[3]));
        float fraction = (float)c[2] / (c[2] + c[3]);
        for (unsigned n = 0; n < 3000; ++n) {
            if (n == 1500) {
                assert(learned_set_confidences(&a, .45f, .55f));
                assert(learned_set_confidences(&b, .45f, .55f));
                assert(learned_set_confidences(&blend, .45f, .55f));
            }
            for (unsigned board = 0; board < 2; ++board) {
                float value = (float)(sin(n * .23 + board) * .3 + cos(n * .51) * .05);
                uint64_t time = 1000000 + n * 1000u + board * 100u;
                learned_push(&a, board, value, time, n);
                learned_push(&b, board, value, time, n);
                learned_push(&blend, board, value, time, n);
            }
            bool ready = learned_poll(&a);
            assert(learned_poll(&b) == ready);
            assert(learned_poll(&blend) == ready);
            if (ready) {
                float expected = fraction * a.result.command + (1 - fraction) * b.result.command;
                assert(blend.result.ready && fabsf(blend.result.command - expected) < .000001f);
                for (unsigned head = 0; head < 3; head += 2) {
                    expected = fraction * a.result.probability[head] +
                               (1 - fraction) * b.result.probability[head];
                    assert(fabsf(blend.result.probability[head] - expected) < .000001f);
                }
                assert(fabsf(blend.result.probability[1] + fabsf(blend.result.command) - 1) < .000001f);
            }
        }
        assert(blend.result.frames > 100 && !blend.result.resets);
        learned_push(&blend, 0, NAN, 5000000, 3001);
        assert(blend.kind == c[0] && blend.blend_kind == c[1]);
        assert(blend.blend_weight_a == c[2] && blend.blend_weight_b == c[3]);
        assert(!blend.result.ready && !blend.pending_frames && !blend.blend_pending_frames);
        assert(blend.confidence[0] == .45f && blend.confidence[2] == .55f);
    }
    assert(!learned_configure_blend(&blend, 8, 9, 0, 0) && !blend.model);
    puts("Weighted dual blend matches independent models, endpoints, thresholds and gap reset");
}

static void test_dual_heads_and_onset(void)
{
    static const float zeros[LEARNED_SELECTED * 16] = {0};
    for (unsigned kind = 8; kind <= 9; ++kind) {
        learned_configure(&state, kind);
        learned_model model = *state.model;
        learned_binary_head heads[2] = {
            {16, zeros, zeros, zeros, -2.197224577f},
            {16, zeros, zeros, zeros, 2.197224577f}};
        model.dual_heads = heads;
        model.smoothing = 1;
        model.feature_smoothing = 0;
        state.model = &model;
        float expected = learned_confidence_speed(.9f, .4f);
        for (unsigned frame = 0; frame < 3; ++frame) {
            learned_classify(&state);
            assert(state.result.ready);
            assert(fabsf(state.result.probability[0] - .1f) < .000001f);
            assert(fabsf(state.result.probability[2] - .9f) < .000001f);
            assert(fabsf(state.result.command - (kind == 9 && frame < 2 ? 0 : expected)) < .000001f);
        }
        heads[1].output_bias = -2.197224577f;
        learned_classify(&state);
        assert(state.result.command == 0 && state.pending_frames == 0);
        heads[0].output_bias = 2.197224577f;
        for (unsigned frame = 0; frame < 3; ++frame) {
            learned_classify(&state);
            assert(state.result.command <= 0);
            if (kind == 9 && frame < 2) {
                assert(state.result.command == 0);
            }
        }
        assert(state.result.command < 0);
        assert(learned_set_confidences(&state, .95f, .4f));
        learned_classify(&state);
        assert(state.result.command == 0);
        learned_push(&state, 0, NAN, 1000000, 1);
        assert(!state.result.ready && state.pending_frames == 0);
    }
    learned_configure(&state, 8);
    assert(learned_models[7].dual_heads == learned_models[8].dual_heads);
}

static void test_angle_confidence(void)
{
    assert(learned_angle_threshold(-10, 120, .4f, .7f) == .4f);
    assert(fabsf(learned_angle_threshold(60, 120, .4f, .7f) - .55f) < .000001f);
    assert(fabsf(learned_angle_threshold(110, 120, .4f, .7f) - .675f) < .000001f);
    assert(fabsf(learned_angle_threshold(110, 120, .7f, .4f) - .425f) < .000001f);
    assert(learned_angle_threshold(130, 120, .4f, .7f) == .7f);
    assert(isnan(learned_angle_threshold(60, 0, .4f, .7f)));
    assert(isnan(learned_angle_threshold(NAN, 120, .4f, .7f)));
    assert(isnan(learned_angle_threshold(60, 120, .4f, 1)));
    float low_flexion = learned_confidence_speed(.65f, learned_angle_threshold(0, 120, .4f, .7f));
    float high_flexion = learned_confidence_speed(.65f, learned_angle_threshold(120, 120, .4f, .7f));
    float low_extension = learned_confidence_speed(.65f, learned_angle_threshold(0, 120, .7f, .4f));
    float high_extension = learned_confidence_speed(.65f, learned_angle_threshold(120, 120, .7f, .4f));
    assert(low_flexion > 0 && high_flexion == 0);
    assert(low_extension == 0 && high_extension > 0);
}

static void test_confidence_velocity(void)
{
    static const float weights[LEARNED_SELECTED * 3] = {0};
    static const float confidence[] = {.49f, .5f, .625f, .75f, .875f};
    static const float expected[] = {0, 0, .1049935854f, .5f, .8950064146f};
    assert(learned_confidence_speed(1, .5f) == 1);
    assert(learned_confidence_speed(.8f, 1) == 0);
    assert(learned_confidence_speed(NAN, .5f) == 0);
    for (unsigned direction = 0; direction < 3; direction += 2) {
        for (unsigned i = 0; i < 5; ++i) {
            learned_configure(&state, 6);
            learned_model model = *state.model;
            float scores[3];
            for (unsigned c = 0; c < 3; ++c) {
                scores[c] = logf(c == direction ? confidence[i] : (1 - confidence[i]) / 2);
            }
            model.trees = model.hidden = 0;
            model.weights = weights;
            model.bias = scores;
            model.smoothing = 1;
            state.model = &model;
            learned_classify(&state);
            float sign = direction == 2 ? 1.0f : -1.0f;
            assert(fabsf(state.result.command - sign * expected[i]) < .000001f);
            assert(learned_set_confidences(&state, .8f, .6f));
            learned_classify(&state);
            float threshold = direction == 0 ? .8f : .6f;
            assert(fabsf(state.result.command - sign * learned_confidence_speed(confidence[i], threshold)) < .000001f);
            learned_push(&state, 0, NAN, 1000000, 1);
            assert(state.confidence[0] == .8f && state.confidence[2] == .6f);
        }
    }
    learned_configure(&state, 6);
    learned_model model = *state.model;
    static const float neutral[3] = {-8, 8, -8};
    model.trees = model.hidden = 0;
    model.weights = weights;
    model.bias = neutral;
    model.smoothing = 1;
    state.model = &model;
    learned_classify(&state);
    assert(state.result.command == 0);
    assert(!learned_set_confidences(&state, 1, .5f));
    assert(!learned_set_confidences(&state, .5f, NAN));
    learned_classify(&state);
    assert(state.result.ready && state.result.command == 0);
}

static void test_second_hidden_layer(void)
{
    static const float zeros[48] = {0};
    static const float first_bias[2] = {.25f, -.5f};
    static const float second_weights[4] = {.4f, -.3f, .8f, .6f};
    static const float second_bias[2] = {.1f, -.2f};
    static const float output_weights[6] = {.4f, -.7f, .5f, -.2f, .8f, .1f};
    static const float output_bias[3] = {.1f, -.2f, .3f};
    // Independent NumPy float64 result, including the initial neutral prior.
    static const float expected[3] = {.1101112892f, .7761206210f, .1137680898f};
    learned_configure(&state, 2);
    learned_model model = learned_models[1];
    model.hidden = model.hidden_second = 2;
    model.hidden_weights = zeros;
    model.hidden_bias = first_bias;
    model.second_weights = second_weights;
    model.second_bias = second_bias;
    model.weights = output_weights;
    model.bias = output_bias;
    state.model = &model;
    for (unsigned i = 0; i < LEARNED_SELECTED; ++i) {
        state.features[model.features[i]] = model.mean[i];
    }
    learned_classify(&state);
    for (unsigned c = 0; c < 3; ++c) {
        assert(fabsf(state.result.probability[c] - expected[c]) < .000001f);
    }
    assert(state.result.ready && state.result.command == 0);
}

// Replay files deliberately contain independent fields, without C padding.
// The Python validator checks every emitted feature and model output.
static int replay(unsigned kind, const char *input, const char *output, float extension, float flexion)
{
    FILE *source = fopen(input, "rb"), *target = fopen(output, "wb");
    if (!source || !target) {
        return 1;
    }
    learned_configure(&state, kind);
    if (isfinite(extension) && isfinite(flexion)) {
        assert(learned_set_confidences(&state, extension, flexion));
    }
    uint64_t time;
    while (fread(&time, sizeof(time), 1, source) == 1) {
        uint32_t sequence, board;
        float value;
        assert(fread(&sequence, sizeof(sequence), 1, source) == 1);
        assert(fread(&board, sizeof(board), 1, source) == 1);
        assert(fread(&value, sizeof(value), 1, source) == 1);
        learned_push(&state, board, value, time, sequence);
        if (learned_poll(&state) && state.result.ready) {
            assert(fwrite(&state.result.time_us, sizeof(uint64_t), 1, target) == 1);
            assert(fwrite(state.features, sizeof(float), LEARNED_FEATURES, target) ==
                   LEARNED_FEATURES);
            assert(fwrite(state.result.probability, sizeof(float), 3, target) == 3);
            assert(fwrite(&state.result.command, sizeof(float), 1, target) == 1);
        }
    }
    assert(!ferror(source) && !state.result.resets);
    fclose(source);
    assert(fclose(target) == 0);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc == 4 || argc == 6) {
        return replay((unsigned)atoi(argv[1]), argv[2], argv[3],
                      argc == 6 ? (float)atof(argv[4]) : NAN,
                      argc == 6 ? (float)atof(argv[5]) : NAN);
    }
    assert(argc == 1);
    test_second_hidden_layer();
    test_confidence_velocity();
    test_angle_confidence();
    test_dual_heads_and_onset();
    test_weighted_blend();
    assert(learned_velocity(0, 30, -20) == 0);
    assert(learned_velocity(1, 30, -20) == 3);
    assert(learned_velocity(-1, 30, -20) == -2);
    assert(learned_velocity(.5f, 30, -20) == 1.5f);
    assert(learned_velocity(-.5f, 30, -20) == -1);
    assert(learned_velocity(NAN, 30, -20) == 0);
    assert(learned_velocity(1, -30, -20) == 0);
    assert(learned_velocity(-1, 30, 20) == 0);
    for (unsigned kind = 1; kind <= learned_model_count; ++kind) {
        learned_configure(&state, kind);
        for (unsigned n = 0; n < 3000; ++n) {
            for (unsigned b = 0; b < 2; ++b) {
                float value = (float)(sin(n * .23 + b) * .3 + cos(n * .51) * .05);
                assert(isfinite(learned_push(&state, b, value, 1000000 + n * 1000u + b * 100u, n)));
                if (learned_poll(&state)) {
                    assert(state.result.ready && isfinite(state.result.command));
                    float sum = state.result.probability[0] + state.result.probability[1] +
                                state.result.probability[2];
                    assert(fabsf(state.result.command) <= 1);
                    if (!state.model->dual_heads) {
                        assert(fabsf(sum - 1) < .0001f);
                    } else {
                        assert(fabsf(state.result.probability[1] + fabsf(state.result.command) - 1) < .000001f);
                    }
                    if (state.model->direction_only && !state.model->confidence_velocity) {
                        assert(state.result.command == -1 || state.result.command == 0 ||
                               state.result.command == 1);
                        assert(state.feature_ema_ready);
                    }
                    if (state.model->confidence_velocity) {
                        unsigned best = state.result.probability[0] > state.result.probability[2] ? 0 : 2;
                        float speed = learned_confidence_speed(state.result.probability[best], state.confidence[best]);
                        if (state.result.probability[1] >= state.result.probability[best]) {
                            speed = 0;
                        }
                        assert(fabsf(state.result.command - (best == 2 ? speed : -speed)) < .000001f);
                        assert(state.feature_ema_ready);
                    }
                    unsigned frame = state.result.frames - 1;
                    assert(frame < 200);
                    memcpy(reference[frame], state.result.probability, 3 * sizeof(float));
                    reference[frame][3] = state.result.command;
                }
            }
        }
        assert(state.result.ready && state.result.frames > 100 && !state.result.resets);
        learned_push(&state, 0, .1f, 4000000, 3001); // Missing conversion.
        assert(!state.result.ready && state.result.command == 0 && state.result.resets == 1);
        assert(!state.feature_ema_ready);
        learned_push(&state, 1, NAN, 4000100, 3000);
        assert(!state.result.ready && state.result.resets == 2);
        learned_configure(&state, 0);
        assert(!state.model && !state.result.ready && !learned_poll(&state));
        // The HP task drains each channel in separate batches. A channel may
        // therefore be ahead of the decision timestamp: never use its future
        // samples. This must match the per-sample reference exactly.
        learned_configure(&state, kind);
        for (unsigned base = 0; base < 3000; base += 16) {
            for (unsigned b = 0; b < 2; ++b) {
                for (unsigned n = base; n < base + 16 && n < 3000; ++n) {
                    float value = (float)(sin(n * .23 + b) * .3 + cos(n * .51) * .05);
                    learned_push(&state, b, value, 1000000 + n * 1000u + b * 100u, n);
                }
            }
            if (learned_poll(&state)) {
                unsigned frame = state.result.frames - 1;
                assert(frame < 200 && state.result.ready && !state.result.resets);
                assert(!memcmp(reference[frame], state.result.probability, 3 * sizeof(float)));
                assert(reference[frame][3] == state.result.command);
            }
        }
        assert(state.result.frames > 100);
    }
    printf("Learned detectors: caps, causal frames, finite outputs, gaps, reset, disable passed. "
           "State %zu bytes.\n",
           sizeof(state));
    return 0;
}
