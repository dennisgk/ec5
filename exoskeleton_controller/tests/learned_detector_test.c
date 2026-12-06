#include "learned_detector.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static learned_detector state;
static float reference[200][4];

// Replay files deliberately contain independent fields, without C padding.
// The Python validator checks every emitted feature and model output.
static int replay(unsigned kind, const char *input, const char *output)
{
    FILE *source = fopen(input, "rb"), *target = fopen(output, "wb");
    if (!source || !target) {
        return 1;
    }
    learned_configure(&state, kind);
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
    if (argc == 4) {
        return replay((unsigned)atoi(argv[1]), argv[2], argv[3]);
    }
    assert(argc == 1);
    assert(learned_velocity(0, 30, -20) == 0);
    assert(learned_velocity(1, 30, -20) == 3);
    assert(learned_velocity(-1, 30, -20) == -2);
    assert(learned_velocity(.5f, 30, -20) == 1.5f);
    assert(learned_velocity(-.5f, 30, -20) == -1);
    assert(learned_velocity(NAN, 30, -20) == 0);
    assert(learned_velocity(1, -30, -20) == 0);
    assert(learned_velocity(-1, 30, 20) == 0);
    for (unsigned kind = 1; kind <= 3; ++kind) {
        learned_configure(&state, kind);
        for (unsigned n = 0; n < 3000; ++n) {
            for (unsigned b = 0; b < 2; ++b) {
                float value = (float)(sin(n * .23 + b) * .3 + cos(n * .51) * .05);
                assert(isfinite(learned_push(&state, b, value, 1000000 + n * 1000u + b * 100u, n)));
                if (learned_poll(&state)) {
                    assert(state.result.ready && isfinite(state.result.command));
                    float sum = state.result.probability[0] + state.result.probability[1] +
                                state.result.probability[2];
                    assert(fabsf(sum - 1) < .0001f && fabsf(state.result.command) <= 1);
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
