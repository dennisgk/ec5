#include "learned_detector.h"
#include <math.h>
#include <string.h>

static const unsigned low_band[5] = {20, 75, 130, 200, 300};
static const unsigned high_band[5] = {45, 110, 180, 300, 440};
static const unsigned amplitude_lag[5] = {2, 5, 12, 25, 50};
static const unsigned spectral_lag[3] = {5, 12, 25};

void learned_configure(learned_detector *s, unsigned kind)
{
    memset(s, 0, sizeof(*s));
    if (kind < 1 || kind > 3) {
        return;
    }
    s->kind = kind;
    s->model = &learned_models[kind - 1];
    s->posterior[1] = 1;
    for (unsigned i = 0; i < s->model->window; ++i) {
        s->hann[i] = (float)(0.5 - 0.5 * cos(6.283185307179586 * i / (s->model->window - 1)));
        s->hann_energy += s->hann[i] * s->hann[i];
    }
    for (unsigned i = 0; i < LEARNED_MAX_WINDOW / 2; ++i) {
        s->twiddle_re[i] = (float)cos(-6.283185307179586 * i / LEARNED_MAX_WINDOW);
        s->twiddle_im[i] = (float)sin(-6.283185307179586 * i / LEARNED_MAX_WINDOW);
    }
}

static void restart(learned_detector *s, uint64_t cutoff)
{
    unsigned kind = s->kind;
    uint32_t resets = s->result.resets + 1;
    learned_configure(s, kind);
    s->result.resets = resets;
    s->cutoff = cutoff;
}

float learned_push(learned_detector *s, unsigned b, float value, uint64_t time, uint32_t sequence)
{
    if (!s->model || b > 1) {
        return value;
    }
    if (!isfinite(value)) {
        restart(s, time);
        return NAN;
    }
    if (time < s->cutoff) {
        return NAN;
    }
    if (s->count[b] &&
        (sequence != s->sequence[b] + 1 || time <= s->latest[b] || time - s->latest[b] > 10000)) {
        restart(s, time);
    }
    if (!s->count[b]) {
        s->first[b] = time;
    }
    for (unsigned section = 0; section < 5; ++section) {
        const float *c = s->model->sos[section];
        float *z = s->filter_state[b][section];
        float filtered = c[0] * value + z[0];
        z[0] = c[1] * value - c[4] * filtered + z[1];
        z[1] = c[2] * value - c[5] * filtered;
        value = filtered;
    }
    unsigned index = s->head[b]++ % LEARNED_RING;
    s->samples[b][index] = value;
    s->times[b][index] = time;
    if (s->count[b] < LEARNED_RING) {
        ++s->count[b];
    }
    s->latest[b] = time;
    s->sequence[b] = sequence;
    if (!s->next_frame && s->count[0] && s->count[1]) {
        s->next_frame = (s->first[0] > s->first[1] ? s->first[0] : s->first[1]) + 750000;
    }
    return value;
}

static bool channel_features(learned_detector *s, unsigned b)
{
    unsigned n = s->model->window;
    unsigned available = s->count[b];
    unsigned end = s->head[b];
    while (available && s->times[b][(end - 1) % LEARNED_RING] > s->next_frame) {
        --available;
        --end;
    }
    if (available < n || s->next_frame - s->times[b][(end - 1) % LEARNED_RING] >= 10000) {
        return false;
    }
    unsigned start = end - n;
    if (s->times[b][(end - 1) % LEARNED_RING] - s->times[b][start % LEARNED_RING] > n * 1200u) {
        return false;
    }
    float mean = 0;
    for (unsigned i = 0; i < n; ++i) {
        s->window[i] = s->samples[b][(start + i) % LEARNED_RING];
        mean += s->window[i];
    }
    mean /= n;
    float sum_square = 0, sum_abs = 0, length = 0, maximum = 0, previous_delta = 0;
    unsigned crossings = 0, slope_changes = 0;
    for (unsigned i = 0; i < n; ++i) {
        float x = (s->window[i] -= mean);
        sum_square += x * x;
        sum_abs += fabsf(x);
        maximum = fmaxf(maximum, fabsf(x));
        if (i) {
            float delta = x - s->window[i - 1];
            length += fabsf(delta);
            crossings += x * s->window[i - 1] < 0 && fabsf(delta) > 0.01f;
            if (i > 1) {
                slope_changes += delta * previous_delta < 0 &&
                                 fmaxf(fabsf(delta), fabsf(previous_delta)) > 0.01f;
            }
            previous_delta = delta;
        }
    }
    float rms = sqrtf(sum_square / n + 1e-12f);
    float *td = s->features + b * 6;
    td[0] = logf(rms);
    td[1] = logf(sum_abs / n + 1e-6f);
    td[2] = logf(length / (n - 1) + 1e-6f);
    td[3] = (float)crossings / (n - 1);
    td[4] = (float)slope_changes / (n - 2);
    td[5] = maximum / fmaxf(rms, 1e-6f);
    s->history[s->frame % LEARNED_HISTORY][b] = logf(rms + 1e-6f);

    unsigned bits = n == 64 ? 6 : 7;
    for (unsigned i = 0; i < n; ++i) {
        unsigned reverse = 0;
        for (unsigned bit = 0; bit < bits; ++bit) {
            reverse = (reverse << 1) | ((i >> bit) & 1);
        }
        s->real[reverse] = s->window[i] * s->hann[i];
        s->imaginary[reverse] = 0;
    }
    for (unsigned size = 2; size <= n; size *= 2) {
        for (unsigned base = 0; base < n; base += size) {
            for (unsigned i = 0; i < size / 2; ++i) {
                unsigned w = i * LEARNED_MAX_WINDOW / size;
                unsigned a = base + i, z = a + size / 2;
                float re = s->twiddle_re[w] * s->real[z] - s->twiddle_im[w] * s->imaginary[z];
                float im = s->twiddle_re[w] * s->imaginary[z] + s->twiddle_im[w] * s->real[z];
                s->real[z] = s->real[a] - re;
                s->imaginary[z] = s->imaginary[a] - im;
                s->real[a] += re;
                s->imaginary[a] += im;
            }
        }
    }
    float total = 0;
    for (unsigned band = 0; band < 5; ++band) {
        float power = 0;
        for (unsigned k = 0; k <= n / 2; ++k) {
            unsigned frequency_n = k * 1000;
            if (frequency_n >= low_band[band] * n && frequency_n < high_band[band] * n) {
                power += s->real[k] * s->real[k] + s->imaginary[k] * s->imaginary[k];
            }
        }
        // Match the research feature: no one-sided PSD factor of two.
        power = fmaxf(power / (s->hann_energy * 1000), 1e-12f);
        total += power;
        float value = logf(power);
        s->features[13 + b * 5 + band] = value;
        s->history[s->frame % LEARNED_HISTORY][2 + b * 5 + band] = value;
    }
    for (unsigned band = 0; band < 5; ++band) {
        s->features[68 + b * 5 + band] = s->features[13 + b * 5 + band] - logf(total);
    }
    return true;
}

void learned_classify(learned_detector *s)
{
    const learned_model *m = s->model;
    float score[3] = {m->bias[0], m->bias[1], m->bias[2]};
    float magnitude = m->magnitude_bias;
    for (unsigned j = 0; j < LEARNED_SELECTED; ++j) {
        s->selected[j] = (s->features[m->features[j]] - m->mean[j]) / m->scale[j];
        magnitude += s->selected[j] * m->magnitude[j];
    }
    if (m->hidden) {
        for (unsigned h = 0; h < m->hidden; ++h) {
            float value = m->hidden_bias[h];
            for (unsigned j = 0; j < LEARNED_SELECTED; ++j) {
                value += s->selected[j] * m->hidden_weights[j * m->hidden + h];
            }
            s->hidden[h] = tanhf(value);
            for (unsigned c = 0; c < 3; ++c) {
                score[c] += s->hidden[h] * m->weights[h * 3 + c];
            }
        }
    } else if (m->trees) {
        for (unsigned tree = 0; tree < m->trees; ++tree) {
            unsigned node = m->roots[tree];
            while (m->nodes[node].feature >= 0) {
                const learned_node *v = &m->nodes[node];
                node = s->selected[(unsigned)v->feature] <= v->threshold ? v->left : v->right;
            }
            score[tree % 3] += m->learning_rate * m->nodes[node].value;
        }
    } else {
        for (unsigned c = 0; c < 3; ++c) {
            for (unsigned j = 0; j < LEARNED_SELECTED; ++j) {
                score[c] += s->selected[j] * m->weights[c * LEARNED_SELECTED + j];
            }
        }
    }
    float maximum = fmaxf(score[0], fmaxf(score[1], score[2]));
    float total = 0;
    for (unsigned c = 0; c < 3; ++c) {
        score[c] = expf(score[c] - maximum);
        total += score[c];
    }
    unsigned best = 0;
    for (unsigned c = 0; c < 3; ++c) {
        s->posterior[c] += m->smoothing * (score[c] / total - s->posterior[c]);
        s->result.probability[c] = s->posterior[c];
        if (s->posterior[c] > s->posterior[best]) {
            best = c;
        }
    }
    s->result.command = best == 1 || s->posterior[best] < m->confidence
                            ? 0
                            : (best == 2 ? 1 : -1) * fminf(1, fmaxf(0.05f, magnitude));
    s->result.ready = isfinite(s->result.command);
    if (!s->result.ready) {
        s->result.command = 0;
    }
}

bool learned_poll(learned_detector *s)
{
    if (!s->model || !s->next_frame || s->latest[0] < s->next_frame ||
        s->latest[1] < s->next_frame) {
        return false;
    }
    uint64_t oldest_latest = s->latest[0] < s->latest[1] ? s->latest[0] : s->latest[1];
    if (oldest_latest - s->next_frame > 100000 || !channel_features(s, 0) ||
        !channel_features(s, 1)) {
        restart(s, oldest_latest);
        return true;
    }
    s->features[12] = s->features[0] - s->features[6];
    for (unsigned band = 0; band < 5; ++band) {
        s->features[23 + band] = s->features[13 + band] - s->features[18 + band];
    }
    const float *current = s->history[s->frame % LEARNED_HISTORY];
    for (unsigned lag = 0; lag < 5; ++lag) {
        unsigned previous = s->frame > amplitude_lag[lag] ? s->frame - amplitude_lag[lag] : 0;
        for (unsigned b = 0; b < 2; ++b) {
            s->features[28 + lag * 2 + b] = current[b] - s->history[previous % LEARNED_HISTORY][b];
        }
    }
    for (unsigned lag = 0; lag < 3; ++lag) {
        unsigned previous = s->frame > spectral_lag[lag] ? s->frame - spectral_lag[lag] : 0;
        for (unsigned band = 0; band < 10; ++band) {
            s->features[38 + lag * 10 + band] =
                current[2 + band] - s->history[previous % LEARNED_HISTORY][2 + band];
        }
    }
    learned_classify(s);
    s->result.time_us = s->next_frame;
    s->result.frames = ++s->frame;
    s->next_frame += 20000;
    return true;
}

float learned_velocity(float normalized, int16_t flexion, int16_t extension)
{
    if (!isfinite(normalized) || flexion < 0 || flexion > 500 || extension > 0 ||
        extension < -500) {
        return 0;
    }
    normalized = fminf(1, fmaxf(-1, normalized));
    return normalized > 0 ? normalized * flexion / 10.0f : -normalized * extension / 10.0f;
}
