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
    if (kind < 1 || kind > learned_model_count) {
        return;
    }
    s->kind = kind;
    s->model = &learned_models[kind - 1];
    for (unsigned c = 0; c < 3; ++c) {
        s->confidence[c] = s->model->confidence;
    }
    if (s->model->dual_heads) {
        s->confidence[0] = s->model->extension_confidence;
        s->confidence[2] = s->model->flexion_confidence;
    }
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

bool learned_blend_valid(unsigned a, unsigned b, unsigned weight_a, unsigned weight_b)
{
    if (a < 8 || a > 11 || b < 8 || b > 11 || a == b ||
        a > learned_model_count || b > learned_model_count ||
        weight_a > 1000 || weight_b > 1000 || weight_a + weight_b == 0) {
        return false;
    }
    const learned_model *first = &learned_models[a - 1], *second = &learned_models[b - 1];
    return first->dual_heads && second->dual_heads && first->window == second->window &&
           first->feature_smoothing == second->feature_smoothing &&
           memcmp(first->sos, second->sos, 5 * 6 * sizeof(float)) == 0;
}

bool learned_configure_blend(learned_detector *s, unsigned a, unsigned b,
                             unsigned weight_a, unsigned weight_b)
{
    if (!learned_blend_valid(a, b, weight_a, weight_b)) {
        learned_configure(s, 0);
        return false;
    }
    learned_configure(s, a);
    s->blend_kind = b;
    s->blend_model = &learned_models[b - 1];
    s->blend_weight_a = (uint16_t)weight_a;
    s->blend_weight_b = (uint16_t)weight_b;
    s->blend_fraction = (float)weight_a / (weight_a + weight_b);
    return true;
}

bool learned_set_confidences(learned_detector *s, float extension, float flexion)
{
    if (!s->model || !isfinite(extension) || !isfinite(flexion) ||
        extension < 0 || extension >= 1 || flexion < 0 || flexion >= 1) {
        return false;
    }
    s->confidence[0] = extension;
    s->confidence[2] = flexion;
    return true;
}

float learned_angle_threshold(float degrees, float maximum_degrees, float at_zero, float at_maximum)
{
    if (!isfinite(degrees) || !isfinite(maximum_degrees) || maximum_degrees <= 0 ||
        !isfinite(at_zero) || !isfinite(at_maximum) || at_zero < 0 || at_zero >= 1 ||
        at_maximum < 0 || at_maximum >= 1) {
        return NAN;
    }
    float fraction = fminf(1, fmaxf(0, degrees / maximum_degrees));
    return at_zero + fraction * (at_maximum - at_zero);
}

float learned_confidence_speed(float confidence, float threshold)
{
    if (!isfinite(confidence) || !isfinite(threshold) || threshold < 0 || threshold >= 1 ||
        confidence <= threshold) {
        return 0;
    }
    if (confidence >= 1) {
        return 1;
    }
    float x = (confidence - threshold) / (1 - threshold);
    // Logistic steepness 8, normalized so the two endpoints are exactly 0 and 1.
    float logistic = 1 / (1 + expf(-8 * (x - 0.5f)));
    return fminf(1, fmaxf(0, (logistic - 0.01798620996f) / 0.96402758008f));
}

static void restart(learned_detector *s, uint64_t cutoff)
{
    unsigned kind = s->kind;
    uint32_t resets = s->result.resets + 1;
    float extension = s->confidence[0], flexion = s->confidence[2];
    if (s->blend_kind) {
        unsigned other = s->blend_kind, a = s->blend_weight_a, b = s->blend_weight_b;
        learned_configure_blend(s, kind, other, a, b);
    } else {
        learned_configure(s, kind);
    }
    learned_set_confidences(s, extension, flexion);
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

static float evaluate_dual(learned_detector *s, const learned_model *m, float posterior[3],
                           int8_t *pending_direction, uint8_t *pending_frames)
{
    for (unsigned j = 0; j < LEARNED_SELECTED; ++j) {
        s->selected[j] = (s->features[m->features[j]] - m->mean[j]) / m->scale[j];
    }
    for (unsigned head = 0; head < 2; ++head) {
        const learned_binary_head *network = &m->dual_heads[head];
        float score = network->output_bias;
        for (unsigned h = 0; h < network->hidden; ++h) {
            float value = network->hidden_bias[h];
            for (unsigned j = 0; j < LEARNED_SELECTED; ++j) {
                value += s->selected[j] * network->hidden_weights[j * network->hidden + h];
            }
            score += tanhf(value) * network->output_weights[h];
        }
        unsigned c = head == 0 ? 0 : 2;
        float probability = 1 / (1 + expf(-score));
        posterior[c] += m->smoothing * (probability - posterior[c]);
    }
    float command = learned_confidence_speed(posterior[2], s->confidence[2]) -
                    learned_confidence_speed(posterior[0], s->confidence[0]);
    if (m->onset_frames > 1) {
        int direction = command >= .05f ? 1 : command <= -.05f ? -1 : 0;
        if (!direction) {
            *pending_direction = 0;
            *pending_frames = 0;
        } else if (direction != *pending_direction) {
            *pending_direction = (int8_t)direction;
            *pending_frames = 1;
        } else if (*pending_frames < m->onset_frames) {
            ++*pending_frames;
        }
        if (!direction || *pending_frames < m->onset_frames) {
            command = 0;
        }
    }
    return command;
}

static void classify_dual(learned_detector *s)
{
    float command = 0;
    bool ready = true;
    if (!s->blend_model || s->blend_weight_a) {
        command = evaluate_dual(s, s->model, s->posterior, &s->pending_direction, &s->pending_frames);
        ready = isfinite(command) && isfinite(s->posterior[0]) && isfinite(s->posterior[2]);
    }
    s->result.probability[0] = s->posterior[0];
    s->result.probability[2] = s->posterior[2];
    if (s->blend_model && s->blend_weight_b) {
        float other = evaluate_dual(s, s->blend_model, s->blend_posterior,
                                   &s->blend_pending_direction, &s->blend_pending_frames);
        float first = s->blend_fraction, second = 1 - first;
        command = first * command + second * other;
        s->result.probability[0] = first * s->posterior[0] + second * s->blend_posterior[0];
        s->result.probability[2] = first * s->posterior[2] + second * s->blend_posterior[2];
        ready = ready && isfinite(other) && isfinite(s->blend_posterior[0]) && isfinite(s->blend_posterior[2]);
    }
    s->result.ready = ready && isfinite(command);
    s->result.command = s->result.ready ? command : 0;
    // Diagnostic neutral evidence from the actual gated command. These three
    // scores are independent/derived and deliberately do not sum to one.
    s->result.probability[1] = 1 - fabsf(s->result.command);
}

void learned_classify(learned_detector *s)
{
    const learned_model *m = s->model;
    if (m->feature_smoothing > 0) {
        for (unsigned j = 0; j < LEARNED_FEATURES; ++j) {
            if (!s->feature_ema_ready) {
                s->feature_ema[j] = s->features[j];
            } else {
                s->feature_ema[j] += m->feature_smoothing *
                                     (s->features[j] - s->feature_ema[j]);
            }
            s->features[j] = s->feature_ema[j];
        }
        s->feature_ema_ready = true;
    }
    if (m->dual_heads) {
        classify_dual(s);
        return;
    }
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
        }
        const float *activation = s->hidden;
        unsigned width = m->hidden;
        if (m->hidden_second) {
            for (unsigned h = 0; h < m->hidden_second; ++h) {
                float value = m->second_bias[h];
                for (unsigned j = 0; j < m->hidden; ++j) {
                    value += s->hidden[j] * m->second_weights[j * m->hidden_second + h];
                }
                s->second[h] = tanhf(value);
            }
            activation = s->second;
            width = m->hidden_second;
        }
        for (unsigned h = 0; h < width; ++h) {
            for (unsigned c = 0; c < 3; ++c) {
                score[c] += activation[h] * m->weights[h * 3 + c];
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
    float speed = m->direction_only ? 1 : fminf(1, fmaxf(0.05f, magnitude));
    float threshold = m->confidence_velocity ? s->confidence[best] : m->confidence;
    if (m->confidence_velocity) {
        speed = learned_confidence_speed(s->posterior[best], threshold);
    }
    s->result.command = best == 1 || s->posterior[best] < threshold
                            ? 0
                            : (best == 2 ? 1 : -1) * speed;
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
