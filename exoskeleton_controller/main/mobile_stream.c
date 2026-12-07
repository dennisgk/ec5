#include "mobile_stream.h"
#include "controller.h"
#include "emg.h"
#include "emg_signal.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "telemetry.h"
#include <stdatomic.h>
#include <string.h>

#define POINTS 16
#define BATCH_BYTES (17 + 4 * FFT_BINS)
#define HEADER_BYTES 10
#define ENCODER_STREAM 10
#define COMBINED_STREAM 11
#define STREAMS 12
#define CONFIDENCE_STREAM 12
#define CONFIDENCE_MASK 64

typedef struct {
    uint32_t time_ms;
    float value, secondary;
    uint8_t flags;
} point;

typedef struct {
    point values[POINTS];
    unsigned read, count;
    uint64_t last_us;
} time_series;

// All accesses are short and bounded. Only the BLE task fragments and sends.
static portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;
static time_series series[STREAMS];
static struct {
    struct { uint32_t time_ms; float probability[3]; } points[POINTS];
    unsigned read, count;
    uint64_t last_us;
} confidences;
static struct {
    float power[FFT_BINS];
    uint8_t excluded[17];
    bool ready;
    uint64_t time_us;
} spectra[2];
static uint32_t point_interval = 4000, spectrum_interval;
static uint32_t confidence_interval = 40000;
static float raw_scale[2];
static uint8_t mask, board_mask;
static atomic_uint subscribed;
static atomic_bool recording;
static uint16_t epoch;
static struct {
    uint8_t bytes[BATCH_BYTES];
    uint16_t epoch, id, offset, size;
    uint8_t kind;
} pending;

void mobile_stream_configure(uint8_t next_mask, unsigned selected_mask, unsigned mtu)
{
    device_configuration config;
    if (next_mask) {
        emg_configuration(&config);
    }
    portENTER_CRITICAL(&guard);
    if (++epoch == 0) {
        ++epoch;
    }
    mask = next_mask;
    atomic_store(&recording, false);
    board_mask = selected_mask;
    memset(spectra, 0, sizeof(spectra));
    if (mask) {
        for (unsigned b = 0; b < 2; ++b) {
            raw_scale[b] = emg_mv_per_code(config.boards[b].adc_gain);
            memcpy(spectra[b].excluded, config.curves[b].excluded, sizeof(spectra[b].excluded));
        }
    }
    point_interval = mtu >= 100 ? 4000 : mtu >= 50 ? 10000 : 40000;
    confidence_interval = mtu >= 50 ? 40000 : 100000;
    spectrum_interval = mtu >= 100 ? 0 : mtu >= 50 ? 250000 : 1000000;
    memset(series, 0, sizeof(series));
    memset(&confidences, 0, sizeof(confidences));
    if (board_mask == 3) {
        point_interval *= 2;
        spectrum_interval = mtu >= 100 ? 200000 : 2 * spectrum_interval;
    }
    atomic_store(&subscribed, mask);
    portEXIT_CRITICAL(&guard);
}

void mobile_stream_recording(bool enabled, unsigned mtu)
{
    mobile_stream_configure(enabled ? 1 : 0, enabled ? 3 : 0, mtu);
    portENTER_CRITICAL(&guard);
    atomic_store(&recording, enabled);
    portEXIT_CRITICAL(&guard);
}

bool mobile_stream_is_recording(void)
{
    return atomic_load(&recording);
}

uint16_t mobile_stream_epoch(void)
{
    portENTER_CRITICAL(&guard);
    uint16_t value = epoch;
    portEXIT_CRITICAL(&guard);
    return value;
}

uint8_t mobile_stream_mask(void)
{
    return atomic_load(&subscribed);
}

static void push_point(unsigned stream, uint64_t time, uint32_t interval, float value, float other,
                       uint8_t flags)
{
    time_series *s = &series[stream];
    if (s->last_us && time >= s->last_us && time - s->last_us < interval) {
        return;
    }
    s->last_us = time;
    if (s->count == POINTS) {
        s->read = (s->read + 1) % POINTS;
        --s->count;
    }
    s->values[(s->read + s->count++) % POINTS] = (point){time / 1000, value, other, flags};
}

void mobile_stream_record(unsigned stream, const void *record, uint32_t revision)
{
    unsigned kind = stream / 2;
    unsigned board = stream % 2;
    if (!(atomic_load(&subscribed) & (1u << kind))) {
        return;
    }
    portENTER_CRITICAL(&guard);
    if (!(board_mask & (1u << board)) || !(mask & (1u << kind)) || revision != telemetry_epoch()) {
        portEXIT_CRITICAL(&guard);
        return;
    }
    switch (kind) {
    case 0: {
        const emg_sample *r = record;
        push_point(stream, r->time_us, point_interval, r->raw * raw_scale[board], 0, 0);
        break;
    }
    case 1: {
        const filtered_sample *r = record;
        push_point(stream, r->time_us, point_interval, r->millivolts, 0, 0);
        break;
    }
    case 2: {
        const integration_record *r = record;
        push_point(stream, r->time_us, point_interval, r->integral, 0, 0);
        break;
    }
    case 3: {
        const spectrum_record *r = record;
        uint64_t last = spectra[board].time_us;
        if (!last || r->time_us < last || r->time_us - last >= spectrum_interval) {
            spectra[board].time_us = r->time_us;
            memcpy(spectra[board].power, r->power, sizeof(spectra[board].power));
            spectra[board].ready = true;
        }
        break;
    }
    case 4: {
        const emg_detection_record *r = record;
        push_point(stream, r->time_us, 0, r->peak, r->velocity, r->flags & 1);
        break;
    }
    }
    portEXIT_CRITICAL(&guard);
}

void mobile_stream_confidences(uint64_t time_us, const float probability[3], uint32_t revision)
{
    if (!(atomic_load(&subscribed) & CONFIDENCE_MASK)) {
        return;
    }
    portENTER_CRITICAL(&guard);
    if ((mask & CONFIDENCE_MASK) && revision == telemetry_epoch() &&
        (!confidences.last_us || time_us < confidences.last_us ||
         time_us - confidences.last_us >= confidence_interval)) {
        if (time_us < confidences.last_us || time_us - confidences.last_us > 65535000) {
            confidences.read = confidences.count = 0;
        }
        if (confidences.count == POINTS) {
            confidences.read = (confidences.read + 1) % POINTS;
            --confidences.count;
        }
        unsigned index = (confidences.read + confidences.count++) % POINTS;
        confidences.points[index].time_ms = time_us / 1000;
        memcpy(confidences.points[index].probability, probability, 3 * sizeof(float));
        confidences.last_us = time_us;
    }
    portEXIT_CRITICAL(&guard);
}

void mobile_stream_poll(void)
{
    unsigned wanted = mobile_stream_mask();
    uint64_t now = (uint64_t)esp_timer_get_time();
    if ((wanted & 16) && board_mask == 3 && now - series[COMBINED_STREAM].last_us >= 50000) {
        emg_profile_decision combined = emg_profile_latest();
        portENTER_CRITICAL(&guard);
        push_point(COMBINED_STREAM, now, 50000, combined.valid ? combined.velocity : 0, 0, 0);
        portEXIT_CRITICAL(&guard);
    }
    if (!(wanted & 32)) {
        return;
    }
    motor_feedback f = controller_feedback();
    if (f.valid && f.time_us <= now && now - f.time_us < 100000) {
        portENTER_CRITICAL(&guard);
        if (f.time_us != series[ENCODER_STREAM].last_us) {
            push_point(ENCODER_STREAM, f.time_us, 20000, f.position_rad, 0, 0);
        }
        portEXIT_CRITICAL(&guard);
    }
}

static bool prepare_batch(void)
{
    static unsigned next_stream;
    bool ready = false;
    portENTER_CRITICAL(&guard);
    for (unsigned n = 0; n < STREAMS + 1 && !ready; ++n) {
        unsigned stream = (next_stream + n) % (STREAMS + 1);
        unsigned board = stream % 2;
        unsigned kind = stream < ENCODER_STREAM ? stream / 2 : stream - ENCODER_STREAM + 5;
        time_series *s = stream == CONFIDENCE_STREAM ? NULL : &series[stream];
        if (kind == 7 ? !confidences.count : kind == 3 ? !spectra[board].ready : !s->count) {
            continue;
        }
        uint8_t *out = pending.bytes;
        if (kind == 7) {
            *out++ = confidences.count;
            uint32_t base = confidences.points[confidences.read].time_ms;
            write_u32(&out, base);
            for (unsigned i = 0; i < confidences.count; ++i) {
                unsigned index = (confidences.read + i) % POINTS;
                write_u16(&out, confidences.points[index].time_ms - base);
                for (unsigned c = 0; c < 3; ++c) {
                    write_float(&out, confidences.points[index].probability[c]);
                }
            }
            confidences.read = confidences.count = 0;
        } else if (kind == 3) {
            memcpy(out, spectra[board].excluded, sizeof(spectra[board].excluded));
            out += sizeof(spectra[board].excluded);
            for (unsigned i = 0; i < FFT_BINS; ++i) {
                write_float(&out, spectra[board].power[i]);
            }
            spectra[board].ready = false;
        } else {
            // A short backlog is useful for a continuous graph. Preserve only
            // the bounded ring and never accumulate samples from an old session.
            *out++ = s->count;
            uint32_t base = s->values[s->read].time_ms;
            write_u32(&out, base);
            for (unsigned i = 0; i < s->count; ++i) {
                point p = s->values[(s->read + i) % POINTS];
                write_u16(&out, p.time_ms - base);
                write_float(&out, p.value);
                if (kind == 4) {
                    write_float(&out, p.secondary);
                    *out++ = p.flags;
                }
            }
            s->read = s->count = 0;
        }
        pending.kind = kind | ((kind < 5 && board_mask == 3) ? board << 3 : 0);
        pending.epoch = epoch;
        pending.offset = 0;
        pending.size = out - pending.bytes;
        ++pending.id;
        next_stream = (stream + 1) % (STREAMS + 1);
        ready = true;
    }
    portEXIT_CRITICAL(&guard);
    return ready;
}

size_t mobile_stream_next(uint8_t *packet, size_t capacity)
{
    if (capacity <= HEADER_BYTES) {
        return 0;
    }
    if (pending.epoch != mobile_stream_epoch()) {
        pending.size = 0;
    }
    if ((!pending.size || pending.offset == pending.size) && !prepare_batch()) {
        return 0;
    }
    uint8_t *out = packet;
    *out++ = 1;
    *out++ = pending.kind;
    write_u16(&out, pending.epoch);
    write_u16(&out, pending.id);
    write_u16(&out, pending.offset);
    write_u16(&out, pending.size);
    size_t n = pending.size - pending.offset;
    if (n > capacity - HEADER_BYTES) {
        n = capacity - HEADER_BYTES;
    }
    memcpy(out, pending.bytes + pending.offset, n);
    pending.offset += n;
    return HEADER_BYTES + n;
}

void mobile_stream_drop(void)
{
    pending.size = 0;
}
