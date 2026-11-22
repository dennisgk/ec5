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
static time_series series[6];
static float spectrum[FFT_BINS];
static uint8_t excluded[17];
static bool spectrum_ready;
static uint64_t spectrum_us;
static uint32_t point_interval = 4000, spectrum_interval;
static float raw_scale;
static uint8_t mask, board;
static atomic_uint subscribed;
static uint16_t epoch;
static struct {
    uint8_t bytes[BATCH_BYTES];
    uint16_t epoch, id, offset, size;
    uint8_t kind;
} pending;

void mobile_stream_configure(uint8_t next_mask, unsigned selected, unsigned mtu)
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
    board = selected;
    if (mask) {
        raw_scale = emg_mv_per_code(config.boards[selected].adc_gain);
        memcpy(excluded, config.mask, sizeof(excluded));
    }
    point_interval = mtu >= 100 ? 4000 : mtu >= 50 ? 10000 : 40000;
    spectrum_interval = mtu >= 100 ? 0 : mtu >= 50 ? 250000 : 1000000;
    memset(series, 0, sizeof(series));
    spectrum_ready = false;
    spectrum_us = 0;
    atomic_store(&subscribed, mask);
    portEXIT_CRITICAL(&guard);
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

static void push_point(unsigned kind, uint64_t time, uint32_t interval, float value, float other,
                       uint8_t flags)
{
    time_series *s = &series[kind];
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
    if (!(atomic_load(&subscribed) & (1u << kind))) {
        return;
    }
    portENTER_CRITICAL(&guard);
    if (board != stream % 2 || !(mask & (1u << kind)) || revision != telemetry_epoch()) {
        portEXIT_CRITICAL(&guard);
        return;
    }
    switch (kind) {
    case 0: {
        const emg_sample *r = record;
        push_point(kind, r->time_us, point_interval, r->raw * raw_scale, 0, 0);
        break;
    }
    case 1: {
        const filtered_sample *r = record;
        push_point(kind, r->time_us, point_interval, r->millivolts, 0, 0);
        break;
    }
    case 2: {
        const integration_record *r = record;
        push_point(kind, r->time_us, point_interval, r->integral, 0, 0);
        break;
    }
    case 3: {
        const spectrum_record *r = record;
        if (!spectrum_us || r->time_us < spectrum_us ||
            r->time_us - spectrum_us >= spectrum_interval) {
            spectrum_us = r->time_us;
            memcpy(spectrum, r->power, sizeof(spectrum));
            spectrum_ready = true;
        }
        break;
    }
    case 4: {
        const emg_detection_record *r = record;
        push_point(kind, r->time_us, 0, r->peak, r->velocity, r->flags & 1);
        break;
    }
    }
    portEXIT_CRITICAL(&guard);
}

void mobile_stream_encoder(void)
{
    if (!(mobile_stream_mask() & 32)) {
        return;
    }
    motor_feedback f = controller_feedback();
    uint64_t now = (uint64_t)esp_timer_get_time();
    if (f.valid && f.time_us <= now && now - f.time_us < 100000) {
        portENTER_CRITICAL(&guard);
        if (f.time_us != series[5].last_us) {
            push_point(5, f.time_us, 20000, f.position_rad, 0, 0);
        }
        portEXIT_CRITICAL(&guard);
    }
}

static bool prepare_batch(void)
{
    static unsigned next_kind;
    bool ready = false;
    portENTER_CRITICAL(&guard);
    for (unsigned n = 0; n < 6 && !ready; ++n) {
        unsigned kind = (next_kind + n) % 6;
        time_series *s = &series[kind];
        if (!(mask & (1u << kind)) || (kind == 3 ? !spectrum_ready : !s->count)) {
            continue;
        }
        uint8_t *out = pending.bytes;
        if (kind == 3) {
            memcpy(out, excluded, sizeof(excluded));
            out += sizeof(excluded);
            for (unsigned i = 0; i < FFT_BINS; ++i) {
                write_float(&out, spectrum[i]);
            }
            spectrum_ready = false;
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
        pending.kind = kind;
        pending.epoch = epoch;
        pending.offset = 0;
        pending.size = out - pending.bytes;
        ++pending.id;
        next_kind = (kind + 1) % 6;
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
