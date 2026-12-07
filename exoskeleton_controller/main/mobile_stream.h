#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void mobile_stream_configure(uint8_t mask, unsigned board_mask, unsigned mtu);
void mobile_stream_recording(bool enabled, unsigned mtu);
bool mobile_stream_is_recording(void);
uint16_t mobile_stream_epoch(void);
uint8_t mobile_stream_mask(void);
void mobile_stream_record(unsigned stream, const void *record, uint32_t revision);
void mobile_stream_confidences(uint64_t time_us, const float probability[3], uint32_t revision);
void mobile_stream_poll(void);
size_t mobile_stream_next(uint8_t *packet, size_t capacity);
void mobile_stream_drop(void);
