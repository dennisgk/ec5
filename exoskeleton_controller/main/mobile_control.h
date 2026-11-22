#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

uint8_t mobile_command(uint8_t op, const uint8_t *p, size_t n, unsigned mtu, uint8_t *reply,
                       size_t *reply_size);
void mobile_control_disconnected(void);
void mobile_control_state(uint8_t bytes[20]);
bool mobile_profile_in_use(void);
