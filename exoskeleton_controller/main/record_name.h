#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Sequence zero identifies legacy ID-only names. New recordings start at one.
bool record_name_parse(const char *name, uint32_t *sequence, uint32_t *id);
bool record_name_format(char *name, size_t capacity, uint32_t sequence, uint32_t id);
