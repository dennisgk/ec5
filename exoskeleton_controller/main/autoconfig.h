#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define AUTOCONFIG_MAX 32768
void autoconfig_boot(void);
uint8_t autoconfig_begin(uint16_t size);
uint8_t autoconfig_write(uint16_t offset, const uint8_t *data, size_t size);
uint8_t autoconfig_commit(void);
uint8_t autoconfig_delete(void);
void autoconfig_cancel(void);
uint32_t autoconfig_error(void);
bool sd_mount_card(void);
bool sd_replace_file(const char *path, const char *temp, const char *backup, const void *data,
                     size_t size);
