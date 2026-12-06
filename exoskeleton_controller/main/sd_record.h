#pragma once
#include "emg.h"
#include "mobile_profile.h"

// Fixed LE file layout; shared with mobile src/record_file.rs.
#define SD_RECORD_HEADER 80
#define SD_RECORD_ITEM 24

uint8_t sd_record_start(unsigned slot, const mobile_profile *profile, uint64_t host_unix_us);
uint8_t sd_record_stop(void);
bool sd_record_busy(void);
bool sd_record_active(void);
unsigned sd_record_error(void);
uint32_t sd_record_dropped(void);
uint32_t sd_record_id(void);
uint64_t sd_record_started(void);
void sd_record_sample(unsigned board, const emg_sample *sample);
uint8_t sd_record_manual(uint32_t id, int step, uint64_t host_elapsed, uint64_t *device_time);
uint8_t sd_record_info(uint32_t id, uint8_t reply[14]);
uint8_t sd_record_download(uint32_t id, uint32_t offset, unsigned credits);
size_t sd_record_download_next(uint8_t *packet, size_t capacity);
bool sd_record_downloading(void);
void sd_record_download_close(void);
