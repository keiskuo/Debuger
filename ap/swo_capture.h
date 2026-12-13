#pragma once

#include <stdbool.h>
#include <stdint.h>

#include <common/bk_err.h>

bk_err_t swo_capture_init(void);
bool swo_capture_is_available(void);
bool swo_capture_is_active(void);
bk_err_t swo_capture_set_baudrate(uint32_t requested, uint32_t *actual);
bk_err_t swo_capture_start(void);
bk_err_t swo_capture_stop(void);
uint8_t swo_capture_status(void);
uint32_t swo_capture_buffer_count(void);
bk_err_t swo_capture_read(uint8_t *data, uint16_t max_length,
                          uint16_t *read_length);
