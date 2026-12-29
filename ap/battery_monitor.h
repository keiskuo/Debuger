#pragma once

#include <common/bk_err.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    bool battery_valid;
    uint8_t battery_percent;
    uint16_t battery_adc_raw;
    uint16_t battery_adc_mv;
    uint16_t battery_mv;
    bool temperature_valid;
    int16_t temperature_c10;
    uint16_t temperature_adc_raw;
    uint16_t temperature_adc_mv;
} battery_monitor_status_t;

bk_err_t battery_monitor_init(void);
void battery_monitor_get_status(battery_monitor_status_t *status);
void battery_monitor_format_status(char *buffer, size_t buffer_size);
void battery_monitor_format_battery(char *buffer, size_t buffer_size);
void battery_monitor_format_temperature(char *buffer, size_t buffer_size);
