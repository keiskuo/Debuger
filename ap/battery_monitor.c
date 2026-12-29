#include "battery_monitor.h"

#include <bk_private/bk_cli.h>
#include <components/log.h>
#include <driver/adc.h>
#include <os/os.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TAG "battery_monitor"

/* BAT_AD: P28/ADC4, 100K pull-down with 47K from battery rail. */
#define BATTERY_ADC_CHANNEL ADC_4
#define BATTERY_DIVIDER_TOP_OHM 47000U
#define BATTERY_DIVIDER_BOTTOM_OHM 100000U
#define BATTERY_VALID_MIN_MV 2000U
#define BATTERY_VALID_MAX_MV 5000U

/* TEMP: P22/ADC5, 10K B=3950 NTC to VCC and 10K to GND. */
#define TEMPERATURE_ADC_CHANNEL ADC_5

#define ADC_SAMPLE_COUNT 10U
#define ADC_SAMPLE_SKIP 5U
#define ADC_READ_TIMEOUT_MS 1000U
#define ADC_CLOCK_HZ 203125U
#define BATTERY_MONITOR_INTERVAL_MS 2000U
#define BATTERY_MONITOR_STACK_SIZE 3072U

typedef struct {
    int16_t temp_c;
    uint16_t adc_mv;
} temperature_point_t;

/*
 * TEMP voltage for NTC10K (B=3950) on the high side and 10K on the low side,
 * with VCC = 3.3V. Values are rounded to millivolts.
 */
static const temperature_point_t s_temperature_lut[] = {
    {-20, 286},
    {-15, 375},
    {-10, 484},
    {-5, 611},
    {0, 757},
    {5, 919},
    {10, 1094},
    {15, 1277},
    {20, 1464},
    {25, 1650},
    {30, 1830},
    {35, 1999},
    {40, 2157},
    {45, 2300},
    {50, 2429},
    {55, 2543},
    {60, 2643},
    {65, 2730},
    {70, 2806},
    {75, 2872},
    {80, 2928},
    {85, 2977},
    {90, 3018},
    {95, 3054},
    {100, 3085},
};

typedef struct {
    uint16_t mv;
    uint8_t percent;
} battery_percent_point_t;

/* Approximate single-cell Li-ion open-circuit voltage estimate. */
static const battery_percent_point_t s_battery_percent_lut[] = {
    {3000, 0},
    {3200, 5},
    {3400, 15},
    {3500, 25},
    {3600, 35},
    {3700, 45},
    {3800, 60},
    {3900, 75},
    {4000, 85},
    {4100, 95},
    {4200, 100},
};

static beken_thread_t s_monitor_thread;
static bool s_battery_gpio_ready;
static bool s_temperature_gpio_ready;
static bool s_success_logged;
static bool s_battery_failure_logged;
static bool s_temperature_failure_logged;
static battery_monitor_status_t s_status;

static bk_err_t battery_monitor_init_channel_gpio(adc_chan_t channel,
                                                  bool *ready)
{
    if (*ready) {
        return BK_OK;
    }

    bk_err_t result = bk_adc_chan_init_gpio(channel);
    if (result == BK_OK) {
        *ready = true;
    }
    return result;
}

static bk_err_t battery_monitor_adc_sample(adc_chan_t channel,
                                           uint16_t *pin_mv,
                                           uint16_t *raw_value)
{
    uint16_t samples[ADC_SAMPLE_COUNT];
    uint16_t average;
    uint32_t sum = 0;
    uint32_t count = 0;
    bool initialized = false;

    if (raw_value != NULL) {
        *raw_value = 0;
    }

    bk_err_t result = bk_adc_acquire();
    if (result != BK_OK) {
        return result;
    }

    result = bk_adc_init(channel);
    if (result == BK_OK) {
        initialized = true;

        adc_config_t config;
        memset(&config, 0, sizeof(config));
        config.chan = channel;
        config.adc_mode = ADC_CONTINUOUS_MODE;
        config.src_clk = ADC_SCLK_XTAL_26M;
        config.clk = ADC_CLOCK_HZ;
        config.saturate_mode = ADC_SATURATE_MODE_3;
        config.steady_ctrl = 7;
        config.adc_filter = 0;
        config.sample_rate = 0;
        config.vol_div = ADC_VOL_DIV_NONE;
        config.is_hw_using_cali_result = 0;

        result = bk_adc_set_config(&config);
    }
    if (result == BK_OK) {
        result = bk_adc_enable_bypass_clalibration();
    }
    if (result == BK_OK) {
        result = bk_adc_start();
    }
    if (result == BK_OK) {
        result = bk_adc_read_raw(samples, ADC_SAMPLE_COUNT,
                                 ADC_READ_TIMEOUT_MS);
    }
    if (result == BK_OK) {
        for (uint32_t i = ADC_SAMPLE_SKIP; i < ADC_SAMPLE_COUNT; ++i) {
            if (samples[i] != 0U && samples[i] != 2048U) {
                sum += samples[i];
                count++;
            }
        }

        if (count == 0U) {
            result = BK_FAIL;
        } else {
            average = (uint16_t)(sum / count);
            if (raw_value != NULL) {
                *raw_value = average;
            }
            *pin_mv = (uint16_t)bk_adc_data_calculate(average,
                                                     (uint8_t)channel);
        }
    }

    if (initialized) {
        (void)bk_adc_stop();
        (void)bk_adc_deinit(channel);
    }
    (void)bk_adc_release();

    return result;
}

static uint16_t battery_monitor_voltage_from_adc(uint16_t adc_mv)
{
    uint32_t total_ohm = BATTERY_DIVIDER_TOP_OHM +
                         BATTERY_DIVIDER_BOTTOM_OHM;
    uint32_t value = (uint32_t)adc_mv * total_ohm;
    value += BATTERY_DIVIDER_BOTTOM_OHM / 2U;
    return (uint16_t)(value / BATTERY_DIVIDER_BOTTOM_OHM);
}

static uint8_t battery_monitor_voltage_to_percent(uint16_t battery_mv)
{
    const size_t point_count =
        sizeof(s_battery_percent_lut) / sizeof(s_battery_percent_lut[0]);

    if (battery_mv <= s_battery_percent_lut[0].mv) {
        return s_battery_percent_lut[0].percent;
    }
    if (battery_mv >= s_battery_percent_lut[point_count - 1U].mv) {
        return s_battery_percent_lut[point_count - 1U].percent;
    }

    for (size_t i = 0; i < point_count - 1U; ++i) {
        uint16_t v1 = s_battery_percent_lut[i].mv;
        uint16_t v2 = s_battery_percent_lut[i + 1U].mv;
        if (battery_mv >= v1 && battery_mv <= v2) {
            int32_t delta = (int32_t)battery_mv - (int32_t)v1;
            int32_t span = (int32_t)v2 - (int32_t)v1;
            int32_t percent = s_battery_percent_lut[i].percent;
            percent += (delta * ((int32_t)s_battery_percent_lut[i + 1U].percent -
                                 (int32_t)s_battery_percent_lut[i].percent)) /
                       span;
            if (percent < 0) {
                percent = 0;
            } else if (percent > 100) {
                percent = 100;
            }
            return (uint8_t)percent;
        }
    }

    return s_battery_percent_lut[point_count - 1U].percent;
}

static bool battery_monitor_adc_to_temperature(uint16_t adc_mv,
                                               int16_t *temperature_c10)
{
    const size_t point_count =
        sizeof(s_temperature_lut) / sizeof(s_temperature_lut[0]);

    if (adc_mv < s_temperature_lut[0].adc_mv ||
        adc_mv > s_temperature_lut[point_count - 1U].adc_mv) {
        return false;
    }

    for (size_t i = 0; i < point_count - 1U; ++i) {
        uint16_t v1 = s_temperature_lut[i].adc_mv;
        uint16_t v2 = s_temperature_lut[i + 1U].adc_mv;
        if (adc_mv >= v1 && adc_mv <= v2) {
            int32_t delta = (int32_t)adc_mv - (int32_t)v1;
            int32_t span = (int32_t)v2 - (int32_t)v1;
            int32_t temp_c10 = s_temperature_lut[i].temp_c * 10;
            temp_c10 +=
                (delta * ((int32_t)(s_temperature_lut[i + 1U].temp_c -
                                    s_temperature_lut[i].temp_c) * 10)) /
                span;
            *temperature_c10 = (int16_t)temp_c10;
            return true;
        }
    }

    return false;
}

static void battery_monitor_sample(void)
{
    battery_monitor_status_t next;
    bk_err_t battery_gpio_result = BK_FAIL;
    bk_err_t battery_sample_result = BK_FAIL;
    bk_err_t temperature_gpio_result = BK_FAIL;
    bk_err_t temperature_sample_result = BK_FAIL;
    memset(&next, 0, sizeof(next));

    battery_gpio_result =
        battery_monitor_init_channel_gpio(BATTERY_ADC_CHANNEL,
                                          &s_battery_gpio_ready);
    if (battery_gpio_result == BK_OK) {
        uint16_t adc_mv = 0;
        uint16_t adc_raw = 0;
        battery_sample_result =
            battery_monitor_adc_sample(BATTERY_ADC_CHANNEL, &adc_mv,
                                       &adc_raw);
        if (battery_sample_result == BK_OK) {
            uint16_t battery_mv =
                battery_monitor_voltage_from_adc(adc_mv);
            next.battery_adc_raw = adc_raw;
            next.battery_adc_mv = adc_mv;
            if (battery_mv >= BATTERY_VALID_MIN_MV &&
                battery_mv <= BATTERY_VALID_MAX_MV) {
                next.battery_mv = battery_mv;
                next.battery_percent =
                    battery_monitor_voltage_to_percent(battery_mv);
                next.battery_valid = true;
            }
        }
    }

    temperature_gpio_result =
        battery_monitor_init_channel_gpio(TEMPERATURE_ADC_CHANNEL,
                                          &s_temperature_gpio_ready);
    if (temperature_gpio_result == BK_OK) {
        uint16_t adc_mv = 0;
        uint16_t adc_raw = 0;
        temperature_sample_result =
            battery_monitor_adc_sample(TEMPERATURE_ADC_CHANNEL, &adc_mv,
                                       &adc_raw);
        if (temperature_sample_result == BK_OK) {
            int16_t temperature_c10;
            next.temperature_adc_raw = adc_raw;
            next.temperature_adc_mv = adc_mv;
            if (battery_monitor_adc_to_temperature(adc_mv,
                                                   &temperature_c10)) {
                next.temperature_c10 = temperature_c10;
                next.temperature_valid = true;
            }
        }
    }

    s_status = next;

    if (!next.battery_valid) {
        if (!s_battery_failure_logged) {
            BK_LOGW(TAG,
                    "Battery ADC unavailable: map=%d sample=%d adc=%umV raw=%u\r\n",
                    (int)battery_gpio_result, (int)battery_sample_result,
                    next.battery_adc_mv, next.battery_adc_raw);
            s_battery_failure_logged = true;
        }
    } else {
        s_battery_failure_logged = false;
    }

    if (!next.temperature_valid) {
        if (!s_temperature_failure_logged) {
            BK_LOGW(TAG,
                    "Temperature ADC unavailable: map=%d sample=%d adc=%umV raw=%u\r\n",
                    (int)temperature_gpio_result,
                    (int)temperature_sample_result,
                    next.temperature_adc_mv, next.temperature_adc_raw);
            s_temperature_failure_logged = true;
        }
    } else {
        s_temperature_failure_logged = false;
    }

    if (next.battery_valid || next.temperature_valid) {
        if (!s_success_logged) {
            BK_LOGI(TAG, "Battery/temperature monitoring active\r\n");
            s_success_logged = true;
        }
    }
}

static void battery_monitor_thread(beken_thread_arg_t arg)
{
    (void)arg;

    for (;;) {
        battery_monitor_sample();
        rtos_delay_milliseconds(BATTERY_MONITOR_INTERVAL_MS);
    }
}

static void battery_monitor_format_temperature_value(char *buffer,
                                                      size_t buffer_size,
                                                      int16_t temperature_c10)
{
    if (temperature_c10 < 0) {
        uint32_t magnitude = (uint32_t)(-temperature_c10);
        snprintf(buffer, buffer_size, "-%u.%uC",
                 (unsigned)(magnitude / 10U),
                 (unsigned)(magnitude % 10U));
    } else {
        snprintf(buffer, buffer_size, "%u.%uC",
                 (unsigned)(temperature_c10 / 10),
                 (unsigned)(temperature_c10 % 10));
    }
}

static void battery_monitor_format_battery_internal(
    char *buffer, size_t buffer_size)
{
    if (!s_status.battery_valid) {
        snprintf(buffer, buffer_size,
                 "Battery: unavailable (ADC %umV/raw %u)",
                 s_status.battery_adc_mv, s_status.battery_adc_raw);
        return;
    }

    snprintf(buffer, buffer_size,
             "Battery: %u.%02uV %u%% (ADC %umV/raw %u)",
             (unsigned)(s_status.battery_mv / 1000U),
             (unsigned)((s_status.battery_mv % 1000U) / 10U),
             (unsigned)s_status.battery_percent,
             s_status.battery_adc_mv, s_status.battery_adc_raw);
}

static void battery_monitor_format_temperature_internal(
    char *buffer, size_t buffer_size)
{
    if (!s_status.temperature_valid) {
        snprintf(buffer, buffer_size,
                 "Board temp: unavailable (ADC %umV/raw %u)",
                 s_status.temperature_adc_mv, s_status.temperature_adc_raw);
        return;
    }

    char temperature[16];
    battery_monitor_format_temperature_value(
        temperature, sizeof(temperature), s_status.temperature_c10);
    snprintf(buffer, buffer_size, "Board temp: %s (ADC %umV/raw %u)",
            temperature, s_status.temperature_adc_mv,
            s_status.temperature_adc_raw);
}

void battery_monitor_get_status(battery_monitor_status_t *status)
{
    if (status != NULL) {
        *status = s_status;
    }
}

void battery_monitor_format_status(char *buffer, size_t buffer_size)
{
    if (buffer == NULL || buffer_size == 0U) {
        return;
    }

    char battery[80];
    char temperature[80];
    battery_monitor_format_battery_internal(battery, sizeof(battery));
    battery_monitor_format_temperature_internal(temperature,
                                                sizeof(temperature));
    snprintf(buffer, buffer_size, "%s, %s", battery, temperature);
}

void battery_monitor_format_battery(char *buffer, size_t buffer_size)
{
    if (buffer == NULL || buffer_size == 0U) {
        return;
    }
    battery_monitor_format_battery_internal(buffer, buffer_size);
}

void battery_monitor_format_temperature(char *buffer, size_t buffer_size)
{
    if (buffer == NULL || buffer_size == 0U) {
        return;
    }
    battery_monitor_format_temperature_internal(buffer, buffer_size);
}

static void battery_command(char *output, int output_size, int argc,
                            char **argv)
{
    if (output == NULL || output_size <= 0) {
        return;
    }

    if (argc == 1 ||
        (argc == 2 && strcmp(argv[1], "status") == 0)) {
        battery_monitor_format_status(output, (size_t)output_size);
        return;
    }
    if (argc == 2 && strcmp(argv[1], "voltage") == 0) {
        battery_monitor_format_battery(output, (size_t)output_size);
        return;
    }
    if (argc == 2 && strcmp(argv[1], "temp") == 0) {
        battery_monitor_format_temperature(output, (size_t)output_size);
        return;
    }

    snprintf(output, output_size, "Usage: battery status|voltage|temp");
}

static void temperature_command(char *output, int output_size, int argc,
                                char **argv)
{
    (void)argc;
    (void)argv;
    if (output == NULL || output_size <= 0) {
        return;
    }
    battery_monitor_format_temperature(output, (size_t)output_size);
}

static const struct cli_command s_battery_commands[] = {
    {"battery", "battery status|voltage|temp", battery_command},
    {"temp", "show board temperature", temperature_command},
};

bk_err_t battery_monitor_init(void)
{
    memset(&s_status, 0, sizeof(s_status));
    s_battery_gpio_ready = false;
    s_temperature_gpio_ready = false;
    s_success_logged = false;
    s_battery_failure_logged = false;
    s_temperature_failure_logged = false;

    int register_result = cli_register_commands(
        s_battery_commands,
        sizeof(s_battery_commands) / sizeof(s_battery_commands[0]));
    if (register_result != 0) {
        BK_LOGW(TAG, "Unable to register battery/temperature commands: %d\r\n",
                register_result);
    }

    bk_err_t result = rtos_create_thread(&s_monitor_thread,
                                         BEKEN_APPLICATION_PRIORITY,
                                         "battery_mon",
                                         battery_monitor_thread,
                                         BATTERY_MONITOR_STACK_SIZE,
                                         NULL);
    if (result != BK_OK) {
        BK_LOGE(TAG, "Unable to create battery monitor thread: %d\r\n",
                result);
        return result;
    }

    BK_LOGI(TAG, "Battery/temperature monitoring started\r\n");
    return BK_OK;
}
