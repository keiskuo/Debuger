#include "swd_probe.h"

#include <driver/gpio.h>
#include <os/os.h>
#include <components/log.h>

#include "arch_delay.h"
#include "gpio_driver.h"

#define TAG "swd_probe"

#define SWDIO_GPIO GPIO_8
#define SWCLK_GPIO GPIO_9
#define SWO_GPIO GPIO_1
#define TARGET_RESET_GPIO GPIO_0

#define SWJ_PIN_SWCLK (1U << 0)
#define SWJ_PIN_SWDIO (1U << 1)
#define SWJ_PIN_SWO (1U << 3)
#define SWJ_PIN_NTRST (1U << 5)
#define SWJ_PIN_NRESET (1U << 7)

static uint32_t s_clock_half_period_us = 5;
static uint8_t s_turnaround_cycles = 1;
static bool s_data_phase_enabled;
static bool s_swdio_output;

static bk_err_t swd_configure_pin(gpio_id_t pin, gpio_io_mode_t io_mode,
                                  gpio_pull_mode_t pull_mode)
{
    const gpio_config_t config = {
        .io_mode = io_mode,
        .pull_mode = pull_mode,
        .func_mode = GPIO_SECOND_FUNC_DISABLE,
    };

    return bk_gpio_set_config(pin, &config);
}

static bk_err_t swd_swdio_set_output(bool high)
{
    if (!s_swdio_output) {
        bk_err_t result = swd_configure_pin(SWDIO_GPIO, GPIO_OUTPUT_ENABLE,
                                   GPIO_PULL_DISABLE);
        if (result != BK_OK) {
            return result;
        }
        s_swdio_output = true;
    }

    return high ? bk_gpio_set_output_high(SWDIO_GPIO)
                : bk_gpio_set_output_low(SWDIO_GPIO);
}

static bk_err_t swd_swdio_set_input(void)
{
    if (!s_swdio_output) {
        return BK_OK;
    }

    bk_err_t result = swd_configure_pin(SWDIO_GPIO, GPIO_INPUT_ENABLE,
                                        GPIO_PULL_UP_EN);
    if (result == BK_OK) {
        s_swdio_output = false;
    }
    return result;
}

static bk_err_t swd_clock_cycle(void)
{
    bk_err_t result = bk_gpio_set_output_low(SWCLK_GPIO);
    if (result != BK_OK) {
        return result;
    }

    arch_delay_us(s_clock_half_period_us);
    result = bk_gpio_set_output_high(SWCLK_GPIO);
    if (result != BK_OK) {
        return result;
    }

    arch_delay_us(s_clock_half_period_us);
    return BK_OK;
}

static bk_err_t swd_clock_read_bit(bool *bit)
{
    bk_err_t result = bk_gpio_set_output_low(SWCLK_GPIO);
    if (result != BK_OK) {
        return result;
    }

    arch_delay_us(s_clock_half_period_us);
    *bit = bk_gpio_get_input(SWDIO_GPIO);
    result = bk_gpio_set_output_high(SWCLK_GPIO);
    if (result != BK_OK) {
        return result;
    }

    arch_delay_us(s_clock_half_period_us);
    return BK_OK;
}

static bk_err_t swd_write_bit(bool bit)
{
    bk_err_t result = swd_swdio_set_output(bit);
    if (result != BK_OK) {
        return result;
    }
    return swd_clock_cycle();
}

static bk_err_t swd_send_word(uint32_t value, uint8_t bit_count)
{
    for (uint8_t bit_index = 0; bit_index < bit_count; ++bit_index) {
        bk_err_t result = swd_write_bit(((value >> bit_index) & 1U) != 0);
        if (result != BK_OK) {
            return result;
        }
    }
    return BK_OK;
}

static bk_err_t swd_read_word(uint32_t *value, uint8_t bit_count,
                              bool *parity)
{
    uint32_t result_value = 0;
    bool result_parity = false;

    for (uint8_t bit_index = 0; bit_index < bit_count; ++bit_index) {
        bool bit = false;
        bk_err_t result = swd_clock_read_bit(&bit);
        if (result != BK_OK) {
            return result;
        }
        if (bit) {
            result_value |= 1U << bit_index;
            result_parity = !result_parity;
        }
    }

    *value = result_value;
    *parity = result_parity;
    return BK_OK;
}

static bk_err_t swd_turnaround_to_host(void)
{
    for (uint8_t cycle = 0; cycle < s_turnaround_cycles; ++cycle) {
        bk_err_t result = swd_clock_cycle();
        if (result != BK_OK) {
            return result;
        }
    }
    return swd_swdio_set_output(true);
}

bk_err_t swd_probe_init(void)
{
    const gpio_id_t pins[] = {
        SWDIO_GPIO,
        SWCLK_GPIO,
        SWO_GPIO,
        TARGET_RESET_GPIO,
    };

    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        bk_err_t result = gpio_dev_unmap(pins[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to release GPIO%d: %d\r\n", pins[i], result);
            return result;
        }
    }

    bk_err_t result = swd_configure_pin(SWDIO_GPIO, GPIO_INPUT_ENABLE,
                                        GPIO_PULL_UP_EN);
    if (result == BK_OK) {
        result = swd_configure_pin(SWCLK_GPIO, GPIO_OUTPUT_ENABLE,
                                   GPIO_PULL_DISABLE);
    }
    if (result == BK_OK) {
        result = swd_configure_pin(SWO_GPIO, GPIO_INPUT_ENABLE,
                                   GPIO_PULL_DISABLE);
    }
    if (result == BK_OK) {
        result = swd_configure_pin(TARGET_RESET_GPIO, GPIO_OUTPUT_ENABLE,
                                   GPIO_PULL_UP_EN);
    }
    if (result != BK_OK) {
        BK_LOGE(TAG, "Unable to configure SWD GPIOs: %d\r\n", result);
        return result;
    }

    s_swdio_output = false;
    s_clock_half_period_us = 5;
    s_turnaround_cycles = 1;
    s_data_phase_enabled = false;

    result = bk_gpio_set_output_high(SWCLK_GPIO);
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(TARGET_RESET_GPIO);
    }
    if (result != BK_OK) {
        BK_LOGE(TAG, "Unable to set initial SWD pin levels: %d\r\n", result);
        return result;
    }

    return BK_OK;
}

bk_err_t swd_probe_set_clock(uint32_t clock_hz)
{
    if (clock_hz == 0) {
        return BK_FAIL;
    }

    if (clock_hz > 500000U) {
        clock_hz = 500000U;
    }

    s_clock_half_period_us = (500000U + clock_hz - 1U) / clock_hz;
    if (s_clock_half_period_us == 0) {
        s_clock_half_period_us = 1;
    }
    return BK_OK;
}

bk_err_t swd_probe_connect(void)
{
    /* Always switch the target SWJ-DP to SWD mode. STM32F4 boots with its
     * SWJ-DP in JTAG mode, and some hosts rely on the probe to perform the
     * line-reset / JTAG-to-SWD sequence. */
    static const uint8_t line_reset[7] = {
        0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
    };
    static const uint8_t jtag_to_swd[2] = {0x9e, 0xe7};

    bk_err_t result = swd_probe_sequence(line_reset, 56);
    if (result == BK_OK) {
        result = swd_probe_sequence(jtag_to_swd, 16);
    }
    if (result == BK_OK) {
        result = swd_probe_sequence(line_reset, 56);
    }
    if (result == BK_OK) {
        result = swd_probe_idle_cycles(8);
    }
    return result;
}

bk_err_t swd_probe_set_turnaround(uint8_t cycles)
{
    if (cycles < 1 || cycles > 4) {
        return BK_FAIL;
    }

    s_turnaround_cycles = cycles;
    return BK_OK;
}

bk_err_t swd_probe_set_data_phase(bool enabled)
{
    s_data_phase_enabled = enabled;
    return BK_OK;
}

bk_err_t swd_probe_transfer(uint8_t request, uint32_t write_data,
                            uint32_t *read_data, uint8_t *ack)
{
    if (ack == NULL) {
        return BK_FAIL;
    }

    uint8_t request_fields = request & 0x0f;
    bool request_parity = false;
    for (uint8_t bit = 0; bit < 4; ++bit) {
        request_parity ^= ((request_fields >> bit) & 1U) != 0;
    }
    uint8_t request_packet = (uint8_t)(1U | (request_fields << 1) |
                                       ((uint8_t)request_parity << 5) |
                                       0x80U);

    bk_err_t result = swd_swdio_set_output(true);
    if (result != BK_OK) {
        *ack = SWD_PROBE_ACK_ERROR;
        return result;
    }
    result = swd_send_word(request_packet, 8);
    if (result == BK_OK) {
        result = swd_swdio_set_input();
    }
    for (uint8_t cycle = 0; result == BK_OK &&
                            cycle < s_turnaround_cycles; ++cycle) {
        result = swd_clock_cycle();
    }
    if (result != BK_OK) {
        *ack = SWD_PROBE_ACK_ERROR;
        return result;
    }

    uint32_t ack_value = 0;
    for (uint8_t bit = 0; bit < 3; ++bit) {
        bool ack_bit = false;
        result = swd_clock_read_bit(&ack_bit);
        if (result != BK_OK) {
            *ack = SWD_PROBE_ACK_ERROR;
            return result;
        }
        ack_value |= (uint32_t)ack_bit << bit;
    }
    *ack = (uint8_t)ack_value;

    if (ack_value != SWD_PROBE_ACK_OK &&
        ack_value != SWD_PROBE_ACK_WAIT &&
        ack_value != SWD_PROBE_ACK_FAULT) {
        /* Protocol error: back off the data phase before returning. */
        for (uint8_t cycle = 0;
             cycle < (uint8_t)(s_turnaround_cycles + 33U); ++cycle) {
            result = swd_clock_cycle();
            if (result != BK_OK) {
                break;
            }
        }
        if (result == BK_OK) {
            result = swd_swdio_set_output(true);
        }
        if (result != BK_OK) {
            *ack = SWD_PROBE_ACK_ERROR;
        }
        return result;
    }

    bool is_read = (request_fields & 0x02U) != 0;
    bool has_data_phase = (ack_value == SWD_PROBE_ACK_OK) ||
                          s_data_phase_enabled;
    if (has_data_phase && is_read) {
        uint32_t received_data = 0;
        bool received_parity = false;
        result = swd_read_word(&received_data, 32, &received_parity);
        if (result == BK_OK) {
            bool parity_bit = false;
            result = swd_clock_read_bit(&parity_bit);
            if (result == BK_OK) {
                if (read_data != NULL) {
                    *read_data = received_data;
                }
                if (ack_value == SWD_PROBE_ACK_OK &&
                    (parity_bit != received_parity)) {
                    *ack = SWD_PROBE_ACK_ERROR;
                }
            }
        }
        if (result == BK_OK) {
            result = swd_turnaround_to_host();
        }
    } else if (has_data_phase) {
        result = swd_turnaround_to_host();
        if (result == BK_OK) {
            bool write_parity = false;
            for (uint8_t bit = 0; bit < 32; ++bit) {
                bool value = ((write_data >> bit) & 1U) != 0;
                write_parity ^= value;
                result = swd_write_bit(value);
                if (result != BK_OK) {
                    break;
                }
            }
            if (result == BK_OK) {
                result = swd_write_bit(write_parity);
            }
        }
    } else {
        result = swd_turnaround_to_host();
    }

    if (result != BK_OK) {
        *ack = SWD_PROBE_ACK_ERROR;
    }
    return result;
}

bk_err_t swd_probe_sequence(const uint8_t *data, uint16_t bit_count)
{
    if ((data == NULL && bit_count != 0) || bit_count > 256) {
        return BK_FAIL;
    }

    for (uint16_t bit = 0; bit < bit_count; ++bit) {
        bool value = ((data[bit / 8] >> (bit % 8)) & 1U) != 0;
        bk_err_t result = swd_write_bit(value);
        if (result != BK_OK) {
            return result;
        }
    }
    return BK_OK;
}

bk_err_t swd_probe_sequence_read(uint8_t *data, uint16_t bit_count)
{
    if (data == NULL || bit_count > 256) {
        return BK_FAIL;
    }

    size_t byte_count = (bit_count + 7) / 8;
    for (size_t i = 0; i < byte_count; ++i) {
        data[i] = 0;
    }

    bk_err_t result = swd_swdio_set_input();
    for (uint16_t bit = 0; bit < bit_count && result == BK_OK; ++bit) {
        bool value = false;
        result = swd_clock_read_bit(&value);
        if (result == BK_OK && value) {
            data[bit / 8] |= (uint8_t)(1U << (bit % 8));
        }
    }
    if (result == BK_OK) {
        result = swd_swdio_set_output(true);
    }
    return result;
}

bk_err_t swd_probe_idle_cycles(uint8_t cycles)
{
    bk_err_t result = swd_swdio_set_output(false);
    for (uint8_t cycle = 0; result == BK_OK && cycle < cycles; ++cycle) {
        result = swd_clock_cycle();
    }
    if (result == BK_OK) {
        result = swd_swdio_set_output(true);
    }
    return result;
}

bk_err_t swd_probe_set_pins(uint8_t output, uint8_t select)
{
    bk_err_t result = BK_OK;

    if ((select & SWJ_PIN_SWCLK) != 0) {
        result = (output & SWJ_PIN_SWCLK) != 0
                     ? bk_gpio_set_output_high(SWCLK_GPIO)
                     : bk_gpio_set_output_low(SWCLK_GPIO);
    }
    if (result == BK_OK && (select & SWJ_PIN_SWDIO) != 0) {
        result = swd_swdio_set_output((output & SWJ_PIN_SWDIO) != 0);
    }
    if (result == BK_OK && (select & SWJ_PIN_NRESET) != 0) {
        result = (output & SWJ_PIN_NRESET) != 0
                     ? bk_gpio_set_output_high(TARGET_RESET_GPIO)
                     : bk_gpio_set_output_low(TARGET_RESET_GPIO);
    }

    return result;
}

uint8_t swd_probe_get_pins(void)
{
    uint8_t pins = 0;
    /* Read the output register for pins driven by the probe. bk_gpio_get_input()
     * returns a nonzero error code when the pin is not in input mode, which
     * would otherwise be mistaken for a logic high. */
    if (bk_gpio_get_output(SWCLK_GPIO)) {
        pins |= SWJ_PIN_SWCLK;
    }
    if (s_swdio_output ? bk_gpio_get_output(SWDIO_GPIO)
                       : bk_gpio_get_input(SWDIO_GPIO)) {
        pins |= SWJ_PIN_SWDIO;
    }
    if (bk_gpio_get_input(SWO_GPIO)) {
        pins |= SWJ_PIN_SWO;
    }
    if (bk_gpio_get_output(TARGET_RESET_GPIO)) {
        pins |= SWJ_PIN_NRESET;
    }
    return pins;
}

bk_err_t swd_probe_reset_target(void)
{
    bk_err_t result = bk_gpio_set_output_low(TARGET_RESET_GPIO);
    if (result != BK_OK) {
        return result;
    }

    arch_delay_us(10000);
    result = bk_gpio_set_output_high(TARGET_RESET_GPIO);
    if (result == BK_OK) {
        arch_delay_us(10000);
    }
    return result;
}
