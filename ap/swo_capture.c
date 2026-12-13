#include "swo_capture.h"

#include <components/log.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <bk_private/bk_uart.h>

#include "gpio_driver.h"

#define TAG "swo_capture"

#define SWO_UART_ID UART_ID_1
#define SWO_GPIO GPIO_1
#define TARGET_RESET_GPIO GPIO_0

#define SWO_STATUS_ACTIVE (1U << 0)
#define SWO_STATUS_STREAM_ERROR (1U << 6)
#define SWO_STATUS_OVERRUN (1U << 7)

static bool s_uart_initialized;
static bool s_available;
static bool s_capture_active;
static bool s_stream_error;
static bool s_buffer_overrun;
static bool s_baudrate_configured;

static bk_err_t swo_configure_gpio(gpio_id_t pin, gpio_io_mode_t io_mode,
                                   gpio_pull_mode_t pull_mode)
{
    const gpio_config_t config = {
        .io_mode = io_mode,
        .pull_mode = pull_mode,
        .func_mode = GPIO_SECOND_FUNC_DISABLE,
    };

    return bk_gpio_set_config(pin, &config);
}

static bk_err_t swo_restore_gpio_pins(void)
{
    bk_err_t result = gpio_dev_unmap(TARGET_RESET_GPIO);
    if (result != BK_OK) {
        return result;
    }

    result = swo_configure_gpio(TARGET_RESET_GPIO, GPIO_OUTPUT_ENABLE,
                                GPIO_PULL_UP_EN);
    if (result != BK_OK) {
        return result;
    }

    result = bk_gpio_set_output_high(TARGET_RESET_GPIO);
    if (result != BK_OK) {
        return result;
    }

    result = gpio_dev_unmap(SWO_GPIO);
    if (result != BK_OK) {
        return result;
    }

    return swo_configure_gpio(SWO_GPIO, GPIO_INPUT_ENABLE,
                              GPIO_PULL_DISABLE);
}

static bk_err_t swo_initialize_uart(void)
{
    if (s_uart_initialized) {
        return BK_OK;
    }
    if (bk_uart_is_in_used(SWO_UART_ID)) {
        return BK_FAIL;
    }

    const uart_config_t config = {
        .baud_rate = UART_BAUDRATE_115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_NONE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_FLOWCTRL_DISABLE,
        .src_clk = UART_SCLK_XTAL_26M,
        .rx_dma_en = UART_DMA_DISABLE,
        .tx_dma_en = UART_DMA_DISABLE,
        .enable_sw_flow_ctrl = false,
    };

    bk_err_t result = bk_uart_init(SWO_UART_ID, &config);
    if (result != BK_OK) {
        bk_err_t cleanup_result = swo_restore_gpio_pins();
        if (cleanup_result != BK_OK) {
            BK_LOGE(TAG, "GPIO restore failed: %d\r\n", cleanup_result);
        }
        return result;
    }
    s_uart_initialized = true;

    result = bk_uart_set_rx_full_threshold(SWO_UART_ID, 16);
    if (result == BK_OK) {
        result = bk_uart_set_rx_timeout(SWO_UART_ID,
                                        UART_RX_STOP_DETECT_TIME_32_BITS);
    }
    if (result == BK_OK) {
        result = bk_uart_disable_tx(SWO_UART_ID);
    }
    if (result == BK_OK) {
        result = bk_uart_disable_rx(SWO_UART_ID);
    }
    if (result == BK_OK) {
        result = swo_restore_gpio_pins();
    }
    if (result != BK_OK) {
        bk_err_t cleanup_result = bk_uart_deinit(SWO_UART_ID);
        if (cleanup_result != BK_OK) {
            BK_LOGE(TAG, "UART cleanup failed: %d\r\n", cleanup_result);
        }
        cleanup_result = swo_restore_gpio_pins();
        if (cleanup_result != BK_OK) {
            BK_LOGE(TAG, "GPIO restore failed: %d\r\n", cleanup_result);
        }
        s_uart_initialized = false;
        return result;
    }

    return BK_OK;
}

static bk_err_t swo_flush_buffer(void)
{
    uint8_t discard[128];

    while (uart_get_length_in_buffer(SWO_UART_ID) != 0) {
        uint32_t available = uart_get_length_in_buffer(SWO_UART_ID);
        uint32_t length = available < sizeof(discard) ? available
                                                       : sizeof(discard);
        int result = bk_uart_read_bytes(SWO_UART_ID, discard, length, 0);
        if (result <= 0) {
            return result < 0 ? (bk_err_t)result : BK_FAIL;
        }
    }

    while (uart_read_ready(SWO_UART_ID) == BK_OK) {
        if (uart_read_byte(SWO_UART_ID) < 0) {
            break;
        }
    }
    return BK_OK;
}

bk_err_t swo_capture_init(void)
{
    s_available = false;
    s_capture_active = false;
    s_stream_error = false;
    s_buffer_overrun = false;
    s_baudrate_configured = false;

    bk_err_t result = swo_initialize_uart();
    if (result != BK_OK) {
        BK_LOGW(TAG, "SWO UART1 unavailable: %d\r\n", result);
        return result;
    }

    s_available = true;
    return BK_OK;
}

bool swo_capture_is_available(void)
{
    return s_available;
}

bool swo_capture_is_active(void)
{
    return s_capture_active;
}

bk_err_t swo_capture_set_baudrate(uint32_t requested, uint32_t *actual)
{
    if (actual == NULL) {
        return BK_ERR_NULL_PARAM;
    }
    *actual = 0;

    if (!s_available) {
        return BK_FAIL;
    }
    if (requested == 0) {
        bk_err_t result = swo_capture_stop();
        if (result != BK_OK) {
            return result;
        }
        s_baudrate_configured = false;
        return BK_OK;
    }

    s_baudrate_configured = false;
    bk_err_t result = bk_uart_set_baud_rate(SWO_UART_ID, requested);
    if (result == BK_OK) {
        uint32_t divider = UART_CLOCK_FREQ_26M / requested;
        if (divider == 0) {
            return BK_FAIL;
        }
        s_baudrate_configured = true;
        *actual = UART_CLOCK_FREQ_26M / divider;
    }
    return result;
}

bk_err_t swo_capture_start(void)
{
    if (!s_available || !s_baudrate_configured) {
        return BK_FAIL;
    }
    if (s_capture_active) {
        return BK_OK;
    }

    bk_err_t result = swo_flush_buffer();
    if (result != BK_OK) {
        s_stream_error = true;
        return result;
    }

    result = gpio_dev_map(SWO_GPIO, GPIO_DEV_UART1_RXD);
    if (result == BK_OK) {
        result = bk_gpio_pull_up(SWO_GPIO);
    }
    if (result == BK_OK) {
        result = bk_uart_set_enable_rx(SWO_UART_ID, true);
    }
    if (result != BK_OK) {
        bk_err_t restore_result = gpio_dev_unmap(SWO_GPIO);
        if (restore_result == BK_OK) {
            restore_result = swo_configure_gpio(SWO_GPIO, GPIO_INPUT_ENABLE,
                                                GPIO_PULL_DISABLE);
        }
        if (restore_result != BK_OK) {
            BK_LOGE(TAG, "SWO GPIO restore failed: %d\r\n", restore_result);
        }
        return result;
    }

    s_stream_error = false;
    s_buffer_overrun = false;
    s_capture_active = true;
    return BK_OK;
}

bk_err_t swo_capture_stop(void)
{
    if (!s_available || !s_capture_active) {
        return BK_OK;
    }

    bk_err_t result = bk_uart_disable_rx(SWO_UART_ID);
    if (result != BK_OK) {
        s_stream_error = true;
        return result;
    }

    s_capture_active = false;
    result = swo_configure_gpio(SWO_GPIO, GPIO_INPUT_ENABLE,
                                GPIO_PULL_DISABLE);
    if (result != BK_OK) {
        s_stream_error = true;
    }
    return result;
}

uint32_t swo_capture_buffer_count(void)
{
    if (!s_available) {
        return 0;
    }

    uint32_t count = uart_get_length_in_buffer(SWO_UART_ID);
    if (count >= CONFIG_KFIFO_SIZE) {
        s_buffer_overrun = true;
    }
    return count;
}

uint8_t swo_capture_status(void)
{
    uint8_t status = s_capture_active ? SWO_STATUS_ACTIVE : 0;
    if (s_stream_error) {
        status |= SWO_STATUS_STREAM_ERROR;
    }
    if (s_buffer_overrun) {
        status |= SWO_STATUS_OVERRUN;
    }
    return status;
}

bk_err_t swo_capture_read(uint8_t *data, uint16_t max_length,
                          uint16_t *read_length)
{
    if (read_length == NULL || (data == NULL && max_length != 0)) {
        return BK_ERR_NULL_PARAM;
    }
    *read_length = 0;
    if (!s_available || max_length == 0) {
        return BK_OK;
    }

    uint32_t available = swo_capture_buffer_count();
    uint32_t length = available < max_length ? available : max_length;
    if (length == 0) {
        return BK_OK;
    }

    int result = bk_uart_read_bytes(SWO_UART_ID, data, length, 0);
    if (result < 0) {
        s_stream_error = true;
        return (bk_err_t)result;
    }

    *read_length = (uint16_t)result;
    return BK_OK;
}
