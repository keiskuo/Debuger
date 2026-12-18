#include <bk_private/bk_cli.h>
#include <components/log.h>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <os/os.h>

#include "gpio_driver.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "target_uart"

#define TARGET_UART_ID UART_ID_2
#define TARGET_UART_RX_GPIO GPIO_40
#define TARGET_UART_TX_GPIO GPIO_41
#define TARGET_UART_RX_SIZE 32
#define TARGET_UART_TX_MAX_SIZE 48
#define TARGET_UART_DEFAULT_TIMEOUT_MS 1000
#define TARGET_UART_MAX_TIMEOUT_MS 60000

static uint32_t s_target_uart_baud_rate = UART_BAUDRATE_115200;

static bk_err_t target_uart_restore_default_pins(void)
{
    const gpio_id_t pins[] = {GPIO_30, GPIO_31, GPIO_40, GPIO_41};
    const gpio_dev_t devices[] = {
        GPIO_DEV_JPEG_HSYNC,
        GPIO_DEV_JPEG_VSYNC,
        GPIO_DEV_LCD_G4,
        GPIO_DEV_LCD_G3,
    };

    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        bk_err_t result = gpio_dev_map(pins[i], devices[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to restore GPIO%d default mapping: %d\r\n",
                    pins[i], result);
            return result;
        }
    }

    return BK_OK;
}

static int target_uart_map_pins(void)
{
    /* UART2 defaults to GPIO30/31 in the SDK; this board routes it to GPIO40/41. */
    const gpio_id_t default_pins[] = {GPIO_30, GPIO_31};
    const gpio_id_t target_pins[] = {TARGET_UART_RX_GPIO, TARGET_UART_TX_GPIO};
    const gpio_dev_t target_devices[] = {GPIO_DEV_UART2_RXD, GPIO_DEV_UART2_TXD};

    for (size_t i = 0; i < sizeof(default_pins) / sizeof(default_pins[0]); ++i) {
        bk_err_t result = gpio_dev_unmap(default_pins[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to release UART2 default pin GPIO%d: %d\r\n",
                    default_pins[i], result);
            return result;
        }
    }

    const gpio_dev_t default_devices[] = {
        GPIO_DEV_JPEG_HSYNC,
        GPIO_DEV_JPEG_VSYNC,
    };
    for (size_t i = 0; i < sizeof(default_pins) / sizeof(default_pins[0]); ++i) {
        bk_err_t result = gpio_dev_map(default_pins[i], default_devices[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to restore GPIO%d default mapping: %d\r\n",
                    default_pins[i], result);
            return result;
        }
    }

    for (size_t i = 0; i < sizeof(target_pins) / sizeof(target_pins[0]); ++i) {
        bk_err_t result = gpio_dev_unmap(target_pins[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to release target UART pin GPIO%d: %d\r\n",
                    target_pins[i], result);
            return result;
        }

        result = gpio_dev_map(target_pins[i], target_devices[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to map UART2 to GPIO%d: %d\r\n",
                    target_pins[i], result);
            return result;
        }

        result = bk_gpio_pull_up(target_pins[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to enable pull-up on UART2 GPIO%d: %d\r\n",
                    target_pins[i], result);
            return result;
        }
    }

    return BK_OK;
}

static bool target_uart_parse_uint(const char *text, uint32_t *value)
{
    if (text == NULL || text[0] == '\0' || value == NULL) {
        return false;
    }
    if (text[0] < '0' || text[0] > '9') {
        return false;
    }

    errno = 0;
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || parsed > UINT32_MAX) {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

static int target_uart_hex_nibble(char value)
{
    if (value >= '0' && value <= '9') {
        return value - '0';
    }
    if (value >= 'a' && value <= 'f') {
        return value - 'a' + 10;
    }
    if (value >= 'A' && value <= 'F') {
        return value - 'A' + 10;
    }
    return -1;
}

static bool target_uart_parse_hex(const char *text, uint8_t *data,
                                  size_t capacity, size_t *data_size)
{
    size_t text_size = strlen(text);
    if (text_size == 0 || (text_size % 2) != 0 || text_size / 2 > capacity) {
        return false;
    }

    for (size_t i = 0; i < text_size; i += 2) {
        int high = target_uart_hex_nibble(text[i]);
        int low = target_uart_hex_nibble(text[i + 1]);
        if (high < 0 || low < 0) {
            return false;
        }
        data[i / 2] = (uint8_t)((high << 4) | low);
    }

    *data_size = text_size / 2;
    return true;
}

static void target_uart_command(char *output, int output_size,
                                int argc, char **argv)
{
    if (argc < 2) {
        snprintf(output, output_size,
                 "target_uart status|baud <rate>|send <hex>|read [timeout_ms]");
        return;
    }

    if (strcmp(argv[1], "status") == 0 && argc == 2) {
        snprintf(output, output_size,
                 "UART2: %lu baud, 8N1, RX=GPIO40, TX=GPIO41",
                 (unsigned long)s_target_uart_baud_rate);
        return;
    }

    if (strcmp(argv[1], "baud") == 0 && argc == 3) {
        uint32_t baud_rate;
        if (!target_uart_parse_uint(argv[2], &baud_rate) || baud_rate == 0) {
            snprintf(output, output_size, "Invalid baud rate");
            return;
        }

        bk_err_t result = bk_uart_set_baud_rate(TARGET_UART_ID, baud_rate);
        if (result != BK_OK) {
            snprintf(output, output_size, "Set baud rate failed: %d", result);
            return;
        }

        s_target_uart_baud_rate = baud_rate;
        snprintf(output, output_size, "UART2 baud rate set to %lu",
                 (unsigned long)baud_rate);
        return;
    }

    if (strcmp(argv[1], "send") == 0 && argc == 3) {
        uint8_t data[TARGET_UART_TX_MAX_SIZE];
        size_t data_size;
        if (!target_uart_parse_hex(argv[2], data, sizeof(data), &data_size)) {
            snprintf(output, output_size,
                     "Invalid hex data (1-%d bytes, no spaces)",
                     TARGET_UART_TX_MAX_SIZE);
            return;
        }

        bk_err_t result = bk_uart_write_bytes(TARGET_UART_ID, data, data_size);
        if (result != BK_OK) {
            snprintf(output, output_size, "UART2 transmit failed: %d", result);
            return;
        }

        snprintf(output, output_size, "Sent %lu bytes",
                 (unsigned long)data_size);
        return;
    }

    if (strcmp(argv[1], "read") == 0 && (argc == 2 || argc == 3)) {
        uint32_t timeout_ms = TARGET_UART_DEFAULT_TIMEOUT_MS;
        if (argc == 3 &&
            (!target_uart_parse_uint(argv[2], &timeout_ms) ||
             timeout_ms > TARGET_UART_MAX_TIMEOUT_MS)) {
            snprintf(output, output_size, "Timeout must be 0-%u ms",
                     TARGET_UART_MAX_TIMEOUT_MS);
            return;
        }

        uint8_t data[TARGET_UART_RX_SIZE];
        int data_size = bk_uart_read_bytes(TARGET_UART_ID, data,
                                           sizeof(data), timeout_ms);
        if (data_size == BK_ERR_UART_RX_TIMEOUT) {
            snprintf(output, output_size, "No data received (timeout)");
            return;
        }
        if (data_size < 0) {
            snprintf(output, output_size, "UART2 receive failed: %d", data_size);
            return;
        }
        if (data_size == 0) {
            snprintf(output, output_size, "No data received");
            return;
        }

        int used = snprintf(output, output_size, "RX %d bytes:", data_size);
        for (int i = 0; i < data_size && used > 0 && used < output_size; ++i) {
            int written = snprintf(output + used, output_size - used,
                                   " %02X", data[i]);
            if (written < 0) {
                return;
            }
            used += written;
        }
        return;
    }

    snprintf(output, output_size,
             "Usage: target_uart status|baud <rate>|send <hex>|read [timeout_ms]");
}

static const struct cli_command s_target_uart_commands[] = {
    {"target_uart", "target_uart status|baud <rate>|send <hex>|read [timeout_ms]",
     target_uart_command},
};

static void target_uart_cleanup(void)
{
    const gpio_id_t target_pins[] = {TARGET_UART_RX_GPIO, TARGET_UART_TX_GPIO};
    for (size_t i = 0; i < sizeof(target_pins) / sizeof(target_pins[0]); ++i) {
        bk_err_t result = gpio_dev_unmap(target_pins[i]);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to release target UART pin GPIO%d: %d\r\n",
                    target_pins[i], result);
        }
    }

    bk_err_t result = bk_uart_deinit(TARGET_UART_ID);
    if (result != BK_OK) {
        BK_LOGE(TAG, "UART2 cleanup failed: %d\r\n", result);
    }

    target_uart_restore_default_pins();
}

bk_err_t target_uart_init(void)
{
    if (bk_uart_is_in_used(TARGET_UART_ID)) {
        BK_LOGE(TAG, "UART2 is already in use\r\n");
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
    };

    bk_err_t result = bk_uart_init(TARGET_UART_ID, &config);
    if (result != BK_OK) {
        BK_LOGE(TAG, "UART2 initialization failed: %d\r\n", result);
        return result;
    }

    result = target_uart_map_pins();
    if (result != BK_OK) {
        target_uart_cleanup();
        return result;
    }

    result = bk_uart_enable_rx_interrupt(TARGET_UART_ID);
    if (result != BK_OK) {
        BK_LOGE(TAG, "UART2 RX interrupt enable failed: %d\r\n", result);
        target_uart_cleanup();
        return result;
    }

    int register_result = cli_register_commands(
        s_target_uart_commands,
        sizeof(s_target_uart_commands) / sizeof(s_target_uart_commands[0]));
    if (register_result != 0) {
        BK_LOGE(TAG, "Unable to register target_uart CLI command: %d\r\n",
                register_result);
        target_uart_cleanup();
        return BK_FAIL;
    }

    BK_LOGI(TAG, "UART2 ready: 115200 8N1, RX=GPIO40, TX=GPIO41\r\n");
    return BK_OK;
}
