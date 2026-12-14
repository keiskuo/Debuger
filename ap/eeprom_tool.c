#include <bk_private/bk_cli.h>
#include <components/log.h>
#include <driver/i2c.h>
#include <os/os.h>

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "eeprom_tool.h"

#define TAG "eeprom_tool"

#define EEPROM_I2C_ID I2C_ID_1
#define EEPROM_DEVICE_ADDRESS 0x50
#define EEPROM_CAPACITY_BYTES 8192U
#define EEPROM_PAGE_SIZE_BYTES 32U
#define EEPROM_MAX_TRANSFER_BYTES 64U
#define EEPROM_I2C_TIMEOUT_MS 100U
#define EEPROM_WRITE_CYCLE_MS 10U

static bool eeprom_parse_uint(const char *text, uint32_t *value)
{
    if (text == NULL || text[0] == '\0' || text[0] == '-' || value == NULL) {
        return false;
    }

    errno = 0;
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, 0);
    if (errno != 0 || end == text || *end != '\0' || parsed > UINT32_MAX) {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

static int eeprom_hex_nibble(char value)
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

static bool eeprom_parse_hex(const char *text, uint8_t *data,
                             size_t capacity, size_t *data_size)
{
    if (text == NULL || data == NULL || data_size == NULL) {
        return false;
    }

    size_t text_size = strlen(text);
    if (text_size == 0 || (text_size % 2) != 0 ||
        text_size / 2 > capacity) {
        return false;
    }

    for (size_t i = 0; i < text_size; i += 2) {
        int high = eeprom_hex_nibble(text[i]);
        int low = eeprom_hex_nibble(text[i + 1]);
        if (high < 0 || low < 0) {
            return false;
        }
        data[i / 2] = (uint8_t)((high << 4) | low);
    }

    *data_size = text_size / 2;
    return true;
}

static bk_err_t eeprom_read(uint32_t address, uint8_t *data, uint32_t size)
{
    i2c_mem_param_t mem_param = {
        .dev_addr = EEPROM_DEVICE_ADDRESS,
        .mem_addr = address,
        .mem_addr_size = I2C_MEM_ADDR_SIZE_16BIT,
        .data = data,
        .data_size = size,
        .timeout_ms = EEPROM_I2C_TIMEOUT_MS,
    };

    return bk_i2c_memory_read(EEPROM_I2C_ID, &mem_param);
}

static bk_err_t eeprom_write(uint32_t address, uint8_t *data, size_t size)
{
    size_t offset = 0;
    while (offset < size) {
        uint32_t current_address = address + (uint32_t)offset;
        size_t page_remaining =
            EEPROM_PAGE_SIZE_BYTES - (current_address % EEPROM_PAGE_SIZE_BYTES);
        size_t chunk_size = size - offset;
        if (chunk_size > page_remaining) {
            chunk_size = page_remaining;
        }

        i2c_mem_param_t mem_param = {
            .dev_addr = EEPROM_DEVICE_ADDRESS,
            .mem_addr = current_address,
            .mem_addr_size = I2C_MEM_ADDR_SIZE_16BIT,
            .data = data + offset,
            .data_size = (uint32_t)chunk_size,
            .timeout_ms = EEPROM_I2C_TIMEOUT_MS,
        };

        bk_err_t result = bk_i2c_memory_write(EEPROM_I2C_ID, &mem_param);
        if (result != BK_OK) {
            return result;
        }

        result = rtos_delay_milliseconds(EEPROM_WRITE_CYCLE_MS);
        if (result != BK_OK) {
            return result;
        }
        offset += chunk_size;
    }

    return BK_OK;
}

static void eeprom_command(char *output, int output_size, int argc, char **argv)
{
    if (output == NULL || output_size <= 0) {
        return;
    }

    if (argc == 2 && strcmp(argv[1], "info") == 0) {
        snprintf(output, output_size,
                 "AT24C64: %u bytes, page %u, I2C1 @0x%02X, 100 kHz",
                 EEPROM_CAPACITY_BYTES, EEPROM_PAGE_SIZE_BYTES,
                 EEPROM_DEVICE_ADDRESS);
        return;
    }

    if (argc == 4 && strcmp(argv[1], "read") == 0) {
        uint32_t address;
        uint32_t size;
        if (!eeprom_parse_uint(argv[2], &address) ||
            !eeprom_parse_uint(argv[3], &size) ||
            size == 0 || size > EEPROM_MAX_TRANSFER_BYTES ||
            address >= EEPROM_CAPACITY_BYTES ||
            size > EEPROM_CAPACITY_BYTES - address) {
            snprintf(output, output_size,
                     "Invalid range (address 0-%u, length 1-%u)",
                     EEPROM_CAPACITY_BYTES - 1, EEPROM_MAX_TRANSFER_BYTES);
            return;
        }

        uint8_t data[EEPROM_MAX_TRANSFER_BYTES];
        bk_err_t result = eeprom_read(address, data, size);
        if (result != BK_OK) {
            snprintf(output, output_size, "EEPROM read failed: %d", result);
            return;
        }

        int used = snprintf(output, output_size, "EEPROM 0x%04lX:",
                            (unsigned long)address);
        for (uint32_t i = 0; i < size && used > 0 && used < output_size; ++i) {
            int written = snprintf(output + used, output_size - used,
                                   " %02X", data[i]);
            if (written < 0) {
                return;
            }
            used += written;
        }
        return;
    }

    if (argc == 4 && strcmp(argv[1], "write") == 0) {
        uint32_t address;
        uint8_t data[EEPROM_MAX_TRANSFER_BYTES];
        size_t size;
        if (!eeprom_parse_uint(argv[2], &address) ||
            !eeprom_parse_hex(argv[3], data, sizeof(data), &size) ||
            address >= EEPROM_CAPACITY_BYTES ||
            size > EEPROM_CAPACITY_BYTES - address) {
            snprintf(output, output_size,
                     "Invalid write (address 0-%u, 1-%u bytes of hex)",
                     EEPROM_CAPACITY_BYTES - 1, EEPROM_MAX_TRANSFER_BYTES);
            return;
        }

        bk_err_t result = eeprom_write(address, data, size);
        if (result != BK_OK) {
            snprintf(output, output_size, "EEPROM write failed: %d", result);
            return;
        }

        snprintf(output, output_size, "Wrote %lu bytes at 0x%04lX",
                 (unsigned long)size, (unsigned long)address);
        return;
    }

    snprintf(output, output_size,
             "Usage: eeprom info|read <address> <length>|write <address> <hex>");
}

static const struct cli_command s_eeprom_commands[] = {
    {"eeprom", "eeprom info|read <address> <length>|write <address> <hex>",
     eeprom_command},
};

bk_err_t eeprom_tool_init(void)
{
    bk_err_t result = bk_i2c_driver_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "I2C driver initialization failed: %d\r\n", result);
        return result;
    }

    const i2c_config_t config = {
        .baud_rate = I2C_BAUD_RATE_100KHZ,
        .addr_mode = I2C_ADDR_MODE_7BIT,
        .slave_addr = EEPROM_DEVICE_ADDRESS,
    };
    result = bk_i2c_init(EEPROM_I2C_ID, &config);
    if (result != BK_OK) {
        BK_LOGE(TAG, "I2C1 initialization failed: %d\r\n", result);
        return result;
    }

    int register_result = cli_register_commands(
        s_eeprom_commands,
        sizeof(s_eeprom_commands) / sizeof(s_eeprom_commands[0]));
    if (register_result != 0) {
        BK_LOGE(TAG, "Unable to register EEPROM CLI command: %d\r\n",
                register_result);
        result = bk_i2c_deinit(EEPROM_I2C_ID);
        if (result != BK_OK) {
            BK_LOGE(TAG, "I2C1 cleanup failed: %d\r\n", result);
        }
        return BK_FAIL;
    }

    BK_LOGI(TAG, "AT24C64 ready: I2C1, address 0x%02X, 8192 bytes\r\n",
            EEPROM_DEVICE_ADDRESS);
    return BK_OK;
}
