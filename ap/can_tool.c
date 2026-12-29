#include "can_tool.h"
#include "battery_monitor.h"
#include "cmsis_dap.h"

#include <components/log.h>
#include <driver/can.h>
#include <driver/can_types.h>

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "can_tool"
#define CAN_DEFAULT_TIMEOUT_MS 1000
#define CAN_MAX_TIMEOUT_MS 60000
#define CAN_RX_HEADER_SIZE 5
#define CAN_MAX_DATA_SIZE 64

static can_bit_rate_e s_can_bit_rate = CAN_BR_1M;
static const char *s_can_bit_rate_name = "1m";

static bool can_tool_parse_uint(const char *text, int base, uint32_t *value)
{
    if (text == NULL || text[0] == '\0' || text[0] == '-' || value == NULL) {
        return false;
    }

    errno = 0;
    char *end = NULL;
    unsigned long parsed = strtoul(text, &end, base);
    if (errno != 0 || end == text || *end != '\0' || parsed > UINT32_MAX) {
        return false;
    }

    *value = (uint32_t)parsed;
    return true;
}

static int can_tool_hex_nibble(char value)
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

static bool can_tool_parse_data(const char *text, uint8_t *data, uint32_t *size)
{
    if (text == NULL || data == NULL || size == NULL) {
        return false;
    }
    if (strcmp(text, "-") == 0) {
        *size = 0;
        return true;
    }

    size_t length = strlen(text);
    if (length == 0 || length > 16 || (length & 1U) != 0) {
        return false;
    }

    for (size_t i = 0; i < length; i += 2) {
        int high = can_tool_hex_nibble(text[i]);
        int low = can_tool_hex_nibble(text[i + 1]);
        if (high < 0 || low < 0) {
            return false;
        }
        data[i / 2] = (uint8_t)((high << 4) | low);
    }

    *size = (uint32_t)(length / 2);
    return true;
}

static bool can_tool_parse_id(const char *text, uint32_t *id)
{
    int base = 10;
    if (text != NULL && text[0] == '0' &&
        (text[1] == 'x' || text[1] == 'X')) {
        base = 16;
    }

    return can_tool_parse_uint(text, base, id);
}

static void can_tool_set_bitrate(char *output, size_t output_size,
                                 const char *name)
{
    static const struct {
        const char *name;
        can_bit_rate_e rate;
    } rates[] = {
        {"125k", CAN_BR_125K},
        {"250k", CAN_BR_250K},
        {"500k", CAN_BR_500K},
        {"800k", CAN_BR_800K},
        {"1m", CAN_BR_1M},
    };

    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        if (strcmp(name, rates[i].name) == 0) {
            bk_err_t result = can_driver_bit_rate_config(rates[i].rate, CAN_BR_4M);
            if (result != BK_OK) {
                snprintf(output, output_size, "CAN bitrate update failed: %d\r\n",
                         result);
                return;
            }

            s_can_bit_rate = rates[i].rate;
            s_can_bit_rate_name = rates[i].name;
            snprintf(output, output_size, "CAN nominal bitrate: %s\r\n",
                     s_can_bit_rate_name);
            return;
        }
    }

    snprintf(output, output_size,
             "Unsupported bitrate. Use 125k|250k|500k|800k|1m\r\n");
}

static void can_tool_send(char *output, size_t output_size, const char *id_text,
                          const char *data_text)
{
    uint32_t id;
    uint32_t data_size;
    uint8_t data[8] = {0};

    if (!can_tool_parse_id(id_text, &id) || id > 0x7FF) {
        snprintf(output, output_size,
                 "Invalid standard CAN ID (expected 0..0x7ff)\r\n");
        return;
    }
    if (!can_tool_parse_data(data_text, data, &data_size)) {
        snprintf(output, output_size,
                 "Invalid data (use up to 8 bytes of hex, or '-' for empty)\r\n");
        return;
    }

    can_frame_s frame = {0};
    frame.tag.fdf = CAN_PROTO_CLASSIC;
    frame.tag.id = id;
    frame.tag.ide = CAN_FORM_STD;
    frame.tag.rtr = CAN_FRAME_DATA;
    frame.tag.brs = CAN_BIT_RATE_SLOW;
    frame.size = data_size;
    frame.data = data;

    bk_err_t result = bk_can_send_ptb(&frame);
    if (result != BK_OK) {
        snprintf(output, output_size, "CAN transmit queue failed: %d\r\n", result);
        return;
    }

    snprintf(output, output_size, "CAN frame queued: id=0x%03lx dlc=%lu\r\n",
             (unsigned long)id, (unsigned long)data_size);
}

static uint32_t can_tool_dlc_to_length(uint8_t dlc)
{
    static const uint8_t fd_lengths[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64,
    };
    return fd_lengths[dlc & 0x0F];
}

static void can_tool_receive(char *output, size_t output_size,
                             uint32_t timeout_ms)
{
    uint8_t header[CAN_RX_HEADER_SIZE];
    uint8_t data[CAN_MAX_DATA_SIZE];
    uint32_t received = 0;

    bk_err_t result = bk_can_receive(header, sizeof(header), &received, timeout_ms);
    if (result != BK_OK) {
        snprintf(output, output_size, "CAN receive failed: %d\r\n", result);
        return;
    }
    if (received != sizeof(header)) {
        snprintf(output, output_size,
                 "CAN receive returned an incomplete frame header\r\n");
        return;
    }

    uint32_t data_size = can_tool_dlc_to_length(header[0]);
    uint32_t id = (uint32_t)header[1]
                | ((uint32_t)header[2] << 8)
                | ((uint32_t)header[3] << 16)
                | ((uint32_t)header[4] << 24);

    if (data_size > 0) {
        received = 0;
        result = bk_can_receive(data, data_size, &received, timeout_ms);
        if (result != BK_OK || received != data_size) {
            snprintf(output, output_size,
                     "CAN payload receive failed: %d (%lu/%lu bytes)\r\n",
                     result, (unsigned long)received, (unsigned long)data_size);
            return;
        }
    }

    int written = snprintf(output, output_size,
                           "CAN RX id=0x%08lx dlc=%u data=",
                           (unsigned long)id, header[0] & 0x0F);
    if (written < 0 || (size_t)written >= output_size) {
        return;
    }

    size_t offset = (size_t)written;
    for (uint32_t i = 0; i < data_size && offset < (size_t)output_size; ++i) {
        written = snprintf(output + offset, (size_t)output_size - offset,
                           "%s%02X", i == 0 ? "" : " ", data[i]);
        if (written < 0 || (size_t)written >= (size_t)output_size - offset) {
            return;
        }
        offset += (size_t)written;
    }

    if (offset < (size_t)output_size) {
        snprintf(output + offset, (size_t)output_size - offset, "\r\n");
    }
}

void can_tool_process_command(char *command, char *response,
                              size_t response_size)
{
    if (command == NULL || response == NULL || response_size == 0) {
        return;
    }

    char *argv[5];
    int argc = 0;
    char *save_pointer = NULL;
    for (char *token = strtok_r(command, " \t", &save_pointer);
         token != NULL;
         token = strtok_r(NULL, " \t", &save_pointer)) {
        if (argc >= (int)(sizeof(argv) / sizeof(argv[0]))) {
            snprintf(response, response_size, "Too many command arguments\r\n");
            return;
        }
        argv[argc++] = token;
    }

    if (argc == 2 && strcmp(argv[0], "can") == 0 &&
        strcmp(argv[1], "status") == 0) {
        snprintf(response, response_size,
                 "CAN ready: nominal bitrate=%s, TX=P44 RX=P45 STBY=P46\r\n",
                 s_can_bit_rate_name);
        return;
    }

    if (argc == 3 && strcmp(argv[0], "can") == 0 &&
        strcmp(argv[1], "bitrate") == 0) {
        can_tool_set_bitrate(response, response_size, argv[2]);
        return;
    }

    if (argc == 4 && strcmp(argv[0], "can") == 0 &&
        strcmp(argv[1], "send") == 0) {
        can_tool_send(response, response_size, argv[2], argv[3]);
        return;
    }

    if ((argc == 2 || argc == 3) && strcmp(argv[0], "can") == 0 &&
        strcmp(argv[1], "read") == 0) {
        uint32_t timeout_ms = CAN_DEFAULT_TIMEOUT_MS;
        if (argc == 3 &&
            (!can_tool_parse_uint(argv[2], 10, &timeout_ms) ||
             timeout_ms == 0 || timeout_ms > CAN_MAX_TIMEOUT_MS)) {
            snprintf(response, response_size,
                     "Invalid timeout (expected 1..%u ms)\r\n",
                     CAN_MAX_TIMEOUT_MS);
            return;
        }
        can_tool_receive(response, response_size, timeout_ms);
        return;
    }

    if (argc == 2 && strcmp(argv[0], "dap") == 0 &&
        strcmp(argv[1], "stat") == 0) {
        cmsis_dap_debug_report(response, response_size);
        return;
    }

    if (argc == 2 && strcmp(argv[0], "dap") == 0 &&
        strcmp(argv[1], "hist") == 0) {
        cmsis_dap_debug_history(response, response_size);
        return;
    }

    if (argc >= 1 && strcmp(argv[0], "battery") == 0) {
        char line[160];
        if (argc == 1 ||
            (argc == 2 && strcmp(argv[1], "status") == 0)) {
            battery_monitor_format_status(line, sizeof(line));
        } else if (argc == 2 && strcmp(argv[1], "voltage") == 0) {
            battery_monitor_format_battery(line, sizeof(line));
        } else if (argc == 2 && strcmp(argv[1], "temp") == 0) {
            battery_monitor_format_temperature(line, sizeof(line));
        } else {
            snprintf(response, response_size,
                     "Usage: battery status|voltage|temp\r\n");
            return;
        }
        snprintf(response, response_size, "%s\r\n", line);
        return;
    }

    if (argc == 1 && strcmp(argv[0], "temp") == 0) {
        char line[80];
        battery_monitor_format_temperature(line, sizeof(line));
        snprintf(response, response_size, "%s\r\n", line);
        return;
    }

    snprintf(response, response_size,
             "Usage: can status|bitrate <125k|250k|500k|800k|1m>|send <id> <hex|->|read [timeout_ms]|dap stat|dap hist|battery|temp\r\n");
}

bk_err_t can_tool_init(void)
{
    bk_err_t result = bk_can_driver_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "CAN driver initialization failed: %d\r\n", result);
        return result;
    }

    BK_LOGI(TAG, "CAN controller initialized: P44 TX, P45 RX, P46 standby\r\n");
    return BK_OK;
}
