#include "cmsis_dap.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <os/os.h>

#include "arch_delay.h"
#include "swd_probe.h"
#include "swo_capture.h"

#define DAP_OK 0x00
#define DAP_ERROR 0xff
#define DAP_INFO 0x00
#define DAP_HOST_STATUS 0x01
#define DAP_CONNECT 0x02
#define DAP_DISCONNECT 0x03
#define DAP_TRANSFER_CONFIGURE 0x04
#define DAP_TRANSFER 0x05
#define DAP_TRANSFER_BLOCK 0x06
#define DAP_TRANSFER_ABORT 0x07
#define DAP_WRITE_ABORT 0x08
#define DAP_DELAY 0x09
#define DAP_RESET_TARGET 0x0a
#define DAP_SWJ_PINS 0x10
#define DAP_SWJ_CLOCK 0x11
#define DAP_SWJ_SEQUENCE 0x12
#define DAP_SWD_CONFIGURE 0x13
#define DAP_SWD_SEQUENCE 0x1d
#define DAP_SWO_TRANSPORT 0x17
#define DAP_SWO_MODE 0x18
#define DAP_SWO_BAUDRATE 0x19
#define DAP_SWO_CONTROL 0x1a
#define DAP_SWO_STATUS 0x1b
#define DAP_SWO_DATA 0x1c

#define DAP_TRANSFER_OK 0x01
#define DAP_TRANSFER_WAIT 0x02
#define DAP_TRANSFER_FAULT 0x04
#define DAP_TRANSFER_NO_ACK 0x07
#define DAP_TRANSFER_ERROR 0x08
#define DAP_TRANSFER_MISMATCH 0x10

#define DAP_DP_RDBUFF_READ 0x0e
#define DAP_CMD_HISTORY_LEN 16

static bool s_connected;
static uint8_t s_idle_cycles;
static uint16_t s_wait_retry = 100;
static uint16_t s_match_retry;
static uint32_t s_match_mask;
static uint8_t s_swo_transport;
static uint8_t s_swo_mode;

static uint16_t s_dap_total_packets;
static uint16_t s_dap_info_packets;
static uint16_t s_dap_connect_packets;
static uint16_t s_dap_swj_pins_packets;
static uint16_t s_dap_swclk_packets;
static uint16_t s_dap_swj_sequence_packets;
static uint16_t s_dap_swd_sequence_packets;
static uint16_t s_dap_transfer_packets;
static uint16_t s_dap_transfer_block_packets;
static uint16_t s_dap_transfer_config_packets;
static uint16_t s_dap_swd_config_packets;
static uint16_t s_match_value_ops;
static uint16_t s_match_mask_ops;
static uint8_t s_last_connect_port;
static uint32_t s_last_swclk_hz;
static uint8_t s_last_swd_config;
static uint8_t s_last_dap_command;
static uint8_t s_last_dap_packet[8];
static uint8_t s_cmd_history[DAP_CMD_HISTORY_LEN];
static uint8_t s_cmd_history_index;
static uint8_t s_cmd_history_count;
static uint16_t s_swd_ack_counts[4];
static uint8_t s_last_swd_ack = 0xff;
static uint8_t s_last_swd_request;
static uint32_t s_last_swd_data;

static uint16_t dap_read_u16(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t dap_read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void dap_write_u32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static uint8_t dap_ack_status(uint8_t ack)
{
    switch (ack) {
    case SWD_PROBE_ACK_OK:
        return DAP_TRANSFER_OK;
    case SWD_PROBE_ACK_WAIT:
        return DAP_TRANSFER_WAIT;
    case SWD_PROBE_ACK_FAULT:
        return DAP_TRANSFER_FAULT;
    case SWD_PROBE_ACK_ERROR:
        return DAP_TRANSFER_ERROR;
    default:
        return DAP_TRANSFER_NO_ACK;
    }
}

static bk_err_t dap_transfer_with_retry(uint8_t request, uint32_t write_data,
                                        uint32_t *read_data, uint8_t *status)
{
    for (uint32_t retry = 0; retry <= s_wait_retry; ++retry) {
        uint8_t ack = SWD_PROBE_ACK_ERROR;
        s_last_swd_request = request;
        bk_err_t result = swd_probe_transfer(request, write_data, read_data,
                                             &ack);
        if (result != BK_OK) {
            *status = DAP_TRANSFER_ERROR;
            s_last_swd_ack = 0xff;
            s_swd_ack_counts[3]++;
            return result;
        }

        *status = dap_ack_status(ack);
        s_last_swd_ack = ack;
        if (*status == DAP_TRANSFER_OK) {
            s_swd_ack_counts[0]++;
        } else if (*status == DAP_TRANSFER_WAIT) {
            s_swd_ack_counts[1]++;
        } else if (*status == DAP_TRANSFER_FAULT) {
            s_swd_ack_counts[2]++;
        } else {
            s_swd_ack_counts[3]++;
        }
        if (*status == DAP_TRANSFER_OK && (request & 0x02U) != 0 &&
            read_data != NULL) {
            s_last_swd_data = *read_data;
        }
        if (ack != SWD_PROBE_ACK_WAIT) {
            if (ack == SWD_PROBE_ACK_OK && s_idle_cycles != 0) {
                result = swd_probe_idle_cycles(s_idle_cycles);
                if (result != BK_OK) {
                    *status = DAP_TRANSFER_ERROR;
                    return result;
                }
            }
            return BK_OK;
        }

        if (retry < s_wait_retry && s_idle_cycles != 0) {
            result = swd_probe_idle_cycles(s_idle_cycles);
            if (result != BK_OK) {
                *status = DAP_TRANSFER_ERROR;
                return result;
            }
        }
    }

    return BK_OK;
}

static uint8_t dap_swd_xfer(uint8_t request, uint32_t write_data,
                            uint32_t *read_data)
{
    uint8_t status = DAP_TRANSFER_ERROR;
    bk_err_t result = dap_transfer_with_retry(request, write_data,
                                              read_data, &status);
    return result == BK_OK ? status : (uint8_t)DAP_TRANSFER_ERROR;
}

static void dap_info(const uint8_t *request, size_t request_length,
                     uint8_t *response)
{
    static const char vendor[] = "Practical PI";
    static const char product[] = "DAPLINK CMSIS-DAP";
    static const char serial[] = "D000-0001";
    static const char version[] = "1.0";
    static const uint8_t packet_count = 1;
    static const uint8_t packet_size[2] = {CMSIS_DAP_PACKET_SIZE, 0};

    uint8_t capabilities = 0x01;
    if (swo_capture_is_available()) {
        capabilities |= 1U << 2;
    }

    const char *text = NULL;
    uint8_t integer[2] = {0};
    uint8_t length = 0;

    response[0] = DAP_INFO;
    response[1] = 0;
    if (request_length < 2) {
        return;
    }

    switch (request[1]) {
    case 0x01:
        text = vendor;
        break;
    case 0x02:
        text = product;
        break;
    case 0x03:
        text = serial;
        break;
    case 0x04:
        text = version;
        break;
    case 0xf0:
        integer[0] = capabilities;
        length = 1;
        break;
    case 0xfe:
        integer[0] = packet_count;
        length = 1;
        break;
    case 0xff:
        integer[0] = packet_size[0];
        integer[1] = packet_size[1];
        length = 2;
        break;
    default:
        break;
    }

    if (text != NULL) {
        size_t text_length = strlen(text) + 1;
        if (text_length > CMSIS_DAP_PACKET_SIZE - 2) {
            text_length = CMSIS_DAP_PACKET_SIZE - 2;
        }
        response[1] = (uint8_t)text_length;
        memcpy(&response[2], text, text_length);
    } else if (length != 0) {
        response[1] = length;
        memcpy(&response[2], integer, length);
    }
}

static void dap_transfer(const uint8_t *request, size_t request_length,
                         uint8_t *response)
{
    response[0] = DAP_TRANSFER;
    response[1] = 0;
    response[2] = 0;
    if (request_length < 3 || !s_connected) {
        response[2] = DAP_TRANSFER_ERROR;
        return;
    }

    uint8_t transfer_count = request[2];
    size_t request_offset = 3;
    size_t response_offset = 3;
    uint8_t response_count = 0;
    uint8_t response_value = 0;
    bool post_read = false;
    bool check_write = false;

    for (; transfer_count != 0; --transfer_count) {
        if (request_offset >= request_length) {
            response_value = DAP_TRANSFER_ERROR;
            break;
        }

        uint8_t request_value = request[request_offset++];
        if ((request_value & 0x80U) != 0) {
            response_value = DAP_TRANSFER_ERROR;
            break;
        }

        if ((request_value & 0x02U) != 0) {
            /* Read register. */
            if (post_read) {
                uint32_t data = 0;
                if ((request_value & (0x01U | 0x10U)) == 0x01U) {
                    /* Read previous AP data and post the next AP read. */
                    response_value = dap_swd_xfer(request_value, 0, &data);
                    if (response_value != DAP_TRANSFER_OK) {
                        break;
                    }
                } else {
                    response_value = dap_swd_xfer(DAP_DP_RDBUFF_READ, 0,
                                                  &data);
                    if (response_value != DAP_TRANSFER_OK) {
                        break;
                    }
                    post_read = false;
                }
                if (response_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
                    response_value = DAP_TRANSFER_ERROR;
                    break;
                }
                dap_write_u32(&response[response_offset], data);
                response_offset += 4;
            }

            if ((request_value & 0x10U) != 0) {
                /* Read with value match. */
                s_match_value_ops++;
                if (request_offset + 4 > request_length) {
                    response_value = DAP_TRANSFER_ERROR;
                    break;
                }
                uint32_t match_value = dap_read_u32(&request[request_offset]);
                request_offset += 4;
                uint32_t match_retry = s_match_retry;
                uint32_t data = 0;
                if ((request_value & 0x01U) != 0) {
                    response_value = dap_swd_xfer(request_value, 0, NULL);
                    if (response_value != DAP_TRANSFER_OK) {
                        break;
                    }
                }
                do {
                    response_value = dap_swd_xfer(request_value, 0, &data);
                    if (response_value != DAP_TRANSFER_OK) {
                        break;
                    }
                } while (((data & s_match_mask) != match_value) &&
                         match_retry-- != 0);
                if (response_value != DAP_TRANSFER_OK) {
                    break;
                }
                if ((data & s_match_mask) != match_value) {
                    response_value |= DAP_TRANSFER_MISMATCH;
                    break;
                }
            } else if ((request_value & 0x01U) != 0) {
                if (!post_read) {
                    response_value = dap_swd_xfer(request_value, 0, NULL);
                    if (response_value != DAP_TRANSFER_OK) {
                        break;
                    }
                    post_read = true;
                }
            } else {
                uint32_t data = 0;
                response_value = dap_swd_xfer(request_value, 0, &data);
                if (response_value != DAP_TRANSFER_OK) {
                    break;
                }
                if (response_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
                    response_value = DAP_TRANSFER_ERROR;
                    break;
                }
                dap_write_u32(&response[response_offset], data);
                response_offset += 4;
            }
            check_write = false;
        } else {
            /* Write register or write match mask. */
            if (post_read) {
                uint32_t data = 0;
                response_value = dap_swd_xfer(DAP_DP_RDBUFF_READ, 0, &data);
                if (response_value != DAP_TRANSFER_OK) {
                    break;
                }
                if (response_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
                    response_value = DAP_TRANSFER_ERROR;
                    break;
                }
                dap_write_u32(&response[response_offset], data);
                response_offset += 4;
                post_read = false;
            }
            if (request_offset + 4 > request_length) {
                response_value = DAP_TRANSFER_ERROR;
                break;
            }
            uint32_t data = dap_read_u32(&request[request_offset]);
            request_offset += 4;
            if ((request_value & 0x20U) != 0) {
                s_match_mask_ops++;
                s_match_mask = data;
                response_value = DAP_TRANSFER_OK;
            } else {
                response_value = dap_swd_xfer(request_value, data, NULL);
                if (response_value != DAP_TRANSFER_OK) {
                    break;
                }
                check_write = true;
            }
        }
        response_count++;
    }

    if (response_value == DAP_TRANSFER_OK) {
        if (post_read) {
            uint32_t data = 0;
            response_value = dap_swd_xfer(DAP_DP_RDBUFF_READ, 0, &data);
            if (response_value == DAP_TRANSFER_OK) {
                if (response_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
                    response_value = DAP_TRANSFER_ERROR;
                } else {
                    dap_write_u32(&response[response_offset], data);
                    response_offset += 4;
                }
            }
        } else if (check_write) {
            response_value = dap_swd_xfer(DAP_DP_RDBUFF_READ, 0, NULL);
        }
    }

    response[1] = response_count;
    response[2] = response_value;
}

static void dap_transfer_block(const uint8_t *request, size_t request_length,
                               uint8_t *response)
{
    response[0] = DAP_TRANSFER_BLOCK;
    response[1] = 0;
    response[2] = 0;
    response[3] = 0;
    if (request_length < 5 || !s_connected ||
        (request[4] & 0xf0U) != 0) {
        response[3] = DAP_TRANSFER_ERROR;
        return;
    }

    uint16_t transfer_count = dap_read_u16(&request[2]);
    uint8_t transfer_request = request[4];
    bool is_read = (transfer_request & 0x02U) != 0;
    size_t input_offset = 5;
    size_t output_offset = 4;
    uint16_t response_count = 0;
    uint8_t response_value = DAP_TRANSFER_OK;

    if (transfer_count == 0) {
        response[3] = DAP_TRANSFER_OK;
        return;
    }

    if (is_read) {
        if ((transfer_request & 0x01U) != 0) {
            response_value = dap_swd_xfer(transfer_request, 0, NULL);
            if (response_value != DAP_TRANSFER_OK) {
                goto end;
            }
        }
        for (uint16_t index = 0; index < transfer_count; ++index) {
            uint8_t current_request = transfer_request;
            if (index == (uint16_t)(transfer_count - 1U) &&
                (transfer_request & 0x01U) != 0) {
                current_request = DAP_DP_RDBUFF_READ;
            }
            uint32_t read_data = 0;
            response_value = dap_swd_xfer(current_request, 0, &read_data);
            if (response_value != DAP_TRANSFER_OK) {
                goto end;
            }
            if (output_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
                response_value = DAP_TRANSFER_ERROR;
                goto end;
            }
            dap_write_u32(&response[output_offset], read_data);
            output_offset += 4;
            response_count++;
        }
    } else {
        for (uint16_t index = 0; index < transfer_count; ++index) {
            if (input_offset + 4 > request_length) {
                response_value = DAP_TRANSFER_ERROR;
                goto end;
            }
            uint32_t write_data = dap_read_u32(&request[input_offset]);
            input_offset += 4;
            response_value = dap_swd_xfer(transfer_request, write_data, NULL);
            if (response_value != DAP_TRANSFER_OK) {
                goto end;
            }
            response_count++;
        }
        /* Make sure the last posted write has completed. */
        response_value = dap_swd_xfer(DAP_DP_RDBUFF_READ, 0, NULL);
    }

end:
    response[1] = (uint8_t)(response_count & 0xffU);
    response[2] = (uint8_t)((response_count >> 8) & 0xffU);
    response[3] = response_value;
}

void cmsis_dap_process_packet(const uint8_t *request, size_t request_length,
                              uint8_t response[CMSIS_DAP_PACKET_SIZE])
{
    memset(response, 0, CMSIS_DAP_PACKET_SIZE);
    if (request == NULL || request_length == 0) {
        response[0] = 0xff;
        return;
    }

    s_dap_total_packets++;
    s_last_dap_command = request[0];
    for (size_t i = 0;
         i < sizeof(s_last_dap_packet) && i < request_length; ++i) {
        s_last_dap_packet[i] = request[i];
    }
    s_cmd_history[s_cmd_history_index] = request[0];
    s_cmd_history_index =
        (uint8_t)((s_cmd_history_index + 1U) % DAP_CMD_HISTORY_LEN);
    if (s_cmd_history_count < DAP_CMD_HISTORY_LEN) {
        s_cmd_history_count++;
    }

    switch (request[0]) {
    case DAP_INFO:
        s_dap_info_packets++;
        dap_info(request, request_length, response);
        break;

    case DAP_HOST_STATUS:
        response[0] = DAP_HOST_STATUS;
        response[1] = 0;
        break;

    case DAP_CONNECT:
        s_dap_connect_packets++;
        if (request_length >= 2) {
            s_last_connect_port = request[1];
        }
        response[0] = DAP_CONNECT;
        response[1] = 0;
        if (request_length >= 2 &&
            (request[1] == 0 || request[1] == 1)) {
            if (swd_probe_connect() == BK_OK) {
                s_connected = true;
                response[1] = 1;
            }
        }
        break;

    case DAP_DISCONNECT:
        s_connected = false;
        response[0] = DAP_DISCONNECT;
        response[1] = swo_capture_stop() == BK_OK ? DAP_OK : DAP_ERROR;
        s_swo_transport = 0;
        s_swo_mode = 0;
        break;

    case DAP_TRANSFER_CONFIGURE:
        s_dap_transfer_config_packets++;
        response[0] = DAP_TRANSFER_CONFIGURE;
        response[1] = DAP_OK;
        if (request_length < 6) {
            response[1] = DAP_ERROR;
            break;
        }
        s_idle_cycles = request[1];
        s_wait_retry = dap_read_u16(&request[2]);
        s_match_retry = dap_read_u16(&request[4]);
        break;

    case DAP_TRANSFER:
        s_dap_transfer_packets++;
        dap_transfer(request, request_length, response);
        break;

    case DAP_TRANSFER_BLOCK:
        s_dap_transfer_block_packets++;
        dap_transfer_block(request, request_length, response);
        break;

    case DAP_TRANSFER_ABORT:
        response[0] = DAP_TRANSFER_ABORT;
        response[1] = DAP_OK;
        break;

    case DAP_WRITE_ABORT:
        response[0] = DAP_WRITE_ABORT;
        response[1] = DAP_ERROR;
        if (request_length >= 6 && request[1] == 0 && s_connected) {
            uint8_t status = DAP_TRANSFER_ERROR;
            uint32_t abort_data = dap_read_u32(&request[2]);
            if (dap_transfer_with_retry(0, abort_data, NULL, &status) == BK_OK &&
                status == DAP_TRANSFER_OK) {
                response[1] = DAP_OK;
            }
        }
        break;

    case DAP_DELAY:
        response[0] = DAP_DELAY;
        response[1] = DAP_ERROR;
        if (request_length >= 3 &&
            rtos_delay_milliseconds(dap_read_u16(&request[1])) == BK_OK) {
            response[1] = DAP_OK;
        }
        break;

    case DAP_RESET_TARGET:
        response[0] = DAP_RESET_TARGET;
        response[2] = swd_probe_reset_target() == BK_OK ? 1 : 0;
        response[1] = response[2] != 0 ? DAP_OK : DAP_ERROR;
        break;

    case DAP_SWJ_PINS:
        s_dap_swj_pins_packets++;
        response[0] = DAP_SWJ_PINS;
        if (request_length < 7 ||
            swd_probe_set_pins(request[1], request[2]) != BK_OK) {
            response[1] = 0;
            break;
        }
        {
            uint32_t wait_us = dap_read_u32(&request[3]);
            if (wait_us > 1000000U) {
                wait_us = 1000000U;
            }
            if (wait_us != 0) {
                arch_delay_us(wait_us);
            }
        }
        response[1] = swd_probe_get_pins();
        break;

    case DAP_SWJ_CLOCK:
        s_dap_swclk_packets++;
        if (request_length >= 5) {
            s_last_swclk_hz = dap_read_u32(&request[1]);
        }
        response[0] = DAP_SWJ_CLOCK;
        response[1] = request_length >= 5 &&
                              swd_probe_set_clock(dap_read_u32(&request[1])) == BK_OK
                          ? DAP_OK
                          : DAP_ERROR;
        break;

    case DAP_SWJ_SEQUENCE:
        s_dap_swj_sequence_packets++;
        response[0] = DAP_SWJ_SEQUENCE;
        response[1] = DAP_ERROR;
        if (request_length >= 2) {
            uint16_t bit_count = request[1] == 0 ? 256 : request[1];
            size_t byte_count = (bit_count + 7) / 8;
            if (request_length >= 2 + byte_count &&
                swd_probe_sequence(&request[2], bit_count) == BK_OK) {
                response[1] = DAP_OK;
            }
        }
        break;

    case DAP_SWD_CONFIGURE:
        s_dap_swd_config_packets++;
        if (request_length >= 2) {
            s_last_swd_config = request[1];
        }
        response[0] = DAP_SWD_CONFIGURE;
        response[1] = DAP_ERROR;
        if (request_length >= 2 && (request[1] & 0xf8U) == 0) {
            uint8_t turnaround_cycles = (request[1] & 0x03U) + 1U;
            bool data_phase = (request[1] & 0x04U) != 0;
            if (swd_probe_set_turnaround(turnaround_cycles) == BK_OK &&
                swd_probe_set_data_phase(data_phase) == BK_OK) {
                response[1] = DAP_OK;
            }
        }
        break;

    case DAP_SWD_SEQUENCE: {
        s_dap_swd_sequence_packets++;
        uint8_t status = DAP_ERROR;
        uint32_t response_length = 2;
        if (request_length >= 2) {
            size_t offset = 2;
            uint8_t sequence_count = request[1];
            status = DAP_OK;
            for (uint8_t sequence = 0;
                 sequence < sequence_count; ++sequence) {
                if (offset >= request_length) {
                    status = DAP_ERROR;
                    break;
                }
                uint8_t sequence_info = request[offset++];
                uint16_t bit_count = sequence_info & 0x3fU;
                if (bit_count == 0) {
                    bit_count = 64;
                }
                uint32_t byte_count = (bit_count + 7U) / 8U;
                if ((sequence_info & 0x80U) != 0) {
                    if (response_length + byte_count >
                        CMSIS_DAP_PACKET_SIZE) {
                        status = DAP_ERROR;
                        break;
                    }
                    if (swd_probe_sequence_read(
                            &response[response_length], bit_count) != BK_OK) {
                        status = DAP_ERROR;
                        break;
                    }
                    response_length += byte_count;
                } else {
                    if (offset + byte_count > request_length) {
                        status = DAP_ERROR;
                        break;
                    }
                    if (swd_probe_sequence(&request[offset],
                                           bit_count) != BK_OK) {
                        status = DAP_ERROR;
                        break;
                    }
                    offset += byte_count;
                }
            }
        }
        response[0] = DAP_SWD_SEQUENCE;
        response[1] = status;
        break;
    }

    case DAP_SWO_TRANSPORT:
        response[0] = DAP_SWO_TRANSPORT;
        response[1] = DAP_ERROR;
        if (request_length >= 2) {
            if (request[1] == 0) {
                if (!swo_capture_is_available() ||
                    swo_capture_stop() == BK_OK) {
                    s_swo_transport = 0;
                    response[1] = DAP_OK;
                }
            } else if (request[1] == 1 && swo_capture_is_available()) {
                s_swo_transport = 1;
                response[1] = DAP_OK;
            }
        }
        break;

    case DAP_SWO_MODE:
        response[0] = DAP_SWO_MODE;
        response[1] = DAP_ERROR;
        if (request_length >= 2) {
            if (request[1] == 0) {
                if (!swo_capture_is_available() ||
                    swo_capture_stop() == BK_OK) {
                    s_swo_mode = 0;
                    response[1] = DAP_OK;
                }
            } else if (request[1] == 1 && swo_capture_is_available()) {
                s_swo_mode = 1;
                response[1] = DAP_OK;
            }
        }
        break;

    case DAP_SWO_BAUDRATE:
        response[0] = DAP_SWO_BAUDRATE;
        if (request_length >= 5) {
            uint32_t actual_baudrate = 0;
            if (swo_capture_set_baudrate(dap_read_u32(&request[1]),
                                         &actual_baudrate) == BK_OK) {
                dap_write_u32(&response[1], actual_baudrate);
            }
        }
        break;

    case DAP_SWO_CONTROL:
        response[0] = DAP_SWO_CONTROL;
        response[1] = DAP_ERROR;
        if (request_length >= 2) {
            if (request[1] == 0) {
                response[1] = swo_capture_stop() == BK_OK ? DAP_OK : DAP_ERROR;
            } else if (request[1] == 1 && s_swo_transport == 1 &&
                       s_swo_mode == 1) {
                response[1] = swo_capture_start() == BK_OK ? DAP_OK : DAP_ERROR;
            }
        }
        break;

    case DAP_SWO_STATUS:
        response[0] = DAP_SWO_STATUS;
        dap_write_u32(&response[2], swo_capture_buffer_count());
        response[1] = swo_capture_status();
        break;

    case DAP_SWO_DATA:
        response[0] = DAP_SWO_DATA;
        response[1] = swo_capture_status();
        if (request_length >= 3 && s_swo_transport == 1) {
            uint16_t requested = dap_read_u16(&request[1]);
            uint16_t max_length = CMSIS_DAP_PACKET_SIZE - 4;
            if (requested > max_length) {
                requested = max_length;
            }
            uint16_t read_length = 0;
            if (swo_capture_read(&response[4], requested, &read_length) !=
                BK_OK) {
                response[1] |= 1U << 6;
            }
            response[1] |= swo_capture_status();
            response[2] = (uint8_t)read_length;
            response[3] = (uint8_t)(read_length >> 8);
        } else {
            response[1] |= 1U << 6;
        }
        break;

    default:
        response[0] = 0xff;
        break;
    }
}

static void dap_debug_append(char *buffer, size_t buffer_size, size_t *used,
                             const char *format, ...)
{
    if (buffer == NULL || buffer_size == 0 || *used >= buffer_size) {
        return;
    }

    va_list args;
    va_start(args, format);
    int written = vsnprintf(buffer + *used, buffer_size - *used, format,
                            args);
    va_end(args);
    if (written > 0) {
        if ((size_t)written >= buffer_size - *used) {
            *used = buffer_size - 1;
        } else {
            *used += (size_t)written;
        }
    }
}

void cmsis_dap_debug_report(char *buffer, size_t buffer_size)
{
    if (buffer == NULL || buffer_size == 0) {
        return;
    }

    buffer[0] = '\0';
    size_t used = 0;
    dap_debug_append(
        buffer, buffer_size, &used,
        "dap total=%u last=%02x info=%u conn=%u clk=%u sj=%u "
        "sd=%u pins=%u x=%u blk=%u cfg=%u scfg=%u\r\n",
        s_dap_total_packets, s_last_dap_command, s_dap_info_packets,
        s_dap_connect_packets, s_dap_swclk_packets,
        s_dap_swj_sequence_packets, s_dap_swd_sequence_packets,
        s_dap_swj_pins_packets, s_dap_transfer_packets,
        s_dap_transfer_block_packets, s_dap_transfer_config_packets,
        s_dap_swd_config_packets);
    dap_debug_append(
        buffer, buffer_size, &used,
        "swd ok=%u wt=%u flt=%u err=%u ack=%02x req=%02x "
        "data=%08x pins=%02x\r\n",
        s_swd_ack_counts[0], s_swd_ack_counts[1], s_swd_ack_counts[2],
        s_swd_ack_counts[3], s_last_swd_ack, s_last_swd_request,
        (unsigned)s_last_swd_data, swd_probe_get_pins());
    dap_debug_append(
        buffer, buffer_size, &used,
        "cfg conn=%u port=%u clk=%u swd=%02x idle=%u retry=%u "
        "mv=%u mm=%u\r\n",
        s_connected ? 1U : 0U, s_last_connect_port,
        (unsigned)s_last_swclk_hz, s_last_swd_config, s_idle_cycles,
        s_wait_retry, s_match_value_ops, s_match_mask_ops);
}

void cmsis_dap_debug_history(char *buffer, size_t buffer_size)
{
    if (buffer == NULL || buffer_size == 0) {
        return;
    }

    buffer[0] = '\0';
    size_t used = 0;
    dap_debug_append(buffer, buffer_size, &used, "hist=");
    uint8_t start = (s_cmd_history_count < DAP_CMD_HISTORY_LEN)
                        ? 0
                        : s_cmd_history_index;
    for (uint8_t i = 0; i < s_cmd_history_count; ++i) {
        uint8_t index =
            (uint8_t)((start + i) % DAP_CMD_HISTORY_LEN);
        dap_debug_append(buffer, buffer_size, &used, "%02x ",
                         s_cmd_history[index]);
    }
    dap_debug_append(buffer, buffer_size, &used, "\r\npkt=");
    for (size_t i = 0; i < sizeof(s_last_dap_packet); ++i) {
        dap_debug_append(buffer, buffer_size, &used, "%02x ",
                         s_last_dap_packet[i]);
    }
    dap_debug_append(buffer, buffer_size, &used, "\r\n");
}
