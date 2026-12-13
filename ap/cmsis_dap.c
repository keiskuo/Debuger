#include "cmsis_dap.h"

#include <stdbool.h>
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
#define DAP_WRITE_ABORT 0x08
#define DAP_DELAY 0x09
#define DAP_RESET_TARGET 0x0a
#define DAP_SWJ_PINS 0x10
#define DAP_SWJ_CLOCK 0x11
#define DAP_SWJ_SEQUENCE 0x12
#define DAP_SWD_CONFIGURE 0x13
#define DAP_SWO_TRANSPORT 0x17
#define DAP_SWO_MODE 0x18
#define DAP_SWO_BAUDRATE 0x19
#define DAP_SWO_CONTROL 0x1a
#define DAP_SWO_STATUS 0x1b
#define DAP_SWO_DATA 0x1c

#define DAP_TRANSFER_OK 0x01
#define DAP_TRANSFER_WAIT 0x02
#define DAP_TRANSFER_FAULT 0x04
#define DAP_TRANSFER_ERROR 0x08

static bool s_connected;
static uint8_t s_idle_cycles;
static uint16_t s_wait_retry = 100;
static uint8_t s_swo_transport;
static uint8_t s_swo_mode;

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
    default:
        return DAP_TRANSFER_ERROR;
    }
}

static bk_err_t dap_transfer_with_retry(uint8_t request, uint32_t write_data,
                                        uint32_t *read_data, uint8_t *status)
{
    for (uint32_t retry = 0; retry <= s_wait_retry; ++retry) {
        uint8_t ack = SWD_PROBE_ACK_ERROR;
        bk_err_t result = swd_probe_transfer(request, write_data, read_data,
                                             &ack);
        if (result != BK_OK) {
            *status = DAP_TRANSFER_ERROR;
            return result;
        }

        *status = dap_ack_status(ack);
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

static void dap_info(const uint8_t *request, size_t request_length,
                     uint8_t *response)
{
    static const char vendor[] = "Practical PI";
    static const char product[] = "BK7258 CMSIS-DAP";
    static const char serial[] = "BK7258-0001";
    static const char version[] = "1.0";
    static const uint8_t packet_count = 1;
    static const uint8_t packet_size[2] = {CMSIS_DAP_PACKET_SIZE, 0};

    uint8_t capabilities = 0x01;
    if (swo_capture_is_available()) {
        capabilities |= 1U << 2;
    }

    const uint8_t *value = NULL;
    uint8_t length = 0;
    if (request_length >= 2) {
        switch (request[1]) {
        case 0x01:
            value = (const uint8_t *)vendor;
            length = sizeof(vendor) - 1;
            break;
        case 0x02:
            value = (const uint8_t *)product;
            length = sizeof(product) - 1;
            break;
        case 0x03:
            value = (const uint8_t *)serial;
            length = sizeof(serial) - 1;
            break;
        case 0x04:
            value = (const uint8_t *)version;
            length = sizeof(version) - 1;
            break;
        case 0xf0:
            value = &capabilities;
            length = sizeof(capabilities);
            break;
        case 0xfe:
            value = &packet_count;
            length = sizeof(packet_count);
            break;
        case 0xff:
            value = packet_size;
            length = sizeof(packet_size);
            break;
        default:
            break;
        }
    }

    response[0] = DAP_INFO;
    response[1] = request_length >= 2 ? request[1] : 0;
    response[2] = length;
    if (value != NULL) {
        memcpy(&response[3], value, length);
    }
}

static void dap_transfer(const uint8_t *request, size_t request_length,
                         uint8_t *response)
{
    response[0] = DAP_TRANSFER;
    response[1] = 0;
    response[2] = DAP_TRANSFER_OK;
    if (request_length < 3 || request[1] != 0 || !s_connected) {
        response[2] = DAP_TRANSFER_ERROR;
        return;
    }

    size_t input_offset = 3;
    size_t output_offset = 3;
    uint8_t transfer_count = request[2];
    for (uint16_t index = 0; index < transfer_count; ++index) {
        if (input_offset >= request_length) {
            response[2] = DAP_TRANSFER_ERROR;
            break;
        }

        uint8_t transfer_request = request[input_offset++];
        if ((transfer_request & 0xf0U) != 0) {
            response[2] = DAP_TRANSFER_ERROR;
            break;
        }

        bool is_read = (transfer_request & 0x02U) != 0;
        uint32_t write_data = 0;
        if (!is_read) {
            if (request_length - input_offset < 4) {
                response[2] = DAP_TRANSFER_ERROR;
                break;
            }
            write_data = dap_read_u32(&request[input_offset]);
            input_offset += 4;
        } else if (output_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
            response[2] = DAP_TRANSFER_ERROR;
            break;
        }

        uint32_t read_data = 0;
        uint8_t transfer_status = DAP_TRANSFER_ERROR;
        bk_err_t result = dap_transfer_with_retry(transfer_request, write_data,
                                                  &read_data,
                                                  &transfer_status);
        if (result != BK_OK || transfer_status != DAP_TRANSFER_OK) {
            response[2] = transfer_status;
            break;
        }

        if (is_read) {
            dap_write_u32(&response[output_offset], read_data);
            output_offset += 4;
        }
        response[1]++;
    }
}

static void dap_transfer_block(const uint8_t *request, size_t request_length,
                               uint8_t *response)
{
    response[0] = DAP_TRANSFER_BLOCK;
    response[1] = 0;
    response[2] = 0;
    response[3] = DAP_TRANSFER_OK;
    if (request_length < 5 || request[1] != 0 || !s_connected ||
        (request[4] & 0xf0U) != 0) {
        response[3] = DAP_TRANSFER_ERROR;
        return;
    }

    uint16_t transfer_count = dap_read_u16(&request[2]);
    uint8_t transfer_request = request[4];
    bool is_read = (transfer_request & 0x02U) != 0;
    size_t input_offset = 5;
    size_t output_offset = 4;
    for (uint32_t index = 0; index < transfer_count; ++index) {
        uint32_t write_data = 0;
        if (!is_read) {
            if (request_length - input_offset < 4) {
                response[3] = DAP_TRANSFER_ERROR;
                break;
            }
            write_data = dap_read_u32(&request[input_offset]);
            input_offset += 4;
        } else if (output_offset + 4 > CMSIS_DAP_PACKET_SIZE) {
            response[3] = DAP_TRANSFER_ERROR;
            break;
        }

        uint32_t read_data = 0;
        uint8_t transfer_status = DAP_TRANSFER_ERROR;
        bk_err_t result = dap_transfer_with_retry(transfer_request, write_data,
                                                  &read_data,
                                                  &transfer_status);
        if (result != BK_OK || transfer_status != DAP_TRANSFER_OK) {
            response[3] = transfer_status;
            break;
        }

        if (is_read) {
            dap_write_u32(&response[output_offset], read_data);
            output_offset += 4;
        }
        response[1]++;
        if (response[1] == 0xff) {
            response[2]++;
        }
    }
}

void cmsis_dap_process_packet(const uint8_t *request, size_t request_length,
                              uint8_t response[CMSIS_DAP_PACKET_SIZE])
{
    memset(response, 0, CMSIS_DAP_PACKET_SIZE);
    if (request == NULL || request_length == 0) {
        response[0] = 0xff;
        return;
    }

    switch (request[0]) {
    case DAP_INFO:
        dap_info(request, request_length, response);
        break;

    case DAP_HOST_STATUS:
        response[0] = DAP_HOST_STATUS;
        response[1] = 0;
        break;

    case DAP_CONNECT:
        response[0] = DAP_CONNECT;
        response[1] = 0;
        if (request_length >= 2 &&
            (request[1] == 0 || request[1] == 1)) {
            s_connected = true;
            response[1] = 1;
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
        response[0] = DAP_TRANSFER_CONFIGURE;
        response[1] = DAP_OK;
        if (request_length < 6) {
            response[1] = DAP_ERROR;
            break;
        }
        s_idle_cycles = request[1];
        s_wait_retry = dap_read_u16(&request[2]);
        break;

    case DAP_TRANSFER:
        dap_transfer(request, request_length, response);
        break;

    case DAP_TRANSFER_BLOCK:
        dap_transfer_block(request, request_length, response);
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
        response[0] = DAP_SWJ_CLOCK;
        response[1] = request_length >= 5 &&
                              swd_probe_set_clock(dap_read_u32(&request[1])) == BK_OK
                          ? DAP_OK
                          : DAP_ERROR;
        break;

    case DAP_SWJ_SEQUENCE:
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
