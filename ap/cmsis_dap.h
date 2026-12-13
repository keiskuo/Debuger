#pragma once

#include <stddef.h>
#include <stdint.h>

#define CMSIS_DAP_PACKET_SIZE 64

void cmsis_dap_process_packet(const uint8_t *request, size_t request_length,
                              uint8_t response[CMSIS_DAP_PACKET_SIZE]);
