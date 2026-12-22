#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <common/bk_err.h>

#define SWD_PROBE_ACK_OK 1
#define SWD_PROBE_ACK_WAIT 2
#define SWD_PROBE_ACK_FAULT 4
#define SWD_PROBE_ACK_ERROR 0xff

bk_err_t swd_probe_init(void);
bk_err_t swd_probe_connect(void);
bk_err_t swd_probe_set_clock(uint32_t clock_hz);
bk_err_t swd_probe_set_turnaround(uint8_t cycles);
bk_err_t swd_probe_set_data_phase(bool enabled);
bk_err_t swd_probe_transfer(uint8_t request, uint32_t write_data,
                            uint32_t *read_data, uint8_t *ack);
bk_err_t swd_probe_sequence(const uint8_t *data, uint16_t bit_count);
bk_err_t swd_probe_sequence_read(uint8_t *data, uint16_t bit_count);
bk_err_t swd_probe_idle_cycles(uint8_t cycles);
bk_err_t swd_probe_set_pins(uint8_t output, uint8_t select);
uint8_t swd_probe_get_pins(void);
bk_err_t swd_probe_reset_target(void);
