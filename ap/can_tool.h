#pragma once

#include <stddef.h>
#include <common/bk_err.h>

bk_err_t can_tool_init(void);
void can_tool_process_command(char *command, char *response,
                              size_t response_size);
