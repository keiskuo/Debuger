#pragma once

#include <stdbool.h>
#include <common/bk_err.h>

bk_err_t dap_usb_set_route(bool use_bk_usb);
bool dap_usb_is_bk_usb_selected(void);
