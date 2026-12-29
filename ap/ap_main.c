#include "bk_private/bk_init.h"
#include <components/system.h>
#include <os/os.h>

#include "can_tool.h"
#include "dap_usb_route.h"
#include "battery_monitor.h"
#include "eeprom_tool.h"
#include "screen.h"

#define TAG "Practical PI"

void power_manager_init(void);
void power_manager_early_init(void);
bk_err_t target_uart_init(void);
bk_err_t cmsis_dap_init(void);

void bk_module_init(void)
{
    static bool first_call = true;
    static bool power_manager_started;

    /* The SDK calls this hook before the scheduler and again after driver init. */
    if (first_call) {
        first_call = false;
        power_manager_early_init();
        return;
    }

    if (!power_manager_started) {
        power_manager_started = true;
        power_manager_init();
    }
}

int main(void)
{
    bk_init();

    bk_err_t result = target_uart_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "Target UART initialization failed: %d\r\n", result);
    }

    result = eeprom_tool_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "EEPROM initialization failed: %d\r\n", result);
    }

    result = can_tool_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "CAN tool initialization failed: %d\r\n", result);
    }

    result = battery_monitor_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "Battery monitor initialization failed: %d\r\n", result);
    }

    result = cmsis_dap_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "CMSIS-DAP initialization failed: %d\r\n", result);
    }

    result = screen_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "Screen initialization failed: %d\r\n", result);
    }

    BK_LOGI(TAG, "READY: Hello Practical PI BK7258\r\n");
    return 0;
}
