#include "bk_private/bk_init.h"
#include <components/system.h>
#include <os/os.h>

#define TAG "Practical PI"

void power_manager_init(void);

void bk_module_init(void)
{
    static bool first_call = true;
    static bool power_manager_started;

    /* The SDK calls this hook before the scheduler and again after driver init. */
    if (first_call) {
        first_call = false;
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
    BK_LOGI(TAG, "READY: Hello Practical PI BK7258\r\n");
    return 0;
}