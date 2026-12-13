#include "bk_private/bk_init.h"
#include <components/system.h>
#include <os/os.h>

#define TAG "Practical PI"

int main(void)
{
    bk_init();
    BK_LOGI(TAG, "READY: Hello Practical PI BK7258\r\n");
    return 0;
}