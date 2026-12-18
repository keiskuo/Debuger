#include <components/log.h>
#include <driver/aon_rtc.h>
#include <driver/gpio.h>
#include <os/os.h>

#define TAG "power_manager"

#define POWER_HOLD_GPIO GPIO_35
#define POWER_KEY_GPIO GPIO_39
#define POWER_HOLD_TIME_MS 2000
#define POWER_KEY_DEBOUNCE_MS 50
#define POWER_KEY_SAMPLE_MS 10
#define POWER_MONITOR_STACK_SIZE 1536

static beken_thread_t s_power_monitor_thread;
static bk_err_t s_power_early_init_result;
static bool s_power_hold_acquired;

static bool power_key_is_pressed(void)
{
    return !bk_gpio_get_input(POWER_KEY_GPIO);
}

static void power_control_fail(const char *operation, bk_err_t error)
{
    BK_LOGE(TAG, "%s failed: %d; releasing power hold\r\n", operation, error);
    if (bk_gpio_set_output_low(POWER_HOLD_GPIO) != BK_OK) {
        BK_LOGE(TAG, "Failed to release PWR_EN\r\n");
    }

    rtos_shutdown();
    while (1) {
    }
}

static bk_err_t wait_for_power_on_hold_early(uint32_t rtc_frequency)
{
    uint64_t debounce_ticks =
        ((uint64_t)rtc_frequency * POWER_KEY_DEBOUNCE_MS) / 1000U;
    uint64_t hold_ticks =
        ((uint64_t)rtc_frequency * POWER_HOLD_TIME_MS) / 1000U;
    bool candidate_pressed = power_key_is_pressed();
    bool stable_pressed = false;
    uint64_t candidate_since = bk_aon_rtc_get_current_tick(AON_RTC_ID_1);
    uint64_t pressed_since = 0;

    for (;;) {
        uint64_t now = bk_aon_rtc_get_current_tick(AON_RTC_ID_1);
        bool pressed = power_key_is_pressed();
        if (pressed != candidate_pressed) {
            candidate_pressed = pressed;
            candidate_since = now;
        }

        if ((candidate_pressed != stable_pressed) &&
            (now - candidate_since) >= debounce_ticks) {
            stable_pressed = candidate_pressed;
            if (stable_pressed) {
                pressed_since = candidate_since;
            }
        }

        if (stable_pressed && candidate_pressed &&
            (now - pressed_since) >= hold_ticks) {
            return BK_OK;
        }
    }
}

static bk_err_t wait_for_power_on_release(void)
{
    uint32_t release_since = 0;
    bool release_candidate = false;

    while (power_key_is_pressed()) {
        bk_err_t result = rtos_delay_milliseconds(POWER_KEY_SAMPLE_MS);
        if (result != BK_OK) {
            return result;
        }

        uint32_t now = rtos_get_time();
        if (power_key_is_pressed()) {
            release_candidate = false;
        } else if (!release_candidate) {
            release_candidate = true;
            release_since = now;
        } else if ((uint32_t)(now - release_since) >= POWER_KEY_DEBOUNCE_MS) {
            return BK_OK;
        }
    }

    return BK_OK;
}

static void power_monitor_thread(beken_thread_arg_t arg)
{
    (void)arg;

    bool candidate_pressed = power_key_is_pressed();
    bool stable_pressed = false;
    uint32_t candidate_since = rtos_get_time();
    uint32_t pressed_since = 0;

    for (;;) {
        bk_err_t result = rtos_delay_milliseconds(POWER_KEY_SAMPLE_MS);
        if (result != BK_OK) {
            power_control_fail("Power-key sampling delay", result);
        }

        uint32_t now = rtos_get_time();
        bool pressed = power_key_is_pressed();
        if (pressed != candidate_pressed) {
            candidate_pressed = pressed;
            candidate_since = now;
        }

        if ((candidate_pressed != stable_pressed) &&
            (uint32_t)(now - candidate_since) >= POWER_KEY_DEBOUNCE_MS) {
            stable_pressed = candidate_pressed;
            if (stable_pressed) {
                pressed_since = candidate_since;
            }
        }

        if (stable_pressed &&
            (uint32_t)(now - pressed_since) >= POWER_HOLD_TIME_MS) {
            BK_LOGI(TAG, "Power-off requested\r\n");
            result = bk_gpio_set_output_low(POWER_HOLD_GPIO);
            if (result != BK_OK) {
                BK_LOGE(TAG, "Failed to release PWR_EN: %d\r\n", result);
                stable_pressed = false;
                candidate_pressed = false;
                candidate_since = now;
                continue;
            }

            rtos_shutdown();
            while (1) {
            }
        }
    }
}

void power_manager_init(void)
{
    if (s_power_early_init_result != BK_OK) {
        power_control_fail("Early power hold initialization",
                           s_power_early_init_result);
    }

    if (!s_power_hold_acquired) {
        power_control_fail("Power hold was not established during early boot",
                           BK_FAIL);
    }

    bk_err_t result = bk_gpio_set_output_high(POWER_HOLD_GPIO);
    if (result != BK_OK) {
        power_control_fail("Reassert power hold after driver initialization",
                           result);
    }

    BK_LOGW(TAG, "Power hold restored after driver initialization; waiting for key release\r\n");
    result = wait_for_power_on_release();
    if (result != BK_OK) {
        power_control_fail("Wait for power-on key release", result);
    }

    result = rtos_create_thread(&s_power_monitor_thread,
                                BEKEN_APPLICATION_PRIORITY,
                                "power_monitor",
                                power_monitor_thread,
                                POWER_MONITOR_STACK_SIZE,
                                NULL);
    if (result != BK_OK) {
        power_control_fail("Create power monitor", result);
    }
}

void power_manager_early_init(void)
{
    bk_err_t result = bk_gpio_driver_init();
    if (result != BK_OK) {
        s_power_early_init_result = result;
        return;
    }

    result = bk_gpio_set_output_low(POWER_HOLD_GPIO);
    if (result != BK_OK) {
        s_power_early_init_result = result;
        return;
    }

    uint32_t rtc_frequency = bk_rtc_get_clock_freq();
    if (rtc_frequency == 0) {
        s_power_early_init_result = BK_FAIL;
        return;
    }

    result = wait_for_power_on_hold_early(rtc_frequency);
    if (result != BK_OK) {
        s_power_early_init_result = result;
        return;
    }

    result = bk_gpio_set_output_high(POWER_HOLD_GPIO);
    if (result != BK_OK) {
        s_power_early_init_result = result;
        return;
    }

    s_power_hold_acquired = true;
}
