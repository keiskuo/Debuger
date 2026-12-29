#include "screen.h"

#include "battery_monitor.h"
#include "dap_usb_route.h"

#include <common/bk_include.h>
#include <bk_misc.h>
#include <components/log.h>
#include <driver/gpio.h>
#include <driver/spi.h>
#include <os/os.h>

#include "gpio_driver.h"

#include <stdio.h>

#define TAG "screen"

#define SCREEN_WIDTH 240
#define SCREEN_HEIGHT 320
#define SCREEN_SCALE 2
#define SCREEN_COLOR_BUFFER_BYTES 1024
#define SCREEN_KEY_COUNT 5
#define SCREEN_KEY_SCAN_MS 20
#define SCREEN_KEY_DEBOUNCE_SCANS 2
#define SCREEN_WORKER_STACK_SIZE 4096
#define SCREEN_STATUS_UPDATE_MS 1000U

#define SCREEN_TFT_DC_GPIO GPIO_3
#define SCREEN_TFT_RESET_GPIO GPIO_5
#define SCREEN_TFT_BACKLIGHT_GPIO GPIO_6
#define SCREEN_TFT_CS_GPIO GPIO_7

#define SCREEN_KEY_K1_GPIO GPIO_30
#define SCREEN_KEY_K2_GPIO GPIO_31
#define SCREEN_KEY_K3_GPIO GPIO_27
#define SCREEN_KEY_K4_GPIO GPIO_50
#define SCREEN_KEY_K5_GPIO GPIO_48

#define COLOR_BLACK 0x0000
#define COLOR_WHITE 0xFFFF
#define COLOR_NAVY 0x0841
#define COLOR_CARD 0x2104
#define COLOR_SELECTED 0x03EF
#define COLOR_TEXT_MUTED 0xBDF7
#define COLOR_ACTIVE 0x07E0
#define COLOR_ERROR 0xF800

typedef enum {
    SCREEN_KEY_UP,
    SCREEN_KEY_DOWN,
    SCREEN_KEY_LEFT,
    SCREEN_KEY_RIGHT,
    SCREEN_KEY_SELECT,
} screen_key_t;

static const gpio_id_t s_key_gpio[SCREEN_KEY_COUNT] = {
    SCREEN_KEY_K5_GPIO,
    SCREEN_KEY_K3_GPIO,
    SCREEN_KEY_K4_GPIO,
    SCREEN_KEY_K1_GPIO,
    SCREEN_KEY_K2_GPIO,
};

static const uint8_t s_font[][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 8 */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 9 */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* B */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* D */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* F */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* H */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* J */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* L */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* N */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* P */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* R */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* T */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* V */
    {0x7F, 0x20, 0x18, 0x20, 0x7F}, /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* X */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* Z */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* + */
    {0x60, 0x18, 0x06, 0x01, 0x00}, /* / */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* - */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* . */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* : */
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* space */
};

static beken_thread_t s_screen_thread;
static bool s_screen_thread_running;
static bool s_selected_bk_usb;
static bool s_route_error;
static uint8_t s_color_buffer[SCREEN_COLOR_BUFFER_BYTES];

static bk_err_t screen_write_byte(uint8_t value)
{
    return bk_spi_write_bytes(SPI_ID_1, &value, sizeof(value));
}

static bk_err_t screen_write_command_data(uint8_t command,
                                          const uint8_t *data, size_t size)
{
    bk_err_t result = bk_gpio_set_output_low(SCREEN_TFT_CS_GPIO);
    if (result == BK_OK) {
        result = bk_gpio_set_output_low(SCREEN_TFT_DC_GPIO);
    }
    if (result == BK_OK) {
        result = screen_write_byte(command);
    }
    if (result == BK_OK && size > 0) {
        result = bk_gpio_set_output_high(SCREEN_TFT_DC_GPIO);
    }

    for (size_t i = 0; result == BK_OK && i < size; ++i) {
        result = screen_write_byte(data[i]);
    }

    bk_err_t cs_result = bk_gpio_set_output_high(SCREEN_TFT_CS_GPIO);
    return result != BK_OK ? result : cs_result;
}

static bk_err_t screen_write_command(uint8_t command)
{
    return screen_write_command_data(command, NULL, 0);
}

static bk_err_t screen_begin_pixel_write(void)
{
    bk_err_t result = bk_gpio_set_output_low(SCREEN_TFT_CS_GPIO);
    if (result == BK_OK) {
        result = bk_gpio_set_output_low(SCREEN_TFT_DC_GPIO);
    }
    if (result == BK_OK) {
        result = screen_write_byte(0x2C);
    }
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(SCREEN_TFT_DC_GPIO);
    }
    if (result != BK_OK) {
        bk_err_t cs_result = bk_gpio_set_output_high(SCREEN_TFT_CS_GPIO);
        if (cs_result != BK_OK) {
            BK_LOGE(TAG, "Failed to release display CS: %d\r\n", cs_result);
        }
        return result;
    }
    return BK_OK;
}

static bk_err_t screen_set_window(uint16_t x0, uint16_t y0,
                                  uint16_t x1, uint16_t y1)
{
    const uint8_t column_data[] = {
        (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1,
    };
    const uint8_t row_data[] = {
        (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1,
    };

    bk_err_t result =
        screen_write_command_data(0x2A, column_data, sizeof(column_data));
    if (result == BK_OK) {
        result =
            screen_write_command_data(0x2B, row_data, sizeof(row_data));
    }
    return result;
}

static bk_err_t screen_write_color_pixels(uint32_t pixel_count, uint16_t color)
{
    for (size_t i = 0; i < sizeof(s_color_buffer); i += 2) {
        s_color_buffer[i] = (uint8_t)(color >> 8);
        s_color_buffer[i + 1] = (uint8_t)color;
    }

    uint32_t remaining_bytes = pixel_count * 2;
    while (remaining_bytes > 0) {
        uint32_t transfer_size = remaining_bytes < sizeof(s_color_buffer)
                                     ? remaining_bytes
                                     : sizeof(s_color_buffer);
        bk_err_t result =
            bk_spi_write_bytes(SPI_ID_1, s_color_buffer, transfer_size);
        if (result != BK_OK) {
            return result;
        }
        remaining_bytes -= transfer_size;
    }

    return BK_OK;
}

static bk_err_t screen_fill_rect(uint16_t x, uint16_t y, uint16_t width,
                                 uint16_t height, uint16_t color)
{
    if (width == 0 || height == 0 || x >= SCREEN_WIDTH || y >= SCREEN_HEIGHT) {
        return BK_OK;
    }
    if (width > SCREEN_WIDTH - x) {
        width = SCREEN_WIDTH - x;
    }
    if (height > SCREEN_HEIGHT - y) {
        height = SCREEN_HEIGHT - y;
    }

    bk_err_t result = screen_set_window(x, y, x + width - 1, y + height - 1);
    if (result != BK_OK) {
        return result;
    }

    result = screen_begin_pixel_write();

    uint32_t pixel_count = (uint32_t)width * height;
    if (result == BK_OK) {
        result = screen_write_color_pixels(pixel_count, color);
    }

    bk_err_t cs_result = bk_gpio_set_output_high(SCREEN_TFT_CS_GPIO);
    return result != BK_OK ? result : cs_result;
}

static const uint8_t *screen_get_glyph(char value)
{
    if (value >= '0' && value <= '9') {
        return s_font[value - '0'];
    }
    if (value >= 'a' && value <= 'z') {
        value = (char)(value - 'a' + 'A');
    }
    if (value >= 'A' && value <= 'Z') {
        return s_font[10 + value - 'A'];
    }

    switch (value) {
    case '+': return s_font[36];
    case '/': return s_font[37];
    case '-': return s_font[38];
    case '.': return s_font[39];
    case ':': return s_font[40];
    default: return s_font[41];
    }
}

static bk_err_t screen_draw_char(uint16_t x, uint16_t y, char value,
                                 uint8_t scale, uint16_t foreground,
                                 uint16_t background)
{
    uint16_t width = 6 * scale;
    uint16_t height = 8 * scale;
    size_t pixel_data_size = 0;
    if (x + width > SCREEN_WIDTH || y + height > SCREEN_HEIGHT) {
        return BK_OK;
    }

    const uint8_t *glyph = screen_get_glyph(value);
    for (uint16_t row = 0; row < height; ++row) {
        uint8_t glyph_row = row / scale;
        for (uint16_t column = 0; column < width; ++column) {
            uint8_t glyph_column = column / scale;
            bool foreground_pixel =
                glyph_row < 7 && glyph_column < 5 &&
                (glyph[glyph_column] & (1U << glyph_row)) != 0;
            uint16_t color = foreground_pixel ? foreground : background;
            s_color_buffer[pixel_data_size++] = (uint8_t)(color >> 8);
            s_color_buffer[pixel_data_size++] = (uint8_t)color;
        }
    }

    bk_err_t result =
        screen_set_window(x, y, x + width - 1, y + height - 1);
    if (result == BK_OK) {
        result = screen_begin_pixel_write();
    }
    if (result == BK_OK) {
        result = bk_spi_write_bytes(SPI_ID_1, s_color_buffer, pixel_data_size);
    }

    bk_err_t cs_result = bk_gpio_set_output_high(SCREEN_TFT_CS_GPIO);
    return result != BK_OK ? result : cs_result;
}

static bk_err_t screen_draw_text(uint16_t x, uint16_t y, const char *text,
                                 uint8_t scale, uint16_t foreground,
                                 uint16_t background)
{
    for (size_t i = 0; text[i] != '\0'; ++i) {
        bk_err_t result = screen_draw_char(
            x + (uint16_t)(i * 6 * scale), y, text[i], scale,
            foreground, background);
        if (result != BK_OK) {
            return result;
        }
    }
    return BK_OK;
}

static bk_err_t screen_draw_card(uint16_t y, const char *label,
                                 bool selected, bool active)
{
    uint16_t background = selected ? COLOR_SELECTED : COLOR_CARD;
    bk_err_t result = screen_fill_rect(8, y, 224, 56, background);
    if (result == BK_OK) {
        result = screen_draw_text(16, y + 8, label, 2, COLOR_WHITE, background);
    }
    if (result == BK_OK && active) {
        result = screen_draw_text(16, y + 38, "ACTIVE", 1,
                                  COLOR_ACTIVE, background);
    } else if (result == BK_OK && selected) {
        result = screen_draw_text(16, y + 38, "SELECTED", 1,
                                  COLOR_WHITE, background);
    }
    return result;
}

static bk_err_t screen_render_static(void)
{
    bk_err_t result = screen_fill_rect(0, 0, SCREEN_WIDTH, SCREEN_HEIGHT,
                                       COLOR_BLACK);
    if (result == BK_OK) {
        result = screen_fill_rect(0, 0, SCREEN_WIDTH, 54, COLOR_NAVY);
    }
    if (result == BK_OK) {
        result = screen_draw_text(10, 17, "BK7258 DEBUGGER", SCREEN_SCALE,
                                  COLOR_WHITE, COLOR_NAVY);
    }
    if (result == BK_OK) {
        result = screen_draw_text(12, 72, "USB ROUTE", SCREEN_SCALE,
                                  COLOR_WHITE, COLOR_BLACK);
    }
    if (result == BK_OK) {
        result = screen_draw_text(10, 250, "K5 UP   K3 DOWN", 1,
                                  COLOR_TEXT_MUTED, COLOR_BLACK);
    }
    if (result == BK_OK) {
        result = screen_draw_text(10, 266, "K4 LEFT K1 RIGHT", 1,
                                  COLOR_TEXT_MUTED, COLOR_BLACK);
    }
    if (result == BK_OK) {
        result = screen_draw_text(10, 282, "K2 APPLY ROUTE", 1,
                                  COLOR_TEXT_MUTED, COLOR_BLACK);
    }
    return result;
}

static bk_err_t screen_render_cards(void)
{
    bool active_bk_usb = dap_usb_is_bk_usb_selected();
    bk_err_t result = screen_draw_card(108, "BK USB + CAN",
                                       s_selected_bk_usb, active_bk_usb);
    if (result == BK_OK) {
        result = screen_draw_card(174, "CH340 UART0",
                                  !s_selected_bk_usb, !active_bk_usb);
    }
    return result;
}

static bk_err_t screen_render_status(void)
{
    bk_err_t result = screen_fill_rect(0, 304, SCREEN_WIDTH, 16, COLOR_BLACK);
    if (result != BK_OK) {
        return result;
    }
    if (s_route_error) {
        return screen_draw_text(10, 306, "USB INIT ERROR", 1,
                                COLOR_ERROR, COLOR_BLACK);
    }

    battery_monitor_status_t status;
    battery_monitor_get_status(&status);

    char text[40];
    if (status.battery_valid && status.temperature_valid) {
        int32_t temperature = status.temperature_c10;
        uint32_t magnitude = temperature < 0
                                 ? (uint32_t)(-temperature)
                                 : (uint32_t)temperature;
        snprintf(text, sizeof(text), "BAT %u.%02uV T %s%u.%uC",
                 (unsigned)(status.battery_mv / 1000U),
                 (unsigned)((status.battery_mv % 1000U) / 10U),
                 temperature < 0 ? "-" : "",
                 (unsigned)(magnitude / 10U),
                 (unsigned)(magnitude % 10U));
    } else if (status.battery_valid) {
        snprintf(text, sizeof(text), "BAT %u.%02uV",
                 (unsigned)(status.battery_mv / 1000U),
                 (unsigned)((status.battery_mv % 1000U) / 10U));
    } else if (status.temperature_valid) {
        int32_t temperature = status.temperature_c10;
        uint32_t magnitude = temperature < 0
                                 ? (uint32_t)(-temperature)
                                 : (uint32_t)temperature;
        snprintf(text, sizeof(text), "T %s%u.%uC",
                 temperature < 0 ? "-" : "",
                 (unsigned)(magnitude / 10U),
                 (unsigned)(magnitude % 10U));
    } else {
        snprintf(text, sizeof(text), "BAT -- TEMP --");
    }

    return screen_draw_text(10, 306, text, 1, COLOR_TEXT_MUTED, COLOR_BLACK);
}

static void screen_handle_key(screen_key_t key)
{
    bool selection_changed = false;
    switch (key) {
    case SCREEN_KEY_UP:
    case SCREEN_KEY_LEFT:
        selection_changed = !s_selected_bk_usb;
        s_selected_bk_usb = true;
        break;
    case SCREEN_KEY_DOWN:
    case SCREEN_KEY_RIGHT:
        selection_changed = s_selected_bk_usb;
        s_selected_bk_usb = false;
        break;
    case SCREEN_KEY_SELECT: {
        bk_err_t result = dap_usb_set_route(s_selected_bk_usb);
        s_route_error = result != BK_OK;
        if (s_route_error) {
            BK_LOGE(TAG, "USB route selection failed: %d\r\n", result);
        }
        selection_changed = true;
        break;
    }
    }

    if (selection_changed) {
        bk_err_t result = screen_render_cards();
        if (result == BK_OK) {
            result = screen_render_status();
        }
        if (result != BK_OK) {
            BK_LOGE(TAG, "Screen update failed: %d\r\n", result);
        }
    }
}

static void screen_worker_thread(beken_thread_arg_t arg)
{
    uint8_t debounce_count[SCREEN_KEY_COUNT] = {0};
    bool stable_pressed[SCREEN_KEY_COUNT] = {false};
    uint32_t last_status_update = rtos_get_time();
    (void)arg;

    while (s_screen_thread_running) {
        for (uint8_t i = 0; i < SCREEN_KEY_COUNT; ++i) {
            bool pressed = !bk_gpio_get_input(s_key_gpio[i]);
            if (pressed == stable_pressed[i]) {
                debounce_count[i] = 0;
                continue;
            }

            if (++debounce_count[i] < SCREEN_KEY_DEBOUNCE_SCANS) {
                continue;
            }

            debounce_count[i] = 0;
            stable_pressed[i] = pressed;
            if (pressed) {
                screen_handle_key((screen_key_t)i);
            }
        }

        uint32_t now = rtos_get_time();
        if ((uint32_t)(now - last_status_update) >= SCREEN_STATUS_UPDATE_MS) {
            last_status_update = now;
            bk_err_t status_result = screen_render_status();
            if (status_result != BK_OK) {
                BK_LOGE(TAG, "Periodic status update failed: %d\r\n",
                        status_result);
            }
        }

        bk_err_t result = rtos_delay_milliseconds(SCREEN_KEY_SCAN_MS);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Key scan delay failed: %d\r\n", result);
            break;
        }
    }

    s_screen_thread_running = false;
    s_screen_thread = NULL;
    rtos_delete_thread(NULL);
}

static bk_err_t screen_configure_gpio(gpio_id_t gpio, gpio_io_mode_t io_mode,
                                      gpio_pull_mode_t pull_mode)
{
    bk_err_t result = gpio_dev_unmap(gpio);
    if (result != BK_OK) {
        return result;
    }

    const gpio_config_t config = {
        .io_mode = io_mode,
        .pull_mode = pull_mode,
        .func_mode = GPIO_SECOND_FUNC_DISABLE,
    };
    return bk_gpio_set_config(gpio, &config);
}

static bk_err_t screen_spi_init(void)
{
    bk_err_t result = bk_spi_driver_init();
    if (result != BK_OK) {
        return result;
    }

    spi_config_t config = {0};
    config.role = SPI_ROLE_MASTER;
    config.bit_width = SPI_BIT_WIDTH_8BITS;
    config.polarity = SPI_POLARITY_LOW;
    config.phase = SPI_PHASE_1ST_EDGE;
    config.wire_mode = SPI_4WIRE_MODE;
    config.baud_rate = 10000000;
    config.bit_order = SPI_MSB_FIRST;
    return bk_spi_init(SPI_ID_1, &config);
}

static bk_err_t screen_configure_pins(void)
{
    const gpio_id_t output_pins[] = {
        SCREEN_TFT_DC_GPIO,
        SCREEN_TFT_RESET_GPIO,
        SCREEN_TFT_BACKLIGHT_GPIO,
        SCREEN_TFT_CS_GPIO,
    };

    for (size_t i = 0; i < sizeof(output_pins) / sizeof(output_pins[0]); ++i) {
        bk_err_t result = screen_configure_gpio(
            output_pins[i], GPIO_OUTPUT_ENABLE, GPIO_PULL_DISABLE);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to configure display GPIO%d: %d\r\n",
                    output_pins[i], result);
            return result;
        }
    }

    for (uint8_t i = 0; i < SCREEN_KEY_COUNT; ++i) {
        bk_err_t result = screen_configure_gpio(
            s_key_gpio[i], GPIO_INPUT_ENABLE, GPIO_PULL_UP_EN);
        if (result != BK_OK) {
            BK_LOGE(TAG, "Unable to configure key GPIO%d: %d\r\n",
                    s_key_gpio[i], result);
            return result;
        }
    }

    bk_err_t result = bk_gpio_set_output_high(SCREEN_TFT_CS_GPIO);
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(SCREEN_TFT_DC_GPIO);
    }
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(SCREEN_TFT_RESET_GPIO);
    }
    if (result == BK_OK) {
        result = bk_gpio_set_output_low(SCREEN_TFT_BACKLIGHT_GPIO);
    }
    return result;
}

static bk_err_t screen_panel_init(void)
{
    bk_err_t result = bk_gpio_set_output_low(SCREEN_TFT_RESET_GPIO);
    if (result != BK_OK) {
        return result;
    }
    result = rtos_delay_milliseconds(10);
    if (result != BK_OK) {
        return result;
    }
    result = bk_gpio_set_output_high(SCREEN_TFT_RESET_GPIO);
    if (result != BK_OK) {
        return result;
    }
    result = rtos_delay_milliseconds(200);
    if (result != BK_OK) {
        return result;
    }

    const uint8_t madctl[] = {0x00};
    const uint8_t colmod[] = {0x05};
    const uint8_t porch[] = {0x0C, 0x0C, 0x00, 0x33, 0x33};
    const uint8_t gate[] = {0x35};
    const uint8_t vcom[] = {0x19};
    const uint8_t lcm[] = {0x2C};
    const uint8_t vdv_enable[] = {0x01};
    const uint8_t vrh[] = {0x12};
    const uint8_t vdv[] = {0x20};
    const uint8_t frame_rate[] = {0x0F};
    const uint8_t power[] = {0xA4, 0xA1};
    const uint8_t positive_gamma[] = {
        0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F,
        0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23,
    };
    const uint8_t negative_gamma[] = {
        0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F,
        0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23,
    };
    const struct {
        uint8_t command;
        const uint8_t *data;
        size_t size;
    } init_commands[] = {
        {0x36, madctl, sizeof(madctl)},
        {0x3A, colmod, sizeof(colmod)},
        {0xB2, porch, sizeof(porch)},
        {0xB7, gate, sizeof(gate)},
        {0xBB, vcom, sizeof(vcom)},
        {0xC0, lcm, sizeof(lcm)},
        {0xC2, vdv_enable, sizeof(vdv_enable)},
        {0xC3, vrh, sizeof(vrh)},
        {0xC4, vdv, sizeof(vdv)},
        {0xC6, frame_rate, sizeof(frame_rate)},
        {0xD0, power, sizeof(power)},
        {0xE0, positive_gamma, sizeof(positive_gamma)},
        {0xE1, negative_gamma, sizeof(negative_gamma)},
    };

    for (size_t i = 0;
         result == BK_OK &&
         i < sizeof(init_commands) / sizeof(init_commands[0]); ++i) {
        result = screen_write_command_data(init_commands[i].command,
                                           init_commands[i].data,
                                           init_commands[i].size);
    }

    if (result == BK_OK) {
        result = screen_write_command(0x21);
    }
    if (result == BK_OK) {
        result = screen_write_command(0x11);
    }
    if (result == BK_OK) {
        result = rtos_delay_milliseconds(120);
    }
    if (result == BK_OK) {
        result = screen_write_command(0x29);
    }
    if (result == BK_OK) {
        result = rtos_delay_milliseconds(20);
    }
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(SCREEN_TFT_BACKLIGHT_GPIO);
    }
    return result;
}

bk_err_t screen_init(void)
{
    bk_err_t result = bk_gpio_driver_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "GPIO driver initialization failed: %d\r\n", result);
        return result;
    }

    result = screen_spi_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "SPI1 initialization failed: %d\r\n", result);
        return result;
    }

    result = screen_configure_pins();
    if (result != BK_OK) {
        return result;
    }

    result = screen_panel_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "ST7789 initialization failed: %d\r\n", result);
        return result;
    }

    s_selected_bk_usb = dap_usb_is_bk_usb_selected();
    result = screen_render_static();
    if (result == BK_OK) {
        result = screen_render_cards();
    }
    if (result == BK_OK) {
        result = screen_render_status();
    }
    if (result != BK_OK) {
        BK_LOGE(TAG, "Initial screen drawing failed: %d\r\n", result);
        return result;
    }

    s_screen_thread_running = true;
    result = rtos_create_thread(&s_screen_thread,
                                BEKEN_APPLICATION_PRIORITY,
                                "screen_keys",
                                screen_worker_thread,
                                SCREEN_WORKER_STACK_SIZE,
                                NULL);
    if (result != BK_OK) {
        s_screen_thread_running = false;
        BK_LOGE(TAG, "Key worker creation failed: %d\r\n", result);
        return result;
    }

    BK_LOGI(TAG, "ST7789 ready: 240x320, five-way keys enabled\r\n");
    return BK_OK;
}
