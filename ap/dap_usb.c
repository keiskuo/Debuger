#include "cmsis_dap.h"
#include "swd_probe.h"

#include <components/log.h>
#include <components/usb.h>
#include <components/usb_types.h>
#include <components/cherryusb/usbd_core.h>
#include <components/cherryusb/usb_cdc.h>
#include <components/cherryusb/usb_hid.h>
#include <common/bk_kernel_err.h>
#include <driver/gpio.h>
#include <os/os.h>

#include "gpio_driver.h"
#include "can_usb_cdc.h"
#include "dap_usb_route.h"
#include "swo_capture.h"

#define TAG "cmsis_dap"

#define DAP_USB_IN_EP 0x81
#define DAP_USB_OUT_EP 0x02
#define DAP_USB_PACKET_SIZE CMSIS_DAP_PACKET_SIZE
#define DAP_USB_CONFIG_DESC_SIZE (9 + 9 + 9 + 7 + 7 + CDC_ACM_DESCRIPTOR_LEN)
#define DAP_USB_VID 0x0D28  /* ARM Limited - DAPLINK VID */
#define DAP_USB_PID 0x0204  /* DAPLINK PID */
#define DAP_USB_MAX_POWER 250
#define DAP_USB_LANGID 1033
#define DAP_WORKER_STACK_SIZE 4096
#define DAP_USB_MUSB_POWER_OFFSET 0x01
#define DAP_USB_POWER_SOFTCONN 0x40
#define DAP_USB_RECONNECT_MS 100
#define DAP_USB_HID_INTERFACE_STRING_INDEX 0x04

#define USB_SWITCH_GPIO GPIO_13

typedef struct {
    uint8_t data[DAP_USB_PACKET_SIZE];
    uint32_t length;
} dap_usb_packet_t;

static beken_thread_t s_dap_worker_thread;
static beken_semaphore_t s_dap_work_semaphore;
static beken_semaphore_t s_dap_tx_semaphore;
static struct usbd_interface s_dap_interface;

static uint8_t s_dap_out_buffer[DAP_USB_PACKET_SIZE];
static volatile uint32_t s_dap_out_length;
static volatile bool s_dap_packet_ready;
static volatile bool s_dap_usb_configured;
static volatile bool s_dap_out_armed;
static volatile bk_err_t s_dap_callback_error;
static uint8_t s_dap_hid_idle_duration;
static uint8_t s_dap_hid_protocol = 1;
static bool s_usb_switch_gpio_initialized;
static bool s_usb_device_ready;
static bool s_usb_bk_path_selected;

static const uint8_t s_dap_report_descriptor[] = {
    0x06, 0x00, 0xff,
    0x09, 0x01,
    0xa1, 0x01,
    0x09, 0x01,
    0x15, 0x00,
    0x26, 0xff, 0x00,
    0x95, 0x40,
    0x75, 0x08,
    0x81, 0x02,
    0x09, 0x01,
    0x15, 0x00,
    0x26, 0xff, 0x00,
    0x95, 0x40,
    0x75, 0x08,
    0x91, 0x02,
    0x09, 0x01,
    0x15, 0x00,
    0x26, 0xff, 0x00,
    0x95, 0x01,
    0x75, 0x08,
    0xb1, 0x02,
    0xc0,
};

static const uint8_t s_dap_usb_descriptor[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00,
                               DAP_USB_VID, DAP_USB_PID, 0x0100, 0x01),
    USB_CONFIG_DESCRIPTOR_INIT(DAP_USB_CONFIG_DESC_SIZE, 0x03, 0x01,
                               USB_CONFIG_BUS_POWERED, DAP_USB_MAX_POWER),
    0x09,
    USB_DESCRIPTOR_TYPE_INTERFACE,
    0x00,
    0x00,
    0x02,
    0x03,
    0x00,
    0x00,
    DAP_USB_HID_INTERFACE_STRING_INDEX,
    0x09,
    HID_DESCRIPTOR_TYPE_HID,
    0x00,
    0x01,
    0x00,
    0x01,
    0x22,
    sizeof(s_dap_report_descriptor),
    0x00,
    0x07,
    USB_DESCRIPTOR_TYPE_ENDPOINT,
    DAP_USB_IN_EP,
    0x03,
    WBVAL(DAP_USB_PACKET_SIZE),
    0x01,
    0x07,
    USB_DESCRIPTOR_TYPE_ENDPOINT,
    DAP_USB_OUT_EP,
    0x03,
    WBVAL(DAP_USB_PACKET_SIZE),
    0x01,
    CDC_ACM_DESCRIPTOR_INIT(0x01, 0x83, 0x04, 0x84,
                            DAP_USB_PACKET_SIZE, 0x00),
    USB_LANGID_INIT(DAP_USB_LANGID),
    0x16, USB_DESCRIPTOR_TYPE_STRING,
    'D', 0x00, 'A', 0x00, 'P', 0x00, 'L', 0x00, 'I', 0x00,
    'N', 0x00, 'K', 0x00, ' ', 0x00, 'P', 0x00, 'I', 0x00,
    0x24, USB_DESCRIPTOR_TYPE_STRING,
    'D', 0x00, 'A', 0x00, 'P', 0x00, 'L', 0x00, 'I', 0x00, 'N', 0x00, 'K', 0x00,
    ' ', 0x00, 'C', 0x00, 'M', 0x00, 'S', 0x00, 'I', 0x00, 'S', 0x00,
    '-', 0x00, 'D', 0x00, 'A', 0x00, 'P', 0x00,
    0x14, USB_DESCRIPTOR_TYPE_STRING,
    'D', 0x00, '0', 0x00, '0', 0x00, '0', 0x00, '-', 0x00, '0', 0x00, '0', 0x00, '0', 0x00, '1', 0x00,
    0x1a, USB_DESCRIPTOR_TYPE_STRING,
    'C', 0x00, 'M', 0x00, 'S', 0x00, 'I', 0x00, 'S', 0x00, '-', 0x00,
    'D', 0x00, 'A', 0x00, 'P', 0x00, ' ', 0x00, 'v', 0x00, '1', 0x00,
    0x00,
};

static struct usbd_endpoint s_dap_out_endpoint;
static struct usbd_endpoint s_dap_in_endpoint;

static int dap_hid_class_request(struct usb_setup_packet *setup,
                                 uint8_t **data, uint32_t *length)
{
    switch (setup->bRequest) {
    case HID_REQUEST_GET_REPORT:
        if (*data == NULL || *length == 0) {
            return -1;
        }
        (*data)[0] = 0;
        *length = 1;
        return 0;
    case HID_REQUEST_GET_IDLE:
        if (*data == NULL || *length == 0) {
            return -1;
        }
        (*data)[0] = s_dap_hid_idle_duration;
        *length = 1;
        return 0;
    case HID_REQUEST_GET_PROTOCOL:
        if (*data == NULL || *length == 0) {
            return -1;
        }
        (*data)[0] = s_dap_hid_protocol;
        *length = 1;
        return 0;
    case HID_REQUEST_SET_REPORT:
        if (HI_BYTE(setup->wValue) == HID_REPORT_OUTPUT &&
            *data != NULL && *length > 0) {
            uint32_t report_length = *length;
            if (report_length > DAP_USB_PACKET_SIZE) {
                report_length = DAP_USB_PACKET_SIZE;
            }
            memcpy(s_dap_out_buffer, *data, report_length);
            s_dap_out_length = report_length;
            s_dap_packet_ready = true;
            (void)rtos_set_semaphore(&s_dap_work_semaphore);
        }
        return 0;
    case HID_REQUEST_SET_IDLE:
        s_dap_hid_idle_duration = HI_BYTE(setup->wValue);
        return 0;
    case HID_REQUEST_SET_PROTOCOL:
        s_dap_hid_protocol = LO_BYTE(setup->wValue);
        return 0;
    default:
        return -1;
    }
}

static void dap_usb_out_callback(uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    if (nbytes > DAP_USB_PACKET_SIZE) {
        nbytes = DAP_USB_PACKET_SIZE;
    }
    s_dap_out_length = nbytes;
    s_dap_packet_ready = true;
    s_dap_out_armed = false;

    if (rtos_set_semaphore(&s_dap_work_semaphore) != BK_OK) {
        s_dap_callback_error = BK_FAIL;
    }
}

static void dap_usb_in_callback(uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    (void)nbytes;
    if (rtos_set_semaphore(&s_dap_tx_semaphore) != BK_OK) {
        s_dap_callback_error = BK_FAIL;
    }
}

static void dap_usb_notify(uint8_t event, void *arg)
{
    (void)arg;
    if (event == USBD_EVENT_CONFIGURED) {
        s_dap_usb_configured = true;
        s_dap_out_armed = false;
        (void)rtos_set_semaphore(&s_dap_work_semaphore);
    } else if (event == USBD_EVENT_RESET ||
               event == USBD_EVENT_DISCONNECTED) {
        s_dap_usb_configured = false;
        s_dap_out_armed = false;
        s_dap_packet_ready = false;
    }
}

static void dap_usb_arm_out_endpoint(void)
{
    if (!s_dap_usb_configured || s_dap_out_armed) {
        return;
    }

    int result = usbd_ep_start_read(DAP_USB_OUT_EP, s_dap_out_buffer,
                                    DAP_USB_PACKET_SIZE);
    if (result == 0) {
        s_dap_out_armed = true;
    } else {
        BK_LOGE(TAG, "Unable to arm CMSIS-DAP OUT endpoint: %d\r\n", result);
    }
}

static void dap_usb_soft_connect(bool enable)
{
    volatile uint8_t *power = (volatile uint8_t *)(USB_BASE +
                                                   DAP_USB_MUSB_POWER_OFFSET);

    /* The CH340 and the BK7258 both pull D+ high. Switching the TS3USB221
     * mux alone therefore produces no disconnect edge at the host, so the
     * host keeps the previous device and never re-enumerates. Toggle the
     * BK7258 soft-connect bit to create an explicit detach/attach window. */
    if (enable) {
        *power |= DAP_USB_POWER_SOFTCONN;
    } else {
        *power &= (uint8_t)~DAP_USB_POWER_SOFTCONN;
    }
}

static void dap_worker_thread(beken_thread_arg_t arg)
{
    (void)arg;

    for (;;) {
        bk_err_t wait_result = rtos_get_semaphore(&s_dap_work_semaphore, 100);
        if (wait_result != BK_OK && wait_result != kTimeoutErr) {
            BK_LOGE(TAG, "CMSIS-DAP worker wait failed: %d\r\n", wait_result);
            continue;
        }

        if (s_dap_callback_error != BK_OK) {
            BK_LOGE(TAG, "CMSIS-DAP endpoint callback failed: %d\r\n",
                    s_dap_callback_error);
            s_dap_callback_error = BK_OK;
        }

        if (!s_dap_usb_configured && swo_capture_is_active()) {
            bk_err_t stop_result = swo_capture_stop();
            if (stop_result != BK_OK) {
                BK_LOGE(TAG, "SWO capture stop failed: %d\r\n", stop_result);
            }
        }

        if (s_dap_packet_ready) {
            dap_usb_packet_t packet = {0};
            uint8_t response[DAP_USB_PACKET_SIZE] = {0};
            packet.length = s_dap_out_length;
            memcpy(packet.data, s_dap_out_buffer, packet.length);
            s_dap_packet_ready = false;

            cmsis_dap_process_packet(packet.data, packet.length, response);
            if (s_dap_usb_configured) {
                int result = usbd_ep_start_write(DAP_USB_IN_EP, response,
                                                 DAP_USB_PACKET_SIZE);
                if (result != 0) {
                    BK_LOGE(TAG, "CMSIS-DAP response send failed: %d\r\n",
                            result);
                } else {
                    result = rtos_get_semaphore(&s_dap_tx_semaphore, 2000);
                    if (result != BK_OK) {
                        BK_LOGE(TAG, "CMSIS-DAP response timed out: %d\r\n",
                                result);
                    }
                }
            }
        }

        dap_usb_arm_out_endpoint();
    }
}

static bk_err_t dap_usb_configure_switch(void)
{
    if (!s_usb_switch_gpio_initialized) {
        bk_err_t result = gpio_dev_unmap(USB_SWITCH_GPIO);
        if (result != BK_OK) {
            return result;
        }

        const gpio_config_t config = {
            .io_mode = GPIO_OUTPUT_ENABLE,
            .pull_mode = GPIO_PULL_DISABLE,
            .func_mode = GPIO_SECOND_FUNC_DISABLE,
        };

        result = bk_gpio_set_config(USB_SWITCH_GPIO, &config);
        if (result != BK_OK) {
            return result;
        }
        s_usb_switch_gpio_initialized = true;
    }

    return BK_OK;
}

static bk_err_t dap_usb_select_device_path(void)
{
    bk_err_t result = dap_usb_configure_switch();
    if (result == BK_OK) {
        result = bk_gpio_set_output_high(USB_SWITCH_GPIO);
    }
    if (result == BK_OK) {
        s_usb_bk_path_selected = true;
    }
    return result;
}

static bk_err_t dap_usb_select_ch340_path(void)
{
    bk_err_t result = dap_usb_configure_switch();
    if (result == BK_OK) {
        result = bk_gpio_set_output_low(USB_SWITCH_GPIO);
    }
    if (result == BK_OK) {
        s_usb_bk_path_selected = false;
    }
    return result;
}

bk_err_t dap_usb_set_route(bool use_bk_usb)
{
    bk_err_t result;

    if (use_bk_usb) {
        if (!s_usb_device_ready) {
            result = bk_usb_open(USB_DEVICE_MODE);
            if (result != BK_OK) {
                BK_LOGE(TAG, "USB Device initialization failed: %d\r\n", result);
                return result;
            }
            s_usb_device_ready = true;
        }

        /* Force a clean detach/attach on the BK7258 path. Both the CH340
         * and the BK7258 hold D+ high, so moving the mux alone gives the
         * host no disconnect edge and it keeps the previous device. */
        dap_usb_soft_connect(false);
        result = dap_usb_select_device_path();
        if (result != BK_OK) {
            dap_usb_soft_connect(true);
            return result;
        }
        rtos_delay_milliseconds(DAP_USB_RECONNECT_MS);
        dap_usb_soft_connect(true);
        return BK_OK;
    }

    /* Keep the BK device stack initialized and drop its D+ pull-up before
     * moving the mux to CH340, so the host sees a real detach and then
     * enumerates the CH340 cleanly. Calling bk_usb_close() here would crash
     * because it unconditionally tears down the host stack and dereferences
     * a NULL roothub (host mode was never initialized). */
    dap_usb_soft_connect(false);
    rtos_delay_milliseconds(DAP_USB_RECONNECT_MS);
    result = dap_usb_select_ch340_path();
    if (result != BK_OK) {
        return result;
    }
    return BK_OK;
}

bool dap_usb_is_bk_usb_selected(void)
{
    return s_usb_bk_path_selected;
}

bk_err_t cmsis_dap_init(void)
{
    bk_err_t result = swd_probe_init();
    if (result != BK_OK) {
        BK_LOGE(TAG, "SWD GPIO initialization failed: %d\r\n", result);
        return result;
    }

    result = swo_capture_init();
    if (result != BK_OK) {
        BK_LOGW(TAG, "CMSIS-DAP SWO unavailable: %d\r\n", result);
    }

    result = rtos_init_semaphore_ex(&s_dap_work_semaphore, 1, 0);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CMSIS-DAP work semaphore initialization failed: %d\r\n",
                result);
        return result;
    }

    result = rtos_init_semaphore_ex(&s_dap_tx_semaphore, 1, 0);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CMSIS-DAP TX semaphore initialization failed: %d\r\n",
                result);
        rtos_deinit_semaphore(&s_dap_work_semaphore);
        return result;
    }

    result = rtos_create_thread(&s_dap_worker_thread,
                                BEKEN_APPLICATION_PRIORITY,
                                "cmsis_dap",
                                dap_worker_thread,
                                DAP_WORKER_STACK_SIZE,
                                NULL);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CMSIS-DAP worker creation failed: %d\r\n", result);
        rtos_deinit_semaphore(&s_dap_tx_semaphore);
        rtos_deinit_semaphore(&s_dap_work_semaphore);
        return result;
    }

    usbd_desc_register(s_dap_usb_descriptor);
    s_dap_interface.class_interface_handler = dap_hid_class_request;
    s_dap_interface.class_endpoint_handler = NULL;
    s_dap_interface.vendor_handler = NULL;
    s_dap_interface.notify_handler = dap_usb_notify;
    s_dap_interface.hid_report_descriptor = s_dap_report_descriptor;
    s_dap_interface.hid_report_descriptor_len =
        sizeof(s_dap_report_descriptor);
    usbd_add_interface(&s_dap_interface);

    s_dap_out_endpoint.ep_cb = dap_usb_out_callback;
    s_dap_out_endpoint.ep_addr = DAP_USB_OUT_EP;
    usbd_add_endpoint(&s_dap_out_endpoint);

    s_dap_in_endpoint.ep_cb = dap_usb_in_callback;
    s_dap_in_endpoint.ep_addr = DAP_USB_IN_EP;
    usbd_add_endpoint(&s_dap_in_endpoint);

    result = can_usb_cdc_register();
    if (result != BK_OK) {
        BK_LOGE(TAG, "CAN CDC interface registration failed: %d\r\n", result);
        return result;
    }

    /* Power-on default is the CH340 route (P13 low). The BK7258 USB device
     * stack is still initialized now so that selecting "BK USB + CAN" from
     * the screen menu only has to flip P13 high; the host then sees D+
     * attach and enumerates. */
    result = dap_usb_select_ch340_path();
    if (result != BK_OK) {
        BK_LOGE(TAG, "USB switch selection failed: %d\r\n", result);
        return result;
    }

    result = bk_usb_open(USB_DEVICE_MODE);
    if (result != BK_OK) {
        BK_LOGE(TAG, "USB Device initialization failed: %d\r\n", result);
        return result;
    }

    s_usb_device_ready = true;
    BK_LOGI(TAG, "USB composite ready: CMSIS-DAP HID and CAN CDC ACM "
                 "(CH340 route selected at boot)\r\n");
    return BK_OK;
}
