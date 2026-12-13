#include "can_tool.h"
#include "can_usb_cdc.h"

#include <components/cherryusb/usb_cdc.h>
#include <components/cherryusb/usbd_core.h>
#include <components/log.h>
#include <common/bk_kernel_err.h>
#include <os/os.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define TAG "can_usb_cdc"

#define CAN_CDC_OUT_EP 0x04
#define CAN_CDC_IN_EP 0x84
#define CAN_CDC_MAX_PACKET_SIZE 64
#define CAN_CDC_LINE_BUFFER_SIZE 128
#define CAN_CDC_RESPONSE_SIZE 256
#define CAN_CDC_WORKER_STACK_SIZE 3072
#define CAN_CDC_TX_TIMEOUT_MS 2000

static struct usbd_interface s_cdc_control_interface;
static struct usbd_interface s_cdc_data_interface;
static struct usbd_endpoint s_cdc_out_endpoint;
static struct usbd_endpoint s_cdc_in_endpoint;
static beken_thread_t s_cdc_worker_thread;
static beken_semaphore_t s_cdc_work_semaphore;
static beken_semaphore_t s_cdc_tx_semaphore;
static struct cdc_line_coding s_cdc_line_coding = {
    .dwDTERate = 115200,
    .bCharFormat = 0,
    .bParityType = 0,
    .bDataBits = 8,
};

static uint8_t s_cdc_out_buffer[CAN_CDC_MAX_PACKET_SIZE];
static char s_cdc_tx_buffer[CAN_CDC_RESPONSE_SIZE];
static char s_cdc_line_buffer[CAN_CDC_LINE_BUFFER_SIZE];
static volatile uint32_t s_cdc_out_length;
static volatile bool s_cdc_packet_ready;
static volatile bool s_cdc_usb_configured;
static volatile bool s_cdc_out_armed;
static volatile bool s_cdc_tx_pending;
static volatile bk_err_t s_cdc_callback_error;
static bool s_cdc_initialized;
static bool s_cdc_line_overflow;
static size_t s_cdc_line_length;

static int can_cdc_class_request(struct usb_setup_packet *setup,
                                 uint8_t **data, uint32_t *length)
{
    if (setup == NULL || data == NULL || length == NULL) {
        return -1;
    }

    switch (setup->bRequest) {
    case CDC_REQUEST_SET_LINE_CODING:
        if (setup->wLength != sizeof(s_cdc_line_coding) ||
            *data == NULL || *length < sizeof(s_cdc_line_coding)) {
            return -1;
        }
        memcpy(&s_cdc_line_coding, *data, sizeof(s_cdc_line_coding));
        return 0;
    case CDC_REQUEST_GET_LINE_CODING:
        if (*data == NULL || *length < sizeof(s_cdc_line_coding)) {
            return -1;
        }
        memcpy(*data, &s_cdc_line_coding, sizeof(s_cdc_line_coding));
        *length = sizeof(s_cdc_line_coding);
        return 0;
    case CDC_REQUEST_SET_CONTROL_LINE_STATE:
        return 0;
    case CDC_REQUEST_SEND_BREAK:
        return 0;
    default:
        return -1;
    }
}

static void can_cdc_out_callback(uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    if (nbytes > sizeof(s_cdc_out_buffer)) {
        s_cdc_callback_error = BK_ERR_PARAM;
        nbytes = sizeof(s_cdc_out_buffer);
    }

    s_cdc_out_length = nbytes;
    s_cdc_packet_ready = true;
    s_cdc_out_armed = false;
    if (rtos_set_semaphore(&s_cdc_work_semaphore) != BK_OK) {
        s_cdc_callback_error = BK_FAIL;
    }
}

static void can_cdc_in_callback(uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    (void)nbytes;
    s_cdc_tx_pending = false;
    if (rtos_set_semaphore(&s_cdc_tx_semaphore) != BK_OK) {
        s_cdc_callback_error = BK_FAIL;
    }
}

static void can_cdc_notify(uint8_t event, void *arg)
{
    (void)arg;
    if (event == USBD_EVENT_CONFIGURED) {
        s_cdc_usb_configured = true;
        s_cdc_out_armed = false;
        s_cdc_line_length = 0;
        s_cdc_line_overflow = false;
        (void)rtos_set_semaphore(&s_cdc_work_semaphore);
    } else if (event == USBD_EVENT_RESET ||
               event == USBD_EVENT_DISCONNECTED) {
        s_cdc_usb_configured = false;
        s_cdc_out_armed = false;
        s_cdc_packet_ready = false;
        s_cdc_tx_pending = false;
        s_cdc_line_length = 0;
        s_cdc_line_overflow = false;
    }
}

static void can_cdc_arm_out_endpoint(void)
{
    if (!s_cdc_usb_configured || s_cdc_out_armed) {
        return;
    }

    int result = usbd_ep_start_read(CAN_CDC_OUT_EP, s_cdc_out_buffer,
                                    sizeof(s_cdc_out_buffer));
    if (result == 0) {
        s_cdc_out_armed = true;
    } else {
        BK_LOGE(TAG, "Unable to arm CDC OUT endpoint: %d\r\n", result);
    }
}

static bk_err_t can_cdc_send_response(const char *response)
{
    size_t length = strlen(response);
    if (length == 0) {
        return BK_OK;
    }
    if (!s_cdc_usb_configured) {
        return BK_ERR_NO_DEV;
    }
    if (s_cdc_tx_pending || length > sizeof(s_cdc_tx_buffer)) {
        return BK_ERR_BUSY;
    }

    while (rtos_get_semaphore(&s_cdc_tx_semaphore, 0) == BK_OK) {
    }

    memcpy(s_cdc_tx_buffer, response, length);
    s_cdc_tx_pending = true;
    int result = usbd_ep_start_write(CAN_CDC_IN_EP,
                                     (const uint8_t *)s_cdc_tx_buffer,
                                     (uint32_t)length);
    if (result != 0) {
        s_cdc_tx_pending = false;
        BK_LOGE(TAG, "CDC response send failed: %d\r\n", result);
        return BK_FAIL;
    }

    bk_err_t wait_result = rtos_get_semaphore(&s_cdc_tx_semaphore,
                                               CAN_CDC_TX_TIMEOUT_MS);
    if (wait_result != BK_OK) {
        BK_LOGE(TAG, "CDC response timed out: %d\r\n", wait_result);
        return wait_result;
    }
    return BK_OK;
}

static void can_cdc_process_line(void)
{
    if (s_cdc_line_overflow) {
        bk_err_t result = can_cdc_send_response("ERR command line too long\r\n");
        if (result != BK_OK && result != BK_ERR_NO_DEV) {
            BK_LOGE(TAG, "Unable to report oversized CDC command: %d\r\n",
                    result);
        }
    } else if (s_cdc_line_length > 0) {
        char response[CAN_CDC_RESPONSE_SIZE] = {0};
        s_cdc_line_buffer[s_cdc_line_length] = '\0';
        can_tool_process_command(s_cdc_line_buffer, response,
                                 sizeof(response));
        bk_err_t result = can_cdc_send_response(response);
        if (result != BK_OK && result != BK_ERR_NO_DEV) {
            BK_LOGE(TAG, "Unable to return CAN command response: %d\r\n",
                    result);
        }
    }

    s_cdc_line_length = 0;
    s_cdc_line_overflow = false;
}

static void can_cdc_process_packet(const uint8_t *data, uint32_t length)
{
    for (uint32_t i = 0; i < length; ++i) {
        uint8_t value = data[i];
        if (value == '\r' || value == '\n') {
            can_cdc_process_line();
        } else if (value == '\b' || value == 0x7f) {
            if (!s_cdc_line_overflow && s_cdc_line_length > 0) {
                --s_cdc_line_length;
            }
        } else if (value == '\t' || (value >= 0x20 && value <= 0x7e)) {
            if (!s_cdc_line_overflow) {
                if (s_cdc_line_length < sizeof(s_cdc_line_buffer) - 1) {
                    s_cdc_line_buffer[s_cdc_line_length++] =
                        value == '\t' ? ' ' : (char)value;
                } else {
                    s_cdc_line_overflow = true;
                }
            }
        }
    }
}

static void can_cdc_worker_thread(beken_thread_arg_t arg)
{
    (void)arg;

    for (;;) {
        bk_err_t wait_result = rtos_get_semaphore(&s_cdc_work_semaphore,
                                                   BEKEN_WAIT_FOREVER);
        if (wait_result != BK_OK) {
            BK_LOGE(TAG, "CDC worker wait failed: %d\r\n", wait_result);
            continue;
        }

        if (s_cdc_callback_error != BK_OK) {
            BK_LOGE(TAG, "CDC endpoint callback failed: %d\r\n",
                    s_cdc_callback_error);
            s_cdc_callback_error = BK_OK;
        }

        if (s_cdc_packet_ready) {
            uint8_t packet[CAN_CDC_MAX_PACKET_SIZE];
            uint32_t length = s_cdc_out_length;
            memcpy(packet, s_cdc_out_buffer, length);
            s_cdc_packet_ready = false;
            can_cdc_process_packet(packet, length);
        }

        can_cdc_arm_out_endpoint();
    }
}

bk_err_t can_usb_cdc_register(void)
{
    if (s_cdc_initialized) {
        return BK_OK;
    }

    bk_err_t result = rtos_init_semaphore_ex(&s_cdc_work_semaphore, 1, 0);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CDC work semaphore initialization failed: %d\r\n",
                result);
        return result;
    }

    result = rtos_init_semaphore_ex(&s_cdc_tx_semaphore, 1, 0);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CDC TX semaphore initialization failed: %d\r\n",
                result);
        rtos_deinit_semaphore(&s_cdc_work_semaphore);
        return result;
    }

    s_cdc_control_interface.class_interface_handler = can_cdc_class_request;
    s_cdc_control_interface.notify_handler = can_cdc_notify;
    usbd_add_interface(&s_cdc_control_interface);
    usbd_add_interface(&s_cdc_data_interface);

    s_cdc_out_endpoint.ep_cb = can_cdc_out_callback;
    s_cdc_out_endpoint.ep_addr = CAN_CDC_OUT_EP;
    usbd_add_endpoint(&s_cdc_out_endpoint);

    s_cdc_in_endpoint.ep_cb = can_cdc_in_callback;
    s_cdc_in_endpoint.ep_addr = CAN_CDC_IN_EP;
    usbd_add_endpoint(&s_cdc_in_endpoint);

    result = rtos_create_thread(&s_cdc_worker_thread,
                                BEKEN_APPLICATION_PRIORITY,
                                "can_usb_cdc",
                                can_cdc_worker_thread,
                                CAN_CDC_WORKER_STACK_SIZE,
                                NULL);
    if (result != BK_OK) {
        BK_LOGE(TAG, "CDC worker creation failed: %d\r\n", result);
        rtos_deinit_semaphore(&s_cdc_tx_semaphore);
        rtos_deinit_semaphore(&s_cdc_work_semaphore);
        return result;
    }

    s_cdc_initialized = true;
    return BK_OK;
}
