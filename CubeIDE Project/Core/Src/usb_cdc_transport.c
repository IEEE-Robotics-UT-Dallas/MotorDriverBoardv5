/*
 * usb_cdc_transport.c
 *
 * micro-ROS custom transport over USB CDC-ACM (TinyUSB).
 * Replaces the old UART4 + GPDMA transport (dma_transport.c).
 *
 * The host sees a virtual COM port (/dev/ttyACM* on Linux, COMx on Windows);
 * run the agent with:  micro_ros_agent serial --dev /dev/ttyACM0
 * Baud rate is ignored by CDC, any value works.
 */

#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>

#include <stdbool.h>
#include <string.h>

#include "cmsis_os.h"
#include "tusb.h"
#include "usb_task.h"

#ifdef RMW_UXRCE_TRANSPORT_CUSTOM

/* Max time a single write may wait for the host to drain the TX FIFO. */
#define CDC_WRITE_TIMEOUT_MS  50

bool cubemx_transport_open(struct uxrCustomTransport * transport){
    (void) transport;

    /* The USB task may not have run yet; wait for the stack to come up. */
    while (!usb_stack_ready()) {
        osDelay(1);
    }

    /* Drop anything left over from a previous session. */
    tud_cdc_read_flush();
    tud_cdc_write_clear();
    return true;
}

bool cubemx_transport_close(struct uxrCustomTransport * transport){
    (void) transport;
    return true;
}

size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err){
    (void) transport;

    /* No host enumerated us, or the port isn't open (DTR low): drop the data
     * instead of letting it go stale in the FIFO. */
    if (!tud_cdc_connected()) {
        *err = 1;
        return 0;
    }

    size_t sent = 0;
    uint32_t idle_ms = 0;

    while (sent < len) {
        uint32_t n = tud_cdc_write(buf + sent, (uint32_t)(len - sent));
        sent += n;
        tud_cdc_write_flush();

        if (n == 0) {
            if (idle_ms++ >= CDC_WRITE_TIMEOUT_MS || !tud_cdc_connected()) {
                *err = 1;
                break;
            }
            osDelay(1);
        } else {
            idle_ms = 0;
        }
    }

    return sent;
}

size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err){
    (void) transport;
    (void) err;

    int ms_used = 0;
    while (tud_cdc_available() == 0 && ms_used < timeout) {
        osDelay(1);
        ms_used++;
    }

    return tud_cdc_read(buf, (uint32_t) len);
}

#endif //RMW_UXRCE_TRANSPORT_CUSTOM
