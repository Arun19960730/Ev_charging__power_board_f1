#include "interface_usb.h"
#include "ascii_protocol.h"
#include "usbd_cdc_if.h"
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

USBStats_t usb_stats_ = {0};

static uint8_t rx_ring_buffer[USB_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair) {
    (void)endpoint_pair;
    if (buf == NULL || len == 0) return;

    usb_stats_.rx_cnt += len;

    for (uint32_t i = 0; i < len; i++) {
        uint16_t next_head = (uint16_t)((rx_head + 1) % USB_RX_BUFFER_SIZE);
        if (next_head != rx_tail) {
            rx_ring_buffer[rx_head] = buf[i];
            rx_head = next_head;
        } else {
            usb_stats_.tx_overrun_cnt++;
        }
    }
}

void usb_update(void) {
    uint8_t chunk[64];
    uint16_t count = 0;

    while (rx_head != rx_tail && count < sizeof(chunk)) {
        chunk[count++] = rx_ring_buffer[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1) % USB_RX_BUFFER_SIZE);
    }

    if (count > 0) {
        ASCII_protocol_parse_stream(chunk, count);
    }
}

int usb_write(const uint8_t *buffer, size_t length) {
    if (length == 0 || buffer == NULL) return 0;

    uint32_t start = HAL_GetTick();
    while (CDC_Transmit_FS((uint8_t*)buffer, (uint16_t)length) == USBD_BUSY) {
        if ((HAL_GetTick() - start) > 50) {
            usb_stats_.tx_overrun_cnt++;
            return -1;
        }
    }
    usb_stats_.tx_cnt += length;
    return 0;
}

void usb_printf(const char *fmt, ...) {
    char buf[USB_TX_BUFFER_SIZE];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

    if (len > 0) {
        if (len > (int)sizeof(buf)) len = (int)sizeof(buf);
        usb_write((const uint8_t*)buf, (size_t)len);
    }
}

void respond(bool include_checksum, const char *fmt, ...) {
    char response[USB_TX_BUFFER_SIZE];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(response, sizeof(response) - 16, fmt, args);
    va_end(args);

    if (len < 0) return;
    if (len > (int)(sizeof(response) - 16)) len = (int)(sizeof(response) - 16);

    if (include_checksum) {
        uint8_t checksum = 0;
        for (int i = 0; i < len; ++i) {
            checksum ^= (uint8_t)response[i];
        }
        int cs_len = snprintf(response + len, sizeof(response) - len, "*%u", checksum);
        if (cs_len > 0) len += cs_len;
    }

    if (len + 2 < (int)sizeof(response)) {
        response[len++] = '\r';
        response[len++] = '\n';
        response[len] = '\0';
    }

    usb_write((const uint8_t*)response, (size_t)len);
}

