#ifndef __INTERFACE_USB_H
#define __INTERFACE_USB_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#define USB_RX_BUFFER_SIZE 512
#define USB_TX_BUFFER_SIZE 256

typedef struct {
    uint32_t rx_cnt;
    uint32_t tx_cnt;
    uint32_t tx_overrun_cnt;
} USBStats_t;

extern USBStats_t usb_stats_;

void usb_rx_process_packet(uint8_t *buf, uint32_t len, uint8_t endpoint_pair);
void usb_update(void);
int usb_write(const uint8_t *buffer, size_t length);
void usb_printf(const char *fmt, ...);
void respond(bool include_checksum, const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#endif /* __INTERFACE_USB_H */

