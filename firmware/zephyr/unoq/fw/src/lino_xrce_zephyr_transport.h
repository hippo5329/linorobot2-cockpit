// lino_xrce_zephyr_transport.h -- Zephyr CustomTransports for lino_xrce.
//
// The UNO Q's STM32U585 talks to the QRB2210's MicroXRCEAgent over lpuart1
// (/dev/ttyHS1), the interrupt-driven byte stream in uart_link.cpp. This is
// the eProsima CustomTransports shape (open/close/write/read, framing=true
// for a byte stream), wired straight to linkBegin/linkWrite/linkRead -- not
// through the Arduino Serial shim, whose write() mirrors text to the RAM
// console and whose readBytes() is a Stream convenience. The session code
// above the transport (lino_xrce_session.c) is unchanged.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t baud;   /* lpuart1 rate, from the env block's `baud` (default 4000000) */
    bool opened;
} lino_xrce_zephyr_transport_t;

void lino_xrce_zephyr_transport_init(lino_xrce_zephyr_transport_t *ctx, uint32_t baud);

/* uxrCustomTransport callbacks (framing=true, set by the caller). */
bool lino_xrce_zephyr_transport_open(uxrCustomTransport *transport);
bool lino_xrce_zephyr_transport_close(uxrCustomTransport *transport);
size_t lino_xrce_zephyr_transport_write(uxrCustomTransport *transport,
                                        const uint8_t *buf, size_t len, uint8_t *err);
size_t lino_xrce_zephyr_transport_read(uxrCustomTransport *transport,
                                       uint8_t *buf, size_t len, int timeout, uint8_t *err);

#ifdef __cplusplus
}
#endif
