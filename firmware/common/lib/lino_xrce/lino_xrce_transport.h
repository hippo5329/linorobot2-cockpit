// lino_xrce_transport.h -- Arduino custom transports for lino_xrce.
//
// Follows the official eProsima/Micro-XRCE-DDS-Client CustomTransports
// example (uxrCustomTransport open/close/write/read):
//   * Arduino Serial / USB-CDC: framing = true, non-blocking read with
//     timeout over a Stream (Serial by default).
//   * Arduino Wi-Fi UDP: framing = false, WiFiUDP to AGENT_IP:AGENT_PORT
//     (ESP32 and Pico W / Pico 2 W only).
// The POSIX UDP transport stays in lino_xrce_session.c for the host
// Sim MCU. Board builds select serial vs UDP at boot from the env
// partition (`transport`), via lino_xrce_compat.cpp -- never at compile
// time, so one binary serves both.
#ifndef LINO_XRCE_TRANSPORT_H
#define LINO_XRCE_TRANSPORT_H

#include <Arduino.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>
#include "lino_xrce_session.h"

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32) || defined(PICO_CYW43_SUPPORTED)
#include <WiFi.h>
#include <WiFiUdp.h>
#define LINO_XRCE_HAVE_WIFI_UDP 1
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    Stream *stream;      /* serial transport: Serial / linoConsoleStream() */
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
    WiFiUDP *udp;        /* UDP transport, or NULL for serial */
#endif
    IPAddress agent_ip;
    uint16_t agent_port;
    bool use_udp;
    bool udp_open;
} lino_xrce_arduino_transport_t;

void lino_xrce_arduino_transport_init_serial(lino_xrce_arduino_transport_t *ctx, Stream *stream);
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
void lino_xrce_arduino_transport_init_udp(lino_xrce_arduino_transport_t *ctx, WiFiUDP *udp,
                                          const char *agent_ip, uint16_t agent_port);
#endif

/* uxrCustomTransport callbacks (framing is set by the caller). */
bool lino_xrce_arduino_transport_open(uxrCustomTransport *transport);
bool lino_xrce_arduino_transport_close(uxrCustomTransport *transport);
size_t lino_xrce_arduino_transport_write(uxrCustomTransport *transport,
                                         const uint8_t *buf, size_t len, uint8_t *err);
size_t lino_xrce_arduino_transport_read(uxrCustomTransport *transport,
                                        uint8_t *buf, size_t len, int timeout, uint8_t *err);

#ifdef __cplusplus
}
#endif
#endif /* LINO_XRCE_TRANSPORT_H */
