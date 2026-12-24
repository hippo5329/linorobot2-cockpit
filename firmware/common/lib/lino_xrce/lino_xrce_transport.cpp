// lino_xrce_transport.cpp -- see lino_xrce_transport.h.
// Arduino-only: compiled into board (PlatformIO) builds, not the host
// native build (which uses the POSIX UDP transport in lino_xrce_session.c).
#if !defined(LINO_HOST)
#include "lino_xrce_transport.h"
#include <string.h>

extern "C" {

void lino_xrce_arduino_transport_init_serial(lino_xrce_arduino_transport_t *ctx, Stream *stream)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->stream = stream;
    ctx->use_udp = false;
}

#if defined(LINO_XRCE_HAVE_WIFI_UDP)
void lino_xrce_arduino_transport_init_udp(lino_xrce_arduino_transport_t *ctx, WiFiUDP *udp,
                                          const char *agent_ip, uint16_t agent_port)
{
    memset(ctx, 0, sizeof(*ctx));
    ctx->udp = udp;
    ctx->agent_ip.fromString(agent_ip ? agent_ip : "127.0.0.1");
    ctx->agent_port = agent_port ? agent_port : 8888;
    ctx->use_udp = true;
}
#endif

bool lino_xrce_arduino_transport_open(uxrCustomTransport *transport)
{
    lino_xrce_arduino_transport_t *ctx = (lino_xrce_arduino_transport_t *)transport->args;
    if (!ctx) return false;
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
    if (ctx->use_udp) {
        if (ctx->udp_open) return true;
        /* Ephemeral local port; the agent is addressed per-packet. */
        ctx->udp_open = (ctx->udp->begin(0) == 1);
        return ctx->udp_open;
    }
#endif
    return ctx->stream != NULL; /* the stream was begun in setup() */
}

bool lino_xrce_arduino_transport_close(uxrCustomTransport *transport)
{
    lino_xrce_arduino_transport_t *ctx = (lino_xrce_arduino_transport_t *)transport->args;
    if (!ctx) return false;
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
    if (ctx->use_udp && ctx->udp_open) {
        ctx->udp->stop();
        ctx->udp_open = false;
    }
#endif
    return true;
}

size_t lino_xrce_arduino_transport_write(uxrCustomTransport *transport,
                                         const uint8_t *buf, size_t len, uint8_t *err)
{
    lino_xrce_arduino_transport_t *ctx = (lino_xrce_arduino_transport_t *)transport->args;
    (void)err;
    if (!ctx) return 0;
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
    if (ctx->use_udp) {
        if (!ctx->udp_open && !lino_xrce_arduino_transport_open(transport)) return 0;
        size_t sent = 0;
        if (ctx->udp->beginPacket(ctx->agent_ip, ctx->agent_port)) {
            sent = ctx->udp->write(buf, len);
            sent = ctx->udp->endPacket() ? sent : 0;
        }
        /* Do NOT flush the UDP socket here: on ESP32 Arduino
         * NetworkUDP flush calls clear(), discarding the rx_buffer
         * (incoming XRCE replies) on every TX packet. */
        return sent;
    }
#endif
    if (!ctx->stream) return 0;
    return ctx->stream->write(buf, len);
}

size_t lino_xrce_arduino_transport_read(uxrCustomTransport *transport,
                                        uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
    lino_xrce_arduino_transport_t *ctx = (lino_xrce_arduino_transport_t *)transport->args;
    (void)err;
    if (!ctx) return 0;
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
    if (ctx->use_udp) {
        if (!ctx->udp_open && !lino_xrce_arduino_transport_open(transport)) return 0;
        /* Look at least once, then poll until the timeout (a zero timeout
         * must still drain a datagram already waiting). */
        const uint32_t start = millis();
        while (ctx->udp->available() == 0 && ctx->udp->parsePacket() == 0) {
            if ((int32_t)(millis() - start) >= timeout) break;
            delay(1);
        }
        return ctx->udp->available() ? ctx->udp->read(buf, len) : 0;
    }
#endif
    if (!ctx->stream) return 0;
    /* Non-blocking read with timeout: poll available(), then read what
     * arrived, instead of blocking in readBytes() for the full length. */
    const uint32_t start = millis();
    while (ctx->stream->available() == 0) {
        if ((int32_t)(millis() - start) >= timeout) return 0;
        delay(1);
    }
    size_t n = ctx->stream->available();
    if (n > len) n = len;
    return ctx->stream->readBytes(buf, n);
}

} /* extern "C" */
#endif /* !LINO_HOST */
