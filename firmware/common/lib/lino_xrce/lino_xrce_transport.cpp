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
    /* Serial TX through a 4096-byte staging buffer, chunked by
     * availableForWrite(). The Pico/Pico 2 TinyUSB CDC FIFO
     * (CFG_TUD_CDC_RX/TX_BUFSIZE) is 256 B and is compiled into the
     * prebuilt framework-arduinopico libpico.a (_cdcd_itf is 0x248 B
     * = 72 B overhead + 256 + 256 in both rp2040 and rp2350 libpico.a),
     * so a tusb_config.h / -D override cannot resize it -- verified
     * with arm-none-eabi-nm -S on firmware.elf. What this layer can
     * do is stop handing SerialUSB::write() a whole XRCE frame and
     * busy-waiting on its 1 s internal loop: stage up to 4096 B,
     * write only what availableForWrite() says the (interrupt-driven
     * USB) FIFO can take, and yield 50 us between chunks so tud_task()
     * (called from availableForWrite()) and other tasks run. The
     * stream here is the raw SerialUSB / HardwareSerial object
     * (linoConsoleStream() -> raw()), whose availableForWrite() is
     * the real FIFO free-space count, not the Stream base default. */
    static uint8_t tx_stage[4096];
    size_t sent_total = 0;
    /* Bounded safety timeout for the whole write: if the host is
     * unplugged (or the TinyUSB FIFO never drains) availableForWrite()
     * stays 0 forever, and an unbounded wait would hang the control
     * loop. Give up after 50 ms and report the partial count, exactly
     * as a stream refusal (w == 0) already does. */
    const uint32_t tx_deadline_start = millis();
    while (sent_total < len) {
        size_t chunk = len - sent_total;
        if (chunk > sizeof(tx_stage)) chunk = sizeof(tx_stage);
        memcpy(tx_stage, buf + sent_total, chunk);
        size_t staged = 0;
        while (staged < chunk) {
            int avail = ctx->stream->availableForWrite();
            if (avail <= 0) {
                if ((int32_t)(millis() - tx_deadline_start) >= 50) break;
                delayMicroseconds(50);
                yield();
                continue;
            }
            size_t want = chunk - staged;
            if ((size_t)avail < want) want = (size_t)avail;
            size_t w = ctx->stream->write(tx_stage + staged, want);
            if (w == 0) break; /* stream refused: report partial, do not spin */
            staged += w;
        }
        sent_total += staged;
        if (staged < chunk) break;
    }
    return sent_total;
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
         * must still drain a datagram already waiting). A zero timeout
         * returns immediately; a positive one polls at 50 us granularity
         * instead of delay(1), which slept 1-2 ms for a 1 ms timeout. */
        if (timeout <= 0) {
            (void)ctx->udp->parsePacket();
            return ctx->udp->available() ? ctx->udp->read(buf, len) : 0;
        }
        const uint32_t start = millis();
        while (ctx->udp->available() == 0 && ctx->udp->parsePacket() == 0) {
            if ((int32_t)(millis() - start) >= timeout) break;
            delayMicroseconds(50);
            yield();
        }
        return ctx->udp->available() ? ctx->udp->read(buf, len) : 0;
    }
#endif
    if (!ctx->stream) return 0;
    /* Non-blocking read with timeout: poll available(), then read what
     * arrived, instead of blocking in readBytes() for the full length.
     * timeout <= 0 returns immediately (no delay at all); timeout > 0
     * polls at 50 us granularity with yield() instead of delay(1), so
     * a 1 ms timeout does not sleep 1-2 ms unnecessarily. */
    if (timeout <= 0) {
        if (ctx->stream->available() == 0) return 0;
    } else {
        const uint32_t start = millis();
        while (ctx->stream->available() == 0) {
            if ((int32_t)(millis() - start) >= timeout) return 0;
            delayMicroseconds(50);
            yield();
        }
    }
    size_t n = ctx->stream->available();
    if (n > len) n = len;
    return ctx->stream->readBytes(buf, n);
}

} /* extern "C" */
#endif /* !LINO_HOST */
