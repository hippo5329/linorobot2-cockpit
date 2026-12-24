// lino_xrce_zephyr_transport.cpp -- see lino_xrce_zephyr_transport.h.
#include "lino_xrce_zephyr_transport.h"

#include "uart_link.h"

extern "C" {

void lino_xrce_zephyr_transport_init(lino_xrce_zephyr_transport_t *ctx, uint32_t baud)
{
    ctx->baud = baud ? baud : 4000000U;
    ctx->opened = false;
}

bool lino_xrce_zephyr_transport_open(uxrCustomTransport *transport)
{
    lino_xrce_zephyr_transport_t *ctx =
        (lino_xrce_zephyr_transport_t *)transport->args;
    if (!ctx) return false;
    if (ctx->opened) return true;
    /* linkBegin is idempotent once started; Serial.begin() in setup() may
     * already have opened the link at the same baud. */
    ctx->opened = linkBegin(ctx->baud);
    return ctx->opened;
}

bool lino_xrce_zephyr_transport_close(uxrCustomTransport *transport)
{
    lino_xrce_zephyr_transport_t *ctx =
        (lino_xrce_zephyr_transport_t *)transport->args;
    if (!ctx) return false;
    /* Keep the link up: Serial (the boot banner, the tool escape) shares
     * lpuart1, and the session is rebuilt on reconnect without a reset. */
    ctx->opened = false;
    return true;
}

size_t lino_xrce_zephyr_transport_write(uxrCustomTransport *transport,
                                        const uint8_t *buf, size_t len, uint8_t *err)
{
    lino_xrce_zephyr_transport_t *ctx =
        (lino_xrce_zephyr_transport_t *)transport->args;
    (void)err;
    if (!ctx || !ctx->opened) return 0;
    return linkWrite(buf, len);
}

size_t lino_xrce_zephyr_transport_read(uxrCustomTransport *transport,
                                       uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
    lino_xrce_zephyr_transport_t *ctx =
        (lino_xrce_zephyr_transport_t *)transport->args;
    (void)err;
    if (!ctx || !ctx->opened) return 0;
    /* linkRead blocks on the RX semaphore up to the deadline and returns
     * whatever arrived; a zero/negative timeout is a non-blocking drain. */
    return linkRead(buf, len, timeout > 0 ? timeout : 0);
}

} /* extern "C" */
