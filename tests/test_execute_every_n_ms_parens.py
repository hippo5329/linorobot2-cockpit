"""EXECUTE_EVERY_N_MS(MS, X) must parenthesize (MS) in its condition.

Without parentheses, a ternary argument expands as
``(uxr_millis() - init > udp) ? 1000 : 200`` -- always truthy -- so
``EXECUTE_EVERY_N_MS(udp ? AGENT_PING_UDP_MS : 200, ...)`` in loop()
fired ``rmw_uros_ping_agent(100, 1)`` (a full synchronous XRCE session
TIMESTAMP round-trip) on EVERY loop() iteration on every board. That
dropped the GenDrv from 83.5 Hz full telemetry / 327-552 Hz simple
messages to 39 Hz / 108 Hz. The same bug in EXECUTE_EVERY_N_MS_PHASED
would break any phased call with a ternary period.

Also guards the two sub-millisecond fixes that keep high-rate timers
from stalling: the serial transport read must not delay(1) on a
zero/1 ms timeout, and spin_wait_ms() must return 0 (not 1) when
less than 1 ms remains until the timer deadline.
"""
import os
import re

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _read(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as fh:
        return fh.read()


def _macro(src, name):
    m = re.search(rf"#define {re.escape(name)}\b(.*?)(?=^#define |\Z)", src, re.S | re.M)
    assert m, f"{name} not found"
    return m.group(1)


def test_execute_every_n_ms_parenthesizes_ms():
    body = _macro(_read("firmware/src/main.cpp"), "EXECUTE_EVERY_N_MS")
    assert "uxr_millis() - init > (MS)" in body, body
    assert "uxr_millis() - init > MS)" not in body.replace("> (MS)", ""), body


def test_execute_every_n_ms_phased_parenthesizes_ms():
    body = _macro(_read("firmware/src/main.cpp"), "EXECUTE_EVERY_N_MS_PHASED")
    assert "uxr_millis() - init > (MS)" in body, body
    assert "(int64_t)(MS)" in body and "(int64_t)(PHASE)" in body, body


def test_transport_read_has_no_delay_1_poll():
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_transport.cpp")
    assert not re.search(r"^\s*delay\(1\);", src, re.M), "transport read must not sleep 1 ms per poll"
    assert "delayMicroseconds(50)" in src
    assert "if (timeout <= 0)" in src


def test_transport_write_is_direct_with_50ms_bound():
    # Superseded the 4096-byte staging + availableForWrite() poll
    # (2026-12-24): SerialUSB::write() already drains/flushes
    # internally, so the poll only duplicated work per 42-byte
    # framing chunk. The 50 ms bound and partial-count return stay.
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_transport.cpp")
    assert "tx_stage" not in src
    assert "ctx->stream->availableForWrite()" not in src
    assert "ctx->stream->write(buf + sent_total, len - sent_total)" in src
    assert "(int32_t)(millis() - tx_deadline_start) >= 50" in src


def test_spin_wait_ms_returns_zero_below_one_ms():
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_compat.cpp")
    m = re.search(r"static int spin_wait_ms\(.*?\n\}\n", src, re.S)
    assert m, "spin_wait_ms not found"
    body = m.group(0)
    assert "return ms > 0 ? ms : 1" not in body, body
    assert "return (int)(wait_ns / 1000000);" in body, body
