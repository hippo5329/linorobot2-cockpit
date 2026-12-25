"""RP2040 (``pico``) 43 Hz -> ~50 Hz fixes.

Three independent costs stacked on the 20 ms control period:

1. ``lino_xrce_session_publish()`` serialized every message twice --
   once into ``scratch`` to measure its length, once into the prepared
   stream buffer. On the RP2040 (no hardware FPU) that doubled the CDR
   cost of Odometry/Imu/MagneticField/BatteryState/Range/Env. It now
   serializes once into ``scratch`` and copies the bytes into the
   prepared buffer with ``ucdr_serialize_array_uint8_t()`` (a plain
   memcpy, no alignment for 1-byte elements). The copy is
   byte-identical because both buffers start at origin 0 / offset 0
   with ``last_data_size`` 0, so every alignment decision is made
   from the same state (see the comment in lino_xrce_session.c).
2. ``maybe_timer()`` set ``last_call_ns = now``, accumulating every
   1-3 ms of USB/CPU jitter as permanent rate loss (20 ms + 3 ms =
   23 ms -> 43 Hz). It now advances by exactly one period (fixed
   phase), re-anchoring to ``now`` only on the first tick or when
   more than two periods behind.
3. ``lino_xrce_arduino_transport_write()`` waited on
   ``availableForWrite()`` with no bound, so an unplugged host could
   hang the loop forever. It now gives up after 50 ms and reports
   the partial count. A later pass (2026-12-24) dropped the
   staging/``availableForWrite()`` poll entirely: ``SerialUSB::write()``
   already drains/flushes internally, and the poll ran once per
   42-byte framing chunk. The 50 ms bound is kept.

These are source-level guards in the style of
test_execute_every_n_ms_parens.py / test_lino_xrce_cdr.py; the
hardware proof is the bench hardware ``pico`` leg (odom/imu >= 47 Hz).
"""
import os
import subprocess
from pathlib import Path

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PREFIX = Path(os.environ.get("XRCE_NATIVE_PREFIX", Path.home() / "scratch/xrce-native/prefix"))


def _read(rel):
    with open(os.path.join(ROOT, rel), encoding="utf-8") as fh:
        return fh.read()


def _func(src, signature, next_signature=None):
    start = src.index(signature)
    end = src.index(next_signature, start) if next_signature else len(src)
    return src[start:end]


def test_session_publish_serializes_once_and_copies():
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_session.c")
    body = _func(src, "bool lino_xrce_session_publish",
                 "bool lino_xrce_session_spin")
    # Exactly one serialize() call: the measuring pass into scratch.
    assert body.count("serialize(&measure, msg)") == 1, body
    assert "serialize(&ub, msg)" not in body, body
    # The prepared buffer is filled by a single memcpy-style copy.
    assert "ucdr_serialize_array_uint8_t(&ub, scratch, len)" in body, body
    # Errors from both the prepare and the copy are checked.
    assert body.count("ucdr_buffer_has_error(&ub)") >= 2, body
    # Deferral semantics unchanged: flash only at the outermost level.
    assert "if (s->defer_depth == 0) uxr_flash_output_streams(&s->session);" in body
    # Alignment-safety rationale is recorded where the change lives.
    assert "origin 0 / offset 0" in body
    assert "last_data_size" in body


def test_maybe_timer_is_fixed_phase():
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_compat.cpp")
    body = _func(src, "static void maybe_timer", "/* How long a spin may wait")
    # Fixed phase: advance by one period from the previous schedule.
    assert "e->timer->last_call_ns = last + e->timer->period_ns;" in body, body
    # Re-anchor to now only on the first tick or >2 periods behind.
    assert "last == 0" in body, body
    assert "now - last > 2 * e->timer->period_ns" in body, body
    # The drifting assignment must not be the unconditional path:
    # it may only appear inside the re-anchor branch above.
    assert body.count("e->timer->last_call_ns = now;") == 1, body
    assert body.index("last == 0") < body.index("e->timer->last_call_ns = now;")
    assert body.index("e->timer->last_call_ns = now;") < body.index(
        "e->timer->last_call_ns = last + e->timer->period_ns;")
    # The callback still receives the previous scheduled time.
    assert "e->timer->callback(e->timer, last);" in body, body


def test_single_pass_copy_is_byte_identical_to_direct_serialize(tmp_path):
    """Compile the real serializers and prove the new publish path
    (serialize once into scratch, then ucdr_serialize_array_uint8_t
    into a fresh buffer) produces byte-identical output to serializing
    directly into a fresh buffer -- for the alignment-sensitive
    shapes: header string -> doubles (Odometry/Imu), floats -> uint8
    -> float sequences -> strings (BatteryState), uint8 -> floats
    (Range), and a uint32 sequence (UInt32MultiArray). Both buffers
    start at origin 0 / offset 0 with last_data_size 0, exactly as
    in lino_xrce_session_publish() and uxr_prepare_output_stream()."""
    if not (PREFIX / "lib/libmicrocdr.a").is_file():
        pytest.skip(f"Micro-CDR prefix not present: {PREFIX}")
    harness = tmp_path / "single_pass_harness.c"
    harness.write_text(r'''
#include <stdio.h>
#include <string.h>
#include "lino_xrce_msgs.h"
static char storage[8][32];
static int si;
static void set_str(lino_string_t *s, const char *v) {
    char *p = storage[si++ % 8]; snprintf(p, 32, "%s", v);
    s->data = (uint8_t *)p; s->size = strlen(v); s->capacity = 32;
}
static void set_header(std_msgs__msg__Header *h, const char *f) {
    h->stamp.sec = 1700000000; h->stamp.nanosec = 123456789; set_str(&h->frame_id, f);
}
/* Returns 0 iff direct == scratch+array-copy, byte for byte. */
static int check(const char *name, bool (*ser)(ucdrBuffer *, const void *), const void *msg) {
    uint8_t direct[8192], scratch[8192], copied[8192];
    ucdrBuffer ub; ucdr_init_buffer(&ub, direct, sizeof(direct));
    if (!ser(&ub, msg) || ucdr_buffer_has_error(&ub)) { printf("%s direct ERROR\n", name); return 1; }
    size_t len = ucdr_buffer_length(&ub);
    ucdrBuffer m; ucdr_init_buffer(&m, scratch, sizeof(scratch));
    if (!ser(&m, msg) || ucdr_buffer_has_error(&m)) { printf("%s scratch ERROR\n", name); return 1; }
    if (ucdr_buffer_length(&m) != len) { printf("%s length differs\n", name); return 1; }
    ucdrBuffer c; ucdr_init_buffer(&c, copied, sizeof(copied));
    if (!ucdr_serialize_array_uint8_t(&c, scratch, len) || ucdr_buffer_has_error(&c)) {
        printf("%s copy ERROR\n", name); return 1; }
    if (ucdr_buffer_length(&c) != len || memcmp(direct, copied, len) != 0) {
        printf("%s BYTES DIFFER\n", name); return 1; }
    printf("%s OK %zu\n", name, len); return 0;
}
int main(void) {
    int rc = 0;
    nav_msgs__msg__Odometry o; memset(&o, 0, sizeof(o));
    set_header(&o.header, "odom"); set_str(&o.child_frame_id, "base_link");
    o.pose.pose.position.x = 1.5; o.pose.pose.position.y = -2.25; o.pose.pose.position.z = 0.125;
    o.pose.pose.orientation.x = 0.1; o.pose.pose.orientation.y = -0.2;
    o.pose.pose.orientation.z = 0.3; o.pose.pose.orientation.w = 0.9;
    for (int i = 0; i < 36; i++) { o.pose.covariance[i] = i * 0.001; o.twist.covariance[i] = i * 0.0001; }
    o.twist.twist.linear.x = 0.5; o.twist.twist.angular.z = 1.25;
    rc |= check("Odometry", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Odometry, &o);
    sensor_msgs__msg__Imu im; memset(&im, 0, sizeof(im));
    set_header(&im.header, "imu_link");
    im.orientation.x = 0.1; im.orientation.y = -0.2; im.orientation.z = 0.3; im.orientation.w = 0.9;
    im.orientation_covariance[0] = 0.01; im.orientation_covariance[4] = 0.01; im.orientation_covariance[8] = 0.01;
    im.angular_velocity.x = 0.1; im.angular_velocity.y = 0.2; im.angular_velocity.z = -0.3;
    for (int i = 0; i < 9; i++) { im.angular_velocity_covariance[i] = 0.001; im.linear_acceleration_covariance[i] = 0.002; }
    im.linear_acceleration.z = 9.81;
    rc |= check("Imu", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Imu, &im);
    static float cv[2] = {12.1f, 12.2f}; static float ct[1] = {24.0f};
    sensor_msgs__msg__BatteryState b; memset(&b, 0, sizeof(b));
    set_header(&b.header, "base_link");
    b.voltage = 12.34f; b.temperature = 25.0f; b.current = -1.5f; b.charge = 100.5f;
    b.capacity = 2000.0f; b.design_capacity = 2200.0f; b.percentage = 0.75f;
    b.power_supply_status = 2; b.power_supply_health = 1; b.power_supply_technology = 1; b.present = true;
    b.cell_voltage.data = cv; b.cell_voltage.size = 2; b.cell_voltage.capacity = 2;
    b.cell_temperature.data = ct; b.cell_temperature.size = 1; b.cell_temperature.capacity = 1;
    set_str(&b.location, "chassis"); set_str(&b.serial_number, "SN-001");
    rc |= check("BatteryState", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_BatteryState, &b);
    sensor_msgs__msg__Range r; memset(&r, 0, sizeof(r));
    set_header(&r.header, "sonar_link");
    r.radiation_type = 0; r.field_of_view = 0.5f; r.min_range = 0.02f; r.max_range = 4.0f; r.range = 1.234f; r.variance = 0.01f;
    rc |= check("Range", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Range, &r);
    static uint32_t u32d[3] = {11, 22, 33};
    static std_msgs__msg__MultiArrayDimension dim;
    std_msgs__msg__UInt32MultiArray u32; memset(&u32, 0, sizeof(u32));
    set_str(&dim.label, "stats"); dim.size = 3; dim.stride = 3;
    u32.layout.dim.data = &dim; u32.layout.dim.size = 1; u32.layout.dim.capacity = 1;
    u32.data.data = u32d; u32.data.size = 3; u32.data.capacity = 3;
    rc |= check("UInt32MultiArray", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_UInt32MultiArray, &u32);
    return rc;
}
''')
    exe = tmp_path / "single_pass_harness"
    r = subprocess.run(
        ["gcc", "-std=c99", "-Wall", "-Wextra",
         "-I", os.path.join(ROOT, "firmware/common/lib/lino_xrce"),
         "-I", str(PREFIX / "include"),
         str(tmp_path / "single_pass_harness.c"),
         os.path.join(ROOT, "firmware/common/lib/lino_xrce/lino_xrce_msgs.c"),
         str(PREFIX / "lib/libmicrocdr.a"), "-o", str(exe)],
        capture_output=True, text=True)
    if r.returncode != 0:
        pytest.fail(f"gcc failed building single_pass_harness (prefix {PREFIX}):\n"
                    f"stdout:\n{r.stdout}\nstderr:\n{r.stderr}")
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    assert out.count(" OK ") == 5, out
    assert "BYTES DIFFER" not in out and "ERROR" not in out, out


def test_transport_write_has_bounded_50ms_timeout():
    src = _read("firmware/common/lib/lino_xrce/lino_xrce_transport.cpp")
    body = _func(src, "size_t lino_xrce_arduino_transport_write",
                 "size_t lino_xrce_arduino_transport_read")
    # Direct write: SerialUSB::write() already loops on
    # tud_cdc_write_available() with tud_task()/flush per chunk, so
    # the old 4096-byte staging + availableForWrite() poll (once per
    # 42-byte framing chunk) was redundant work. No staging buffer.
    assert "tx_stage" not in body
    assert "ctx->stream->availableForWrite()" not in body
    assert "ctx->stream->write(buf + sent_total, len - sent_total)" in body
    # 50 ms bound, wrap-safe, on the short-write retry path.
    assert "millis()" in body
    assert "(int32_t)(millis() - tx_deadline_start) >= 50" in body, body
    # A timed-out / refused write reports a partial count, not a spin.
    assert "if (w == 0) break;" in body
    assert "return sent_total;" in body


def test_pid_is_float_throughout():
    # All PID inputs are float; double state only paid software-FP
    # conversion on the RP2040 (no hardware FPU) every wheel/cycle.
    hdr = _read("firmware/common/lib/pid/pid.h")
    assert "float compute(float setpoint, float measured_value);" in hdr
    assert "double" not in hdr
    src = _read("firmware/common/lib/pid/pid.cpp")
    assert "float PID::compute" in src
    assert "double" not in src.split("float PID::compute")[1]


def test_odometry_yaw_only_fast_path_is_float():
    src = _read("firmware/common/lib/odometry/odometry.cpp")
    body = _func(src, "const void Odometry::euler_to_quat", None)
    # Yaw-only fast path (the only call site passes roll=pitch=0).
    assert "if (roll == 0.0f && pitch == 0.0f)" in body
    assert "q[0] = cosf(yaw * 0.5f);" in body
    assert "q[3] = sinf(yaw * 0.5f);" in body
    # No double trig left in update() or euler_to_quat().
    assert "cos(heading_)" not in src and "sin(heading_)" not in src
    assert "cos(yaw" not in body and "sin(yaw" not in body
    assert "cosf(heading_)" in src and "sinf(heading_)" in src
