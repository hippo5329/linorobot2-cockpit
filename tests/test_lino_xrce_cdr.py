"""Byte-for-byte CDR parity: lino_xrce (Micro-CDR) vs rclpy.serialization.

Builds firmware/common/lib/lino_xrce/tests/lino_xrce_cdr_dump against the
pinned Micro-CDR (firmware/xrce_pins.env) and compares every message's
serialized bytes against rclpy.serialization.serialize_message() (4-byte
CDR encapsulation header stripped) inside Jazzy, Lyrical and Rolling
containers. Also checks the dump's Twist/TwistStamped round-trip.

Env overrides:
  XRCE_NATIVE_PREFIX  installed Micro-CDR prefix (default ~/scratch/xrce-native/prefix)
  MICROCDR_PREFIX     alias for XRCE_NATIVE_PREFIX (takes precedence when set)
  XRCE_NATIVE_DUMP    prebuilt dump binary (default: built into a temp dir)
  XRCE_NATIVE_DISTROS comma list, default jazzy,lyrical,rolling
  XRCE_NATIVE_NO_DOCKER=1  skip container legs (host rclpy only, if present)
"""
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
DUMP_SRC = ROOT / "firmware/common/lib/lino_xrce/tests/lino_xrce_cdr_dump.c"
MSGS_C = ROOT / "firmware/common/lib/lino_xrce/lino_xrce_msgs.c"
MSGS_H_DIR = ROOT / "firmware/common/lib/lino_xrce"
PREFIX = Path(os.environ.get("MICROCDR_PREFIX") or os.environ.get(
    "XRCE_NATIVE_PREFIX", Path.home() / "scratch/xrce-native/prefix"))
DISTROS = os.environ.get("XRCE_NATIVE_DISTROS", "jazzy,lyrical,rolling").split(",")

RCLPY_SCRIPT = r'''
import rclpy
from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, MagneticField, BatteryState, Range, FluidPressure, Temperature, RelativeHumidity
from std_msgs.msg import Bool, UInt8MultiArray, UInt32MultiArray, MultiArrayDimension
from geometry_msgs.msg import Twist, TwistStamped

def hdr(frame):
    h = __import__("std_msgs.msg", fromlist=["Header"]).Header()
    h.stamp = Time(sec=1700000000, nanosec=123456789)
    h.frame_id = frame
    return h

def emit(name, msg):
    print(name, serialize_message(msg)[4:].hex())

o = Odometry(); o.header = hdr("odom"); o.child_frame_id = "base_link"
o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = 1.5, -2.25, 0.125
o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = 0.1, -0.2, 0.3, 0.9
o.pose.covariance = [i * 0.001 for i in range(36)]
o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = 0.5, -0.25, 0.0
o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = 0.0, 0.0, 1.25
o.twist.covariance = [i * 0.0001 for i in range(36)]
emit("Odometry", o)

im = Imu(); im.header = hdr("imu_link")
im.orientation.x, im.orientation.y, im.orientation.z, im.orientation.w = 0.1, -0.2, 0.3, 0.9
im.orientation_covariance = [0.01 if i in (0, 4, 8) else 0.0 for i in range(9)]
im.angular_velocity.x, im.angular_velocity.y, im.angular_velocity.z = 0.1, 0.2, -0.3
im.angular_velocity_covariance = [0.001] * 9
im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = 0.0, 0.0, 9.81
im.linear_acceleration_covariance = [0.002] * 9
emit("Imu", im)

mf = MagneticField(); mf.header = hdr("imu_link")
mf.magnetic_field.x, mf.magnetic_field.y, mf.magnetic_field.z = 0.0001, -0.0002, 0.0003
mf.magnetic_field_covariance = [0.001] * 9
emit("MagneticField", mf)

b = BatteryState(); b.header = hdr("base_link")
b.voltage, b.temperature, b.current, b.charge, b.capacity, b.design_capacity, b.percentage = 12.34, 25.0, -1.5, 100.5, 2000.0, 2200.0, 0.75
b.power_supply_status, b.power_supply_health, b.power_supply_technology, b.present = 2, 1, 1, True
b.cell_voltage, b.cell_temperature = [12.1, 12.2], [24.0]
b.location, b.serial_number = "chassis", "SN-001"
emit("BatteryState", b)

emit("Bool", Bool(data=True))

r = Range(); r.header = hdr("sonar_link")
r.radiation_type, r.field_of_view, r.min_range, r.max_range, r.range, r.variance = 0, 0.5, 0.02, 4.0, 1.234, 0.01
emit("Range", r)

fp = FluidPressure(); fp.header = hdr("base_link"); fp.fluid_pressure, fp.variance = 101325.0, 0.5
emit("FluidPressure", fp)
t = Temperature(); t.header = hdr("base_link"); t.temperature, t.variance = 23.5, 0.1
emit("Temperature", t)
h = RelativeHumidity(); h.header = hdr("base_link"); h.relative_humidity, h.variance = 0.45, 0.01
emit("RelativeHumidity", h)

u8 = UInt8MultiArray()
u8.layout.dim = [MultiArrayDimension(label="scan", size=4, stride=4)]
u8.layout.data_offset = 0
u8.data = [0, 1, 2, 255]
emit("UInt8MultiArray", u8)

u32 = UInt32MultiArray()
u32.layout.dim = [MultiArrayDimension(label="stats", size=3, stride=3)]
u32.layout.data_offset = 0
u32.data = [11, 22, 33]
emit("UInt32MultiArray", u32)

tw = Twist()
tw.linear.x, tw.linear.y, tw.linear.z = 0.5, -0.25, 0.0
tw.angular.x, tw.angular.y, tw.angular.z = 0.0, 0.0, 1.25
emit("Twist", tw)

ts = TwistStamped(); ts.header = hdr("base_link"); ts.twist = tw
emit("TwistStamped", ts)
'''


# --- alignment-padding masking -------------------------------------------
# Neither Micro-CDR (ucdr_align_to only advances the iterator) nor FastCDR
# (rosidl) zero-fills CDR alignment padding: rclpy's padding bytes are
# stale buffer contents (observed: 0x64, "link\0es", ...). Padding carries
# no data and is skipped on deserialize, so parity is checked on every
# non-padding byte plus total length. The walker mirrors ucdr's rule:
# align only when the next type is larger than the previous one.
def _align(pos, size, last):
    if size > last:
        return (size - (pos % size)) & (size - 1)
    return 0

class _Walk:
    def __init__(self, data):
        self.d = bytearray(data); self.pos = 0; self.last = 0
    def prim(self, size):
        pad = _align(self.pos, size, self.last)
        for i in range(pad): self.d[self.pos + i] = 0
        self.pos += pad + size; self.last = size
    def arr(self, size, n):
        pad = _align(self.pos, size, self.last)
        for i in range(pad): self.d[self.pos + i] = 0
        self.pos += pad + n * size; self.last = size
    def string(self):
        self.prim(4)
        n = int.from_bytes(self.d[self.pos - 4:self.pos], "little")
        self.pos += n; self.last = 1
    def seq(self, size):
        self.prim(4)
        n = int.from_bytes(self.d[self.pos - 4:self.pos], "little")
        self.arr(size, n)
    def done(self):
        assert self.pos == len(self.d), f"walk ended at {self.pos} of {len(self.d)}"

def _layout(w):
    w.prim(4)
    n = int.from_bytes(w.d[w.pos - 4:w.pos], "little")
    for _ in range(n):
        w.string(); w.prim(4); w.prim(4)
    w.prim(4)  # data_offset

def _hdr(w): w.prim(4); w.prim(4); w.string()
def _vec3(w): w.prim(8); w.prim(8); w.prim(8)
def _quat(w): w.prim(8); w.prim(8); w.prim(8); w.prim(8)
def _twist(w): _vec3(w); _vec3(w)
def _pose(w): _vec3(w); _quat(w)

SCHEMAS = {
    "Odometry": lambda w: (_hdr(w), w.string(), _pose(w), w.arr(8, 36), _twist(w), w.arr(8, 36)),
    "Imu": lambda w: (_hdr(w), _quat(w), w.arr(8, 9), _vec3(w), w.arr(8, 9), _vec3(w), w.arr(8, 9)),
    "MagneticField": lambda w: (_hdr(w), _vec3(w), w.arr(8, 9)),
    "BatteryState": lambda w: (_hdr(w), w.prim(4), w.prim(4), w.prim(4), w.prim(4), w.prim(4),
                               w.prim(4), w.prim(4), w.prim(1), w.prim(1), w.prim(1), w.prim(1),
                               w.seq(4), w.seq(4), w.string(), w.string()),
    "Bool": lambda w: w.prim(1),
    "Range": lambda w: (_hdr(w), w.prim(1), w.prim(4), w.prim(4), w.prim(4), w.prim(4), w.prim(4)),
    "FluidPressure": lambda w: (_hdr(w), w.prim(8), w.prim(8)),
    "Temperature": lambda w: (_hdr(w), w.prim(8), w.prim(8)),
    "RelativeHumidity": lambda w: (_hdr(w), w.prim(8), w.prim(8)),
    "UInt8MultiArray": lambda w: (_layout(w), w.seq(1)),
    "UInt32MultiArray": lambda w: (_layout(w), w.seq(4)),
    "Twist": _twist,
    "TwistStamped": lambda w: (_hdr(w), _twist(w)),
}

def masked(hexstr, name):
    w = _Walk(bytes.fromhex(hexstr))
    SCHEMAS[name](w)
    w.done()
    return bytes(w.d).hex()

def build_dump(tmp_path):
    exe = os.environ.get("XRCE_NATIVE_DUMP")
    if exe:
        return Path(exe)
    # libmicrocdr.a is a dev-box artifact, not in the repo: CI containers
    # have no ~/scratch/xrce-native/prefix (and run as root, so the
    # default resolves to /root/scratch/...). Skip cleanly instead of
    # failing the whole checks job on a missing external prefix.
    if not (PREFIX / "lib/libmicrocdr.a").is_file() or not (PREFIX / "include/ucdr/microcdr.h").is_file():
        pytest.skip(f"Micro-CDR prefix not present: {PREFIX} "
                    f"(set MICROCDR_PREFIX or XRCE_NATIVE_PREFIX to an installed prefix)")
    out = tmp_path / "lino_xrce_cdr_dump"
    r = subprocess.run(
        ["gcc", "-std=c99", "-Wall", "-Wextra",
         "-I", str(MSGS_H_DIR), "-I", str(PREFIX / "include"),
         str(MSGS_C), str(DUMP_SRC), str(PREFIX / "lib/libmicrocdr.a"),
         "-o", str(out)],
        capture_output=True, text=True)
    if r.returncode != 0:
        pytest.fail(f"gcc failed building lino_xrce_cdr_dump (prefix {PREFIX}):\n"
                    f"stdout:\n{r.stdout}\nstderr:\n{r.stderr}")
    return out


def parse_dump(exe):
    r = subprocess.run([str(exe)], check=True, capture_output=True, text=True)
    msgs, roundtrips = {}, {}
    for line in r.stdout.splitlines():
        parts = line.split()
        if parts[0] == "ROUNDTRIP":
            roundtrips[parts[1]] = line
        elif len(parts) == 2 and parts[1] != "ERROR":
            msgs[parts[0]] = parts[1]
    return msgs, roundtrips


def rclpy_bytes(distro):
    image = f"ros:{distro}-ros-base"
    r = subprocess.run(
        ["docker", "run", "--rm", "-i", image,
         "bash", "-c", f". /opt/ros/{distro}/setup.bash && python3 -"],
        input=RCLPY_SCRIPT, check=True, capture_output=True, text=True, timeout=300)
    return {ln.split()[0]: ln.split()[1] for ln in r.stdout.splitlines() if len(ln.split()) == 2}


@pytest.fixture(scope="module")
def c_msgs(tmp_path_factory):
    exe = build_dump(tmp_path_factory.mktemp("xrce-dump"))
    msgs, rt = parse_dump(exe)
    assert len(msgs) == 13, f"expected 13 messages, got {sorted(msgs)}"
    assert rt.get("Twist", "").startswith("ROUNDTRIP Twist 0.500000 -0.250000 0.000000 0.000000 0.000000 1.250000"), rt
    assert rt.get("TwistStamped", "").startswith("ROUNDTRIP TwistStamped 1700000000 123456789 base_link"), rt
    return msgs


def test_agent_restart_reconnect_uses_session_bound_sync():
    """Regression: a restarted MicroXRCEAgent answers stateless GET_INFO
    (uxr_ping_agent_attempts) with OK even though it holds no session for
    this client_key, so rmw_uros_ping_agent() must not use the stateless
    ping once connected. Connected -> session-bound lino_xrce_session_sync()
    (uxr_sync_session TIMESTAMP on session.info.id, dropped by an agent
    with no session -> timeout -> AGENT_DISCONNECTED -> destroyEntities ->
    WAITING_AGENT -> createEntities reconnect). Not connected -> stateless
    ping to discover an agent. g_session_connected is set only after
    lino_xrce_session_connect() succeeds and cleared in rclc_support_fini()
    (the destroyEntities() path)."""
    compat = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_compat.cpp").read_text()
    assert "bool g_session_connected = false;" in compat
    ensure = compat[compat.index("bool ensure_session(void)"):compat.index("#define TS_DEF")]
    assert "lino_xrce_session_connect(&g_session)" in ensure
    assert "g_session_connected = true;" in ensure
    fini = compat[compat.index("rcl_ret_t rclc_support_fini"):compat.index("rcl_ret_t rclc_node_init_default")]
    assert "g_session_connected = false;" in fini
    ping = compat[compat.index("rmw_ret_t rmw_uros_ping_agent"):compat.index("rmw_ret_t rmw_uros_sync_session")]
    assert "if (g_session_connected)" in ping
    assert "lino_xrce_session_sync(&g_session, timeout_ms)" in ping
    assert "lino_xrce_session_ping(&g_session, timeout_ms, (uint8_t)attempts)" in ping
    assert ping.index("lino_xrce_session_sync") < ping.index("lino_xrce_session_ping")
    session = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_session.c").read_text()
    sync = session[session.index("bool lino_xrce_session_sync"):session.index("int64_t lino_xrce_session_epoch_nanos")]
    assert "uxr_sync_session(&s->session, timeout_ms)" in sync


def test_on_time_clock_offset_not_rtt(tmp_path):
    """Regression: on_time computed half the round trip, not the clock
    offset, so uxr_epoch_nanos() stayed on MCU uptime (~652 s) and the
    EKF integrated dt ~ 1.8e9 s. The no-callback default in the pinned
    Micro-XRCE-DDS-Client computes ((t0 + t3) - (t1 + t2)) / 2 with
    t0 = originate (client send), t1 = transmit argument (agent
    receive), t2 = received argument (agent transmit), t3 = current.
    Compile the actual helper and check the brief's realistic sample:
    client uptime 652 s, agent epoch 1798094346 s, 1 ms of agent
    processing, 2 ms round trip."""
    session = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_session.c").read_text()
    on_time = session[session.index("static void on_time"):session.index("/* ---- POSIX UDP")]
    assert "lino_xrce_compute_time_offset" in on_time
    assert "((current_timestamp - originate_timestamp) -" not in on_time
    assert "LINO_XRCE_TIME_OFFSET_GUARD_NS" in on_time
    # First sample sets the estimate; only accepted samples advance
    # the count, so a rejected outlier cannot bias the average.
    assert on_time.count("s->time_samples++;") == 2
    # Regression (2026-12-26 mc200-unoq): multiplying time_offset (~-1.8e18 ns)
    # by time_samples overflows INT64_MIN at the 6th sample (-1.08e19 < -9.22e18),
    # shifting stamps by -3.074e9 s and crashing ekf_node. Must use incremental mean.
    assert "session->time_offset * " not in on_time
    assert "session->time_offset += (offset - session->time_offset)" in on_time
    harness = tmp_path / "time_offset_harness.c"
    harness.write_text(
        '#include <stdio.h>\n#include <stdint.h>\n#include "lino_xrce_time.h"\n'
        "int main(void) {\n"
        "  int64_t t0 = 652000000000LL;\n"
        "  int64_t t1 = 1798094346000000000LL;\n"
        "  int64_t t2 = t1 + 1000000LL;\n"
        "  int64_t t3 = 652002000000LL;\n"
        "  int64_t offset = lino_xrce_compute_time_offset(t3, t1, t2, t0);\n"
        "  int64_t est = offset;\n"
        "  for (int i = 1; i < 50; i++) {\n"
        "    int64_t sample = offset + (i % 5) * 100000LL;\n"
        "    est += (sample - est) / (int64_t)(i + 1);\n"
        "  }\n"
        "  printf(\"%lld %lld %lld\\n\", (long long)offset, (long long)(t3 - offset), (long long)(t3 - est));\n"
        "  return 0;\n}\n")
    exe = tmp_path / "time_offset_harness"
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-I",
                    str(ROOT / "firmware/common/lib/lino_xrce"),
                    str(harness), "-o", str(exe)], check=True, capture_output=True, text=True)
    offset_s, epoch_s, epoch50_s = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split()
    assert abs(int(epoch_s) - 1798094346000000000) <= 10_000_000, epoch_s
    assert abs(int(epoch50_s) - 1798094346000000000) <= 10_000_000, epoch50_s
    # The old RTT formula would have left the epoch at ~652 s.
    assert abs(((652002000000 - 652000000000) - (1798094346000000000 - 1798094346001000000)) // 2) < 10_000_000


def test_spin_some_does_not_block_for_full_caller_timeout():
    """Regression: rclc_executor_spin_some passed the caller's 100 ms
    to uxr_run_session_timeout(), which re-listens until the timeout
    expires even after a message arrives -- 100 ms + 20 ms control
    period = 8.33 Hz. The spin must wait only until the next timer
    deadline (capped at the caller timeout) and return as soon as
    data is delivered."""
    compat = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_compat.cpp").read_text()
    session = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_session.c").read_text()
    assert "bool lino_xrce_session_spin_until_data" in session
    assert "uxr_run_session_until_data(&s->session, timeout_ms)" in session
    wait = compat[compat.index("static int spin_wait_ms"):compat.index("rcl_ret_t rclc_executor_spin_some")]
    assert "e->timer->last_call_ns + e->timer->period_ns" in wait
    assert "if (wait_ns > timeout_ns) wait_ns = timeout_ns;" in wait
    assert "if (deadline <= now) return 0;" in wait
    for name in ("rclc_executor_spin_some", "rclc_executor_spin_all"):
        body = compat[compat.index(f"rcl_ret_t {name}"):compat.index("rcl_ret_t", compat.index(f"rcl_ret_t {name}") + 10)]
        assert "lino_xrce_session_spin_until_data(&g_session, spin_wait_ms(e, timeout_ns))" in body
        assert "lino_xrce_session_spin(&g_session, (int)(timeout_ns / 1000000))" not in body
    # POSIX zero-timeout polls must not set SO_RCVTIMEO 0 (that
    # disables the timeout on Linux and recv blocks forever).
    read = session[session.index("static size_t transport_read"):session.index("#endif /* LINO_XRCE_HAVE_POSIX_UDP */")]
    assert "if (timeout <= 0)" in read and "MSG_DONTWAIT" in read


def test_time_synced_reset_on_teardown():
    compat = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_compat.cpp").read_text()
    ensure = compat[compat.index("bool ensure_session(void)"):compat.index("#define TS_DEF")]
    assert "g_time_synced = false;" in ensure
    fini = compat[compat.index("rcl_ret_t rclc_support_fini"):compat.index("rcl_ret_t rclc_node_init_default")]
    assert "g_time_synced = false;" in fini
    sync = compat[compat.index("rmw_ret_t rmw_uros_sync_session"):compat.index("bool rmw_uros_epoch_synchronized")]
    assert "g_time_synced = true;" in sync


def test_qos_reliability_mapping_and_verifier_probe():
    """The RELIABILITY warning was the verifier's own probe, not a
    firmware QoS bug: it created a RELIABLE subscriber for topics the
    firmware (best_effort by default) publishes BEST_EFFORT, which DDS
    rejects. Firmware mapping is correct and must stay so; the
    verifier now subscribes BEST_EFFORT only, which matches both."""
    compat = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_compat.cpp").read_text()
    assert "rclc_publisher_init_default(rcl_publisher_t *p" in compat
    assert "{ return init_pub(p, ts, t, true); }" in compat
    assert "{ return init_pub(p, ts, t, false); }" in compat
    session = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_session.c").read_text()
    assert "reliable ? UXR_RELIABILITY_RELIABLE : UXR_RELIABILITY_BEST_EFFORT" in session
    verifier = (ROOT / "scripts/verify_topics.py").read_text()
    assert "reliable_qos" not in verifier
    assert verifier.count("create_subscription(") == 7
    assert all("sensor_qos" in ln for ln in verifier.splitlines() if "create_subscription(" in ln)


def test_cmdvel_continuous_delivery_regression():
    """Regression: /cmd_vel must be requested with unlimited samples and
    the UDP TX path must not flush() (which clears the ESP32 rx_buffer)."""
    session = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_session.c").read_text()
    transport = (ROOT / "firmware/common/lib/lino_xrce/lino_xrce_transport.cpp").read_text()
    assert "UXR_MAX_SAMPLES_UNLIMITED" in session
    assert "delivery_control.max_samples = UXR_MAX_SAMPLES_UNLIMITED" in session
    assert "uxr_buffer_request_data(&s->session, s->out_rel, dr_id, in_stream, &delivery_control)" in session
    assert "udp->flush()" not in transport


@pytest.mark.parametrize("distro", DISTROS)
def test_cdr_parity(c_msgs, distro):
    if os.environ.get("XRCE_NATIVE_NO_DOCKER"):
        pytest.skip("XRCE_NATIVE_NO_DOCKER set")
    if subprocess.run(["docker", "image", "inspect", f"ros:{distro}-ros-base"],
                      capture_output=True).returncode != 0:
        pytest.skip(f"ros:{distro}-ros-base image not present")
    ref = rclpy_bytes(distro)
    assert set(ref) == set(c_msgs), f"{distro}: message sets differ: {set(ref) ^ set(c_msgs)}"
    for name in sorted(c_msgs):
        if name == "Bool" and len(ref[name]) == 8 and ref[name][2:] == "000000":
            ref = {**ref, "Bool": ref["Bool"][:2]}  # Jazzy/Lyrical 4-byte Bool form
        assert len(c_msgs[name]) == len(ref[name]), f"{distro} {name}: length differs"
        assert masked(c_msgs[name], name) == masked(ref[name], name), (
            f"{distro} {name}: C={c_msgs[name][:80]}... rclpy={ref[name][:80]}...")
