"""Byte-for-byte CDR parity: lino_xrce (Micro-CDR) vs rclpy.serialization.

Builds firmware/common/lib/lino_xrce/tests/lino_xrce_cdr_dump against the
pinned Micro-CDR (firmware/xrce_pins.env) and compares every message's
serialized bytes against rclpy.serialization.serialize_message() (4-byte
CDR encapsulation header stripped) inside Jazzy, Lyrical and Rolling
containers. Also checks the dump's Twist/TwistStamped round-trip.

Env overrides:
  XRCE_NATIVE_PREFIX  installed Micro-CDR prefix (default ~/scratch/xrce-native/prefix)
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
PREFIX = Path(os.environ.get("XRCE_NATIVE_PREFIX", Path.home() / "scratch/xrce-native/prefix"))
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
    out = tmp_path / "lino_xrce_cdr_dump"
    subprocess.run(
        ["gcc", "-std=c99", "-Wall", "-Wextra",
         "-I", str(MSGS_H_DIR), "-I", str(PREFIX / "include"),
         str(MSGS_C), str(DUMP_SRC), str(PREFIX / "lib/libmicrocdr.a"),
         "-o", str(out)],
        check=True, capture_output=True, text=True)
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
