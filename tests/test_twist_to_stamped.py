"""scripts/twist_to_stamped.py bridges plain Twist -> TwistStamped.

The firmware subscribes only to TwistStamped on /cmd_vel, so this helper
is what keeps plain-Twist publishers (teleop_twist_keyboard, `ros2 topic
pub`) driving the robot. The conversion is pure and tested here without a
ROS environment; the QoS and topic wiring is checked against the source,
as with the other launch/node tests.
"""
import os
import sys
import types

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(REPO_ROOT, "scripts")
sys.path.insert(0, SCRIPTS)


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class _Twist:
    def __init__(self, linear=None, angular=None):
        self.linear = linear or _Vec()
        self.angular = angular or _Vec()


class _Header:
    def __init__(self):
        self.stamp = None
        self.frame_id = ""


class _TwistStamped:
    def __init__(self):
        self.header = _Header()
        self.twist = _Twist()


def _load():
    # Import without a ROS environment: the module must not exit at import.
    sys.modules.pop("twist_to_stamped", None)
    import twist_to_stamped
    return twist_to_stamped


def test_it_imports_without_a_ros_environment():
    mod = _load()
    assert hasattr(mod, "convert_twist")
    assert hasattr(mod, "TwistToStampedNode")


def test_convert_copies_the_twist_and_stamps_the_header():
    mod = _load()
    msg = _Twist(linear=_Vec(0.25, -0.1, 0.02), angular=_Vec(0.01, 0.02, 0.3))
    stamp = types.SimpleNamespace(sec=1700000000, nanosec=123456789)
    out = mod.convert_twist(msg, stamp, "base_footprint", twist_stamped_cls=_TwistStamped)
    assert out.header.stamp is stamp
    assert out.header.frame_id == "base_footprint"
    assert (out.twist.linear.x, out.twist.linear.y, out.twist.linear.z) == (0.25, -0.1, 0.02)
    assert (out.twist.angular.x, out.twist.angular.y, out.twist.angular.z) == (0.01, 0.02, 0.3)
    # A copy, not an alias: mutating the source must not move the stamped copy.
    msg.linear.x = 9.9
    assert out.twist.linear.x == 0.25


def test_convert_uses_the_given_frame_id():
    mod = _load()
    out = mod.convert_twist(_Twist(), object(), "", twist_stamped_cls=_TwistStamped)
    assert out.header.frame_id == ""


def test_node_wiring_qos_and_relative_topics():
    src = open(os.path.join(SCRIPTS, "twist_to_stamped.py"), encoding="utf-8").read()
    # BEST_EFFORT subscription: matches RELIABLE and BEST_EFFORT publishers.
    assert 'create_subscription(Twist, "cmd_vel_unstamped"' in src
    assert "reliability=ReliabilityPolicy.BEST_EFFORT" in src
    # RELIABLE publisher: matches the firmware's BEST_EFFORT subscriber and
    # RELIABLE ROS 2 subscribers.
    assert 'create_publisher(TwistStamped, "cmd_vel"' in src
    assert "reliability=ReliabilityPolicy.RELIABLE" in src
    assert "history=HistoryPolicy.KEEP_LAST, depth=10" in src
    # Relative names only, so a namespace bridges <ns>/cmd_vel_unstamped -> <ns>/cmd_vel.
    assert '"/cmd_vel"' not in src and '"/cmd_vel_unstamped"' not in src
    assert 'declare_parameter("frame_id", "base_footprint")' in src
    assert "self.get_clock().now().to_msg()" in src


def test_bringup_launches_the_helper():
    src = open(os.path.join(REPO_ROOT, "launchers", "bringup.launch.py"),
               encoding="utf-8").read()
    assert '"twist_to_stamped.py"' in src
    assert 'name="twist_to_stamped"' in src
    # sim_base_node is stamped-only too: no stamped_cmd_vel parameter.
    assert '"stamped_cmd_vel": True' not in src


def test_helper_is_installed_with_the_package():
    # CMakeLists installs the whole scripts/ directory under share/, so the
    # helper ships with the package without a per-file install rule.
    cmake = open(os.path.join(REPO_ROOT, "CMakeLists.txt"), encoding="utf-8").read()
    assert "scripts" in cmake
    assert os.path.isfile(os.path.join(SCRIPTS, "twist_to_stamped.py"))
