"""Teleop has to speak the contract the firmware defaults to.

Unified stamped contract (2026-12-25): /cmd_vel is TwistStamped on every
distro -- jazzy, lyrical and rolling alike -- and the firmware subscribes
TwistStamped on /cmd_vel with plain Twist on **/cmd_vel_unstamped**.
`stamped_cmd_vel: auto` writes no env key; the firmware defaults to stamped.

So both teleop paths publishing plain Twist on /cmd_vel unconditionally hit
the wrong type on the right topic: dropped by the middleware, with nothing
logged on either side. The gamepad moved and the base did not.
"""
import os
import sys
import types

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(REPO_ROOT, "scripts")
sys.path.insert(0, SCRIPTS)
sys.path.insert(0, os.path.join(REPO_ROOT, "web", "backend"))

import actions  # noqa: E402


def _load_gamepad():
    stubs = {
        "rclpy": ["init", "spin", "shutdown"],
        "rclpy.node": ["Node"],
        "geometry_msgs": [],
        "geometry_msgs.msg": ["Twist", "TwistStamped"],
        "nav_msgs": [],
        "nav_msgs.msg": ["Odometry"],      # the stall check hears /odom
    }
    saved = {n: sys.modules.get(n) for n in stubs}
    for n, attrs in stubs.items():
        m = types.ModuleType(n)
        for a in attrs:
            setattr(m, a, type(a, (object,), {}))
        sys.modules[n] = m
    try:
        sys.modules.pop("gamepad_publisher", None)
        import gamepad_publisher
        return gamepad_publisher
    finally:
        for n, m in saved.items():
            if m is None:
                sys.modules.pop(n, None)
            else:
                sys.modules[n] = m


GP = _load_gamepad()


def test_auto_is_stamped_on_every_distro():
    """Unified contract: jazzy stamps too -- the old kilted boundary is gone."""
    for d in ("jazzy", "humble", "iron", "kilted", "lyrical", "rolling"):
        assert GP.resolve_cmd_vel_type("auto", d) is True, d


def test_a_distro_after_lyrical_stays_stamped():
    assert GP.resolve_cmd_vel_type("auto", "zesty") is True


def test_an_unknown_or_missing_distro_defaults_stamped():
    """The firmware default is stamped, so an unknown distro stamps too."""
    assert GP.resolve_cmd_vel_type("auto", "") is True


def test_the_type_can_be_forced_either_way():
    assert GP.resolve_cmd_vel_type("twist", "lyrical") is False
    assert GP.resolve_cmd_vel_type("twist_stamped", "jazzy") is True


def test_the_rule_is_imported_not_copied():
    """The contract lives in gen_firmware_header; gamepad imports it."""
    src = open(os.path.join(SCRIPTS, "gamepad_publisher.py"), encoding="utf-8").read()
    assert "from gen_firmware_header import distro_stamps_cmd_vel" in src
    assert "UNSTAMPED_CMD_VEL_DISTROS =" not in src
    gen = open(os.path.join(SCRIPTS, "gen_firmware_header.py"), encoding="utf-8").read()
    assert "UNSTAMPED_CMD_VEL_DISTROS =" in gen


def test_the_joystick_path_stamps_on_every_distro():
    for d in ("jazzy", "kilted", "lyrical", "rolling"):
        assert "publish_stamped_twist: true" in actions.build("teleop", {"distro": d}), d


def test_the_stop_on_shutdown_is_the_same_type_as_the_driving():
    """The final zero has to be heard too, or the base coasts on the last
    command it did hear."""
    src = open(os.path.join(SCRIPTS, "gamepad_publisher.py"), encoding="utf-8").read()
    assert "node.pub.publish(node._msg(0.0, 0.0, 0.0))" in src
    assert "node.pub.publish(Twist())" not in src
