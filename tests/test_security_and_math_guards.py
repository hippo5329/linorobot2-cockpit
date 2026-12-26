"""Regression tests for input validation, shell-injection guards, path guards,
and divide-by-zero / NaN / overflow safety across backend & scripts."""
import math
import os
import sys
import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BACKEND_DIR = os.path.join(REPO_ROOT, "web", "backend")
SCRIPTS_DIR = os.path.join(REPO_ROOT, "scripts")
for p in (BACKEND_DIR, SCRIPTS_DIR):
    if p not in sys.path:
        sys.path.insert(0, p)


def test_ros_setup_shell_rejects_injection():
    import runners
    for good in ("", "auto", "jazzy", "lyrical", "rolling"):
        assert "setup.bash" in runners.ros_setup_shell(good)
    for bad in ("jazzy; id", "$(whoami)", "jazzy && rm -rf /", "../etc"):
        with pytest.raises(ValueError):
            runners.ros_setup_shell(bad)


def test_check_agent_port_status_rejects_ssh_option_injection():
    import runners
    r = runners.check_agent_port_status(host="-oProxyCommand=id", user="ubuntu")
    assert r["status"] == "error"
    assert "Invalid SSH host" in r["details"]
    r2 = runners.check_agent_port_status(host="10.0.0.1", user="-baduser")
    assert r2["status"] == "error"
    assert "Invalid SSH user" in r2["details"]
    r3 = runners.check_agent_port_status(udp_port=99999)
    assert r3["status"] == "error"


def test_actions_path_and_device_guards():
    import actions
    with pytest.raises(ValueError):
        actions._device("/dev/../etc/passwd", "device", "/dev/ttyUSB0")
    with pytest.raises(ValueError):
        actions._map_save({"distro": "jazzy", "name": "../../evil"})
    with pytest.raises(ValueError):
        actions._map_save({"distro": "jazzy", "name": "sub/map"})
    cmd = actions._rviz_novnc({"distro": "jazzy"})
    assert "x11vnc -localhost" in cmd


def test_protected_gets_includes_mutating_and_stream_routes():
    import access
    for path in ("/api/ros2/stream", "/api/agent/port_check", "/api/gitinfo/branch",
                 "/api/container/install", "/api/firmware/detect"):
        assert access.needs_token("GET", path), f"{path} must require token on GET"


def test_patcher_rejects_nan_and_inf():
    import patcher
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            patcher._fmt(bad)
        with pytest.raises(ValueError):
            patcher._neg(bad)


def test_cpr_from_tacho_rejects_zero_cpr():
    import bringup_checklist as bc
    with pytest.raises(ValueError):
        bc.cpr_from_tacho(0, 50.0, 50.0)
    with pytest.raises(ValueError):
        bc.cpr_from_tacho(-10, 50.0, 50.0)


def test_drivetrain_report_clamps_pwm_bits_and_nonneg_resistance():
    import drivetrain_report as dr
    params = {
        "robot": {"base": "2wd"},
        "kinematics": {
            "wheel_diameter": 0.065,
            "wheels_y_distance": 0.2,
            "max_rpm": 150,
            "pwm_bits": 999999,
        },
        "base_controller": {
            "simulation": {
                "driver_resistance": -1.0,
                "battery_sag": -1.0,
            }
        },
    }
    d = dr.drivetrain(params)
    assert d["pwm_max"] == 1023.0
    perf = dr.performance(d)
    assert all(math.isfinite(v) for v in perf.values() if isinstance(v, (int, float)))


def test_mcu_env_rejects_nul_in_value():
    import mcu_env
    with pytest.raises(SystemExit):
        mcu_env.encode({"hostname": "bot\0extra=1"})
