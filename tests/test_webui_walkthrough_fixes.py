"""Regression tests for the 20261226.1 Playwright Web UI walkthrough fixes:
1. Config Studio sync on robot switch / design apply and save reload persistence.
2. Topic audit passes active distro from frontend and defaults to $ROS_DISTRO on backend.
3. POST /api/robot_config rejects invalid YAML and non-positive kinematics with HTTP 400.
4. Motor debug (`motor`, `motors`, `ramp`) drives realistic wheel model when sim_wheel=1.
5. No-MCU banner updates immediately when applying a reference design / reverting to bare.
"""
import asyncio
import json
import os
import sys
import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB_BACKEND = os.path.join(REPO_ROOT, "web", "backend")
WEB_FRONTEND = os.path.join(REPO_ROOT, "web", "frontend")


def _read_fe(name: str) -> str:
    return open(os.path.join(WEB_FRONTEND, name), encoding="utf-8").read()


class _FakeReq:
    def __init__(self, payload: dict):
        self._raw = json.dumps(payload).encode("utf-8")
        self.headers = {"content-type": "application/json"}

    async def body(self):
        return self._raw


def test_config_studio_sync_and_no_board_banner_refresh():
    core = _read_fe("app-core.js")
    presets = _read_fe("app-presets.js")
    studio = _read_fe("app-studio.js")
    assert "loadRobotConfig();" in core, "selectRobot must refresh unified-config-editor"
    assert "loadRobotConfig();" in presets, "adoptRobotReply must refresh unified-config-editor"
    assert "noBoardSwitch(state.status)" in presets, "adoptRobotReply must refresh No-MCU banner immediately"
    assert "robotConfigLoadSeq" in studio, "loadRobotConfig must guard against stale out-of-order fetches"
    assert "loadHardwareConfig()" in studio, "saveRobotConfigFromEditor must refresh form tabs"


def test_topic_audit_passes_distro_and_defaults_to_ros_distro():
    wf = _read_fe("app-workflow.js")
    assert "/api/topics/verify?distro=" in wf
    hw_py = open(os.path.join(WEB_BACKEND, "routes_hardware.py"), encoding="utf-8").read()
    idx = hw_py.index("def api_verify_topics")
    fn = hw_py[idx:idx + 350]
    assert 'os.environ.get("ROS_DISTRO", "lyrical")' in fn


def test_tool_ui_keeps_motor_probe_enabled_for_simulated_wheels():
    tool_js = _read_fe("app-tool.js")
    assert "b.disabled = !open || tool.simulatedWheels" not in tool_js
    assert "[simulated]" in tool_js


def test_post_robot_config_rejects_bad_yaml_and_zero_numerics(tmp_path, monkeypatch):
    fastapi = pytest.importorskip("fastapi")
    HTTPException = fastapi.HTTPException
    if WEB_BACKEND not in sys.path:
        sys.path.insert(0, WEB_BACKEND)
    import routes_config

    cfg = tmp_path / "test_robot_config.yaml"
    orig = (
        "robot:\n  name: test_robot\n"
        "base_controller:\n  name: sim\n"
        "kinematics:\n  base_type: 2wd\n  wheel_diameter: 0.1\n"
        "  lr_wheels_distance: 0.25\n  max_rpm: 140\n  counts_per_rev: 4000\n"
    )
    cfg.write_text(orig, encoding="utf-8")

    class _Res:
        returncode = 0
        stdout = ""
        stderr = ""

    monkeypatch.setattr(routes_config, "get_active_params_path", lambda: str(cfg))
    monkeypatch.setattr(routes_config, "regenerate_firmware_headers", lambda **k: _Res())
    monkeypatch.setattr(routes_config, "display_path", lambda p: p)

    with pytest.raises(HTTPException) as e_bad:
        asyncio.run(routes_config.save_robot_config(_FakeReq({"yaml": "robot: [unclosed"})))
    assert e_bad.value.status_code == 400
    assert "Invalid YAML" in e_bad.value.detail

    with pytest.raises(HTTPException) as e_zero:
        asyncio.run(routes_config.save_robot_config(
            _FakeReq({"yaml": orig.replace("wheel_diameter: 0.1", "wheel_diameter: 0")})))
    assert e_zero.value.status_code == 400
    assert "wheel_diameter" in e_zero.value.detail

    with pytest.raises(HTTPException) as e_neg:
        asyncio.run(routes_config.save_robot_config(
            _FakeReq({"yaml": orig.replace("max_rpm: 140", "max_rpm: -10")})))
    assert e_neg.value.status_code == 400

    res = asyncio.run(routes_config.save_robot_config(
        _FakeReq({"yaml": orig.replace("wheel_diameter: 0.1", "wheel_diameter: 0.105")})))
    assert res["status"] == "saved"
    assert "wheel_diameter: 0.105" in cfg.read_text(encoding="utf-8")


def test_serial_port_regex_allows_by_path_colons():
    """Linux /dev/serial/by-path/... names contain colons (USB bus:port)."""
    import re
    for rel in ("routes_config.py", "routes_hardware.py", "routes_exec.py", "actions.py"):
        src = open(os.path.join(WEB_BACKEND, rel), encoding="utf-8").read()
        assert "^/dev/[A-Za-z0-9_./-]+$" not in src, f"{rel} still rejects ':' in by-path serial ports"
    pat = re.compile(r"^/dev/[A-Za-z0-9_.:/-]+$")
    assert pat.match("/dev/serial/by-path/platform-xhci-hcd.1-usb-0:2:1.0-port0")
    assert pat.match("/dev/serial/by-id/usb-Raspberry_Pi_Pico_2_A2898C2992D4D2FE-if00")
    assert not pat.match("/dev/ttyUSB0;rm -rf /")
