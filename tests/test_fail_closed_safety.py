"""Fail-closed LiDAR safety invariants: never move blind on missing/stale/sparse scans."""
import math
import os
import sys
import types
import numpy as np

SCRIPTS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts")
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

import importlib.util
import scan_match
import motion_guard
import clearance
import odom_check
import speed_check

_vt_spec = importlib.util.spec_from_file_location(
    "vt_imu_split_for_safety",
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "test_verify_topics_imu_split.py"),
)
_vt_split = importlib.util.module_from_spec(_vt_spec)
_vt_spec.loader.exec_module(_vt_split)
verify_topics = _vt_split._load_module()


def _make_scan(total=456, valid=420, dist=2.0, inf_count=0):
    ranges = [float("nan")] * total
    for i in range(min(valid, total)):
        ranges[i] = dist
    for i in range(min(valid, total), min(valid + inf_count, total)):
        ranges[i] = float("inf")
    return types.SimpleNamespace(
        ranges=ranges,
        range_min=0.05,
        range_max=12.0,
        angle_min=0.0,
        angle_increment=2.0 * math.pi / max(total, 1),
    )


def test_scan_health_fault_rejects_missing_stale_and_sparse():
    assert "no /scan" in scan_match.scan_health_fault(None, 0.0)
    healthy = _make_scan(total=456, valid=420)
    assert scan_match.scan_health_fault(healthy, 0.1) == ""
    assert "stale" in scan_match.scan_health_fault(healthy, 0.8, max_age=0.5)
    # 7/456 valid (UART FIFO starvation symptom) must fail closed
    sparse = _make_scan(total=456, valid=7)
    assert "degraded" in scan_match.scan_health_fault(sparse, 0.1)
    # Empty beam array must fail closed
    empty = _make_scan(total=0, valid=0)
    assert "0 beams" in scan_match.scan_health_fault(empty, 0.1)
    # Open space (+inf) counts as valid unobstructed rays
    open_space = _make_scan(total=456, valid=50, inf_count=350)
    assert scan_match.scan_health_fault(open_space, 0.1) == ""
    # Narrow ToF / depth scan (<180 beams) uses min_valid_narrow
    narrow_ok = _make_scan(total=64, valid=20)
    assert scan_match.scan_health_fault(narrow_ok, 0.1) == ""
    narrow_bad = _make_scan(total=64, valid=2)
    assert "degraded" in scan_match.scan_health_fault(narrow_bad, 0.1)


def test_verify_topics_scan_range_fails_sparse_scans():
    ok, msg = verify_topics._scan_range(_make_scan(total=456, valid=420))
    assert ok and "420/456" in msg
    ok, msg = verify_topics._scan_range(_make_scan(total=456, valid=7))
    assert not ok and "degraded" in msg
    ok, msg = verify_topics._scan_range(_make_scan(total=0, valid=0))
    assert not ok and "0 beams" in msg


def test_motion_guard_scan_coverage_fault():
    now = 100.0
    bad_shares = [(now - 0.5, 7 / 456), (now - 0.3, 10 / 456), (now - 0.1, 8 / 456)]
    fault = motion_guard.scan_coverage_fault(bad_shares, 456, now)
    assert "degraded" in fault and "blind" in fault
    good_shares = [(now - 0.5, 420 / 456), (now - 0.3, 430 / 456)]
    assert motion_guard.scan_coverage_fault(good_shares, 456, now) == ""
    # Depth camera scans are exempt from 360-deg coverage check
    assert motion_guard.scan_coverage_fault(bad_shares, 456, now, depth=True) == ""
    # Narrow (<180 beam) sensors are exempt from 360-deg coverage check
    assert motion_guard.scan_coverage_fault(bad_shares, 64, now) == ""


def test_clearance_path_blocked_fails_closed_on_empty_points():
    empty = np.zeros((0, 2))
    assert clearance.path_blocked(empty, 0.2, 0.0, 0.20) > 0.0
    assert clearance.path_blocked(empty, -0.2, 0.0, 0.20) > 0.0
    # Stationary (0, 0) is not translating -> 0.0 (not blocked)
    assert clearance.path_blocked(empty, 0.0, 0.0, 0.20) == 0.0
    # Far obstacle is clear -> 0.0
    far = np.array([[2.0, 0.0]])
    assert clearance.path_blocked(far, 0.2, 0.0, 0.20) == 0.0


def test_odom_check_room_for_fails_closed_on_empty_points():
    empty = np.zeros((0, 2))
    d, reason = odom_check.room_for(empty, 0.2, 0.0, 0.0, 2.0, 0.20, 0.15)
    assert d is None and "blind" in reason


def test_speed_check_step_fault_fails_closed_on_empty_and_sparse():
    far = np.array([[2.0, 0.0]])
    assert speed_check.step_fault(far, 0.2, 0.0, 0.0, 0.31, 0.1, scan=_make_scan(456, 420)) == ""
    assert "blind" in speed_check.step_fault(np.zeros((0, 2)), 0.2, 0.0, 0.0, 0.31, 0.1)
    assert "blind" in speed_check.step_fault(np.zeros((0, 2)), 0.0, 0.0, 0.5, 0.31, 0.1)
    assert "degraded" in speed_check.step_fault(far, 0.2, 0.0, 0.0, 0.31, 0.1, scan=_make_scan(456, 7))


def test_one_click_pipeline_has_no_blind_open_loop_spin_on_real_robot():
    pipeline_path = os.path.join(SCRIPTS, "one_click_pipeline.py")
    src = open(pipeline_path, encoding="utf-8").read()
    # Must refuse open-loop mapping spin on real robots
    assert "refusing open-loop mapping spin on a real robot" in src
    # Must NOT fall back to blind drive_cmd spin when drive_suite.py fails
    idx = src.find("Drive suite returned")
    assert idx != -1
    snippet = src[idx:idx + 600]
    assert "drive_cmd(" not in snippet


def test_firmware_sim_ld19_disabled_on_real_robot():
    main_path = os.path.join(os.path.dirname(SCRIPTS), "firmware", "src", "main.cpp")
    src = open(main_path, encoding="utf-8").read()
    assert 'envFlag("sim_ld19", true)' not in src
    assert "if (!sim_wheels) {\n        envSetRealOnly(true);\n    }" in src
    assert '!envRealOnly() && !lidarForwardingActive() && envFlag("sim_ld19", SIM_LD19_DEFAULT)' in src
    assert 'range_sim = sim_lidar_on && envFlag("sim_sonar", true);' in src


def test_firmware_real_lidar_safety_stop_wired():
    main_path = os.path.join(os.path.dirname(SCRIPTS), "firmware", "src", "main.cpp")
    src = open(main_path, encoding="utf-8").read()
    assert "lidarFrontMinM(500)" in src
    assert "lidarRearMinM(500)" in src
    assert 'envFlag("safety_stop", lidarForwardingActive())' in src
