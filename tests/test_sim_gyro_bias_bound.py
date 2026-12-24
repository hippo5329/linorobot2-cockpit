"""The sim gyro bias envelope must keep a Nav2 leg inside the heading gate.

The board's AHRS fuses gyro-z with a magnetometer, but its mag correction
(gain 0.1) is slow, so a saturated gyro bias integrates into yaw for most
of a run before the field pulls it back. At the old 0.004 rad/s envelope,
a ~144 s two-leg run accumulates up to 0.004 * 144 = 0.58 rad = 33 deg
(measured +/-11 deg on pico2w across distros, sign flipping run to run
as the random walk pins at either clamp). 0.0005 rad/s bounds the same
run to ~4.3 deg, inside the 9.7 deg home-heading gate.
"""
import pathlib
import re

SIM_WHEEL = pathlib.Path(__file__).resolve().parents[1] / "firmware" / "common" / "lib" / "encoder" / "sim_wheel.h"


def _macro(name):
    m = re.search(rf"#define {name}\s+([0-9.]+)f", SIM_WHEEL.read_text())
    assert m, f"{name} not found"
    return float(m.group(1))


def test_gyro_bias_envelope_keeps_leg_inside_heading_gate():
    bias = _macro("SIM_IMU_GYRO_BIAS")
    # Worst case: bias saturated for the whole two-leg run (~144 s measured,
    # 150 s bound; the 180 s leg timeout is not a completed run).
    assert bias * 150.0 < 9.7 * 3.14159265 / 180.0, (
        f"SIM_IMU_GYRO_BIAS={bias} rad/s integrates to {bias * 150.0 * 180 / 3.14159265:.1f} deg in 150 s"
    )
