"""Covariance and the simulated world are configuration, not build constants.

Ported from linorobot2_hardware's robot_config_engine, which carries all of
this in its spec and emits compile-time macros. Here it goes in the ENV block,
because in this project a robot is a configuration and not a build: one
released image has to serve a board with an MPU6050 and a board with a BNO085,
whose accelerometer variances differ by a factor of seven.

The firmware keeps its `#ifndef` defaults as the fallback -- `envFloatVec()`
leaves them alone when a key is absent -- so a blank env still boots with sane
values. A scalar expands to every axis, which is the config engine's rule and
worth keeping: most people have one number, and the ones who measured per-axis
values must not have to average them.

Key names follow the config engine's schema.json exactly (`robot_mass`,
`wheel_noise_rpm`, `map_width`, `wall_x1`, …) so a spec can move between the
two projects.
"""
import copy
import os
import sys
import tempfile

import pytest
import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))

import mcu_env  # noqa: E402
from gen_bare_config import bare_config  # noqa: E402


def _env(cfg):
    d = tempfile.mkdtemp()
    secrets = os.path.join(d, "secrets.yaml")
    open(secrets, "w").write("{}\n")
    params = os.path.join(d, "robot.yaml")
    open(params, "w").write(yaml.safe_dump(cfg))
    return mcu_env.env_from_config(params, secrets)


def _with(**controller_keys):
    cfg = copy.deepcopy(bare_config("esp32"))
    cfg["base_controller"].update(controller_keys)
    return cfg


def test_a_named_imu_brings_its_datasheet_variance():
    """Without this a config that names its IMU still ships the firmware's
    1e-5 placeholder, which tells the EKF a cheap MPU6050 is as trustworthy as
    a BNO085."""
    cfg = _with()
    cfg["base_controller"]["sensors"]["imu"] = "MPU6050"
    env = _env(cfg)
    assert env["accel_cov"] == "0.0015"
    assert env["gyro_cov"] == "3e-06"


def test_a_sensor_without_orientation_gets_no_orientation_variance():
    cfg = _with()
    cfg["base_controller"]["sensors"]["imu"] = "MPU6050"
    assert "ori_cov" not in _env(cfg)
    cfg["base_controller"]["sensors"]["imu"] = "BNO085"
    assert _env(cfg)["ori_cov"] == "0.004"


def test_an_explicit_value_beats_the_datasheet():
    cfg = _with(imu_tuning={"accel_cov": 0.5})
    cfg["base_controller"]["sensors"]["imu"] = "MPU6050"
    assert _env(cfg)["accel_cov"] == "0.5"


def test_a_scalar_is_left_for_the_firmware_to_expand():
    """One number means "the same on every axis"; the firmware's envFloatVec
    does the expanding, so the env stays small."""
    env = _env(_with(imu_tuning={"twist_cov": 0.001}))
    assert env["twist_cov"] == "0.001"


def test_a_full_vector_is_written_in_order():
    env = _env(_with(imu_tuning={"pose_cov": [1, 2, 3, 4, 5, 6]}))
    assert env["pose_cov"] == "1,2,3,4,5,6"


def test_a_wrong_length_vector_is_refused():
    """Silently zero-filling a covariance would tell the EKF the robot is
    perfectly certain about the axes the user forgot."""
    assert "pose_cov" not in _env(_with(imu_tuning={"pose_cov": [1, 2, 3]}))


def test_an_all_zero_bias_is_not_a_calibration():
    assert "mag_bias" not in _env(_with(imu_tuning={"mag_bias": [0, 0, 0]}))
    assert "mag_bias" not in _env(_with(imu_tuning={"mag_bias": [1.0, 2.0]}))
    assert _env(_with(imu_tuning={"mag_bias": [1.5, -2.25, 0.75]}))["mag_bias"] \
        == "1.5,-2.25,0.75"


def test_the_barometer_address_can_be_named():
    """0x77 on the Waveshare General Driver board, 0x76 on most breakouts."""
    assert _env(_with(bmp280_addr="0x76"))["bmp280_addr"] == 0x76
    assert "bmp280_addr" not in _env(_with())


def test_the_simulated_room_is_configurable():
    """Simulation mode is this project's default, so the room the emulator raycasts
    is configuration: a Nav2 test wants the obstacle wall somewhere else
    without rebuilding."""
    env = _env(_with(simulation={"map_width": 8.0, "wall_obstacle": 0,
                                 "wall_x1": 1.25, "robot_mass": 12,
                                 "wheel_noise_rpm": 0.25}))
    assert env["sim_map_w"] == "8"
    assert env["sim_wall"] == 0
    assert env["sim_wall_x1"] == "1.25"
    assert env["sim_mass"] == "12"
    assert env["sim_noise_rpm"] == "0.25"


def test_a_silent_config_adds_none_of_these_keys():
    """Every one of them costs bytes in a 4 KB partition, and the firmware's
    own default is the right answer when the config is silent.

    The generated bare config is NOT silent any more -- it writes the whole
    `simulation` block out at the firmware's own defaults, deliberately, so that
    a config a person reads describes the whole simulated robot instead of only
    the parts somebody overrode (see test_sim_block_is_complete.py). That is a
    change in what the generator produces, not in this rule: a config that omits
    the block must still produce no keys, or "unset" would silently become
    "zero" -- a gearbox of no efficiency and a pack that never sags.
    """
    cfg = _with()
    cfg["base_controller"].pop("simulation", None)
    env = _env(cfg)
    for key in ("accel_cov", "gyro_cov", "ori_cov", "mag_cov", "pose_cov",
                "twist_cov", "env_cov", "mag_bias", "bmp280_addr",
                "sim_map_w", "sim_wall", "sim_mass", "sim_noise_rpm",
                "sim_gear_eff", "sim_coulomb", "sim_sag", "sim_sag_tau",
                "sim_drv_drop", "sim_drv_r"):
        assert key not in env, f"{key} was written for a config that never asked"


def test_the_written_block_still_fits_the_env_partition():
    """Writing the simulated world out in full costs bytes in a 4 KB partition.
    It is about 300 of them, which is affordable -- but only as long as somebody
    checks, and the generated bare config is the largest one this repo makes."""
    env = _env(_with())
    blob = "".join(f"{k}={v}\0" for k, v in env.items())
    assert len(blob) < mcu_env.DATA_LEN * 0.6, (
        f"the generated env is {len(blob)} bytes of {mcu_env.DATA_LEN}; "
        f"the margin for a robot with more sensors than the bare module is gone")


def test_the_key_names_match_the_config_engines_schema():
    """So a spec can move between the two projects without translation."""
    schema = os.path.expanduser(
        "~/code/linorobot2_hardware/tools/robot_config_engine/schema.json")
    if not os.path.isfile(schema):
        pytest.skip("the config engine is not checked out beside this repo")
    import json
    data = json.load(open(schema))
    sim = data.get("properties", {}).get("simulation")
    if not isinstance(sim, dict) or "properties" not in sim:
        pytest.skip("the checked-out config engine schema has no simulation section")
    props = sim["properties"]
    for key in ("robot_mass", "wheel_noise_rpm", "map_width", "map_height",
                "wall_obstacle", "wall_x1", "wall_y1", "wall_x2", "wall_y2"):
        assert key in props, f"{key} is not what the config engine calls it"


def _src(rel):
    return open(os.path.join(REPO_ROOT, rel)).read()


def _frontend_js():
    """The frontend is split into ordered classic scripts (app-*.js); read them
    all so symbol checks don't care which file a function landed in."""
    import glob
    parts = sorted(glob.glob(os.path.join(REPO_ROOT, "web", "frontend", "app-*.js")))
    assert parts, "no web/frontend/app-*.js files found"
    return "\n".join(open(p).read() for p in parts)


def test_a_global_does_not_read_the_env_in_its_constructor():
    """`Odometry odometry;` is a GLOBAL in main.cpp, so its constructor runs
    during static initialisation -- before the flash partition API is usable.
    Reading the env there returns nothing silently, and the board published the
    compiled-in 1e-4 while its env said 0.011. Caught on a Pico 2, 2026-09-21,
    which is the only way this kind of fault is ever caught.

    The same trap is documented for initSyslog(); this test is here so the next
    person moves the call instead of rediscovering it on hardware.
    """
    cpp = _src("firmware/common/lib/odometry/odometry.cpp")
    ctor = cpp[cpp.index("Odometry::Odometry()"):cpp.index("void Odometry::applyEnvCovariance")]
    assert "envFloatVec" not in ctor and "envFloat(" not in ctor, (
        "Odometry's constructor reads the env again -- it is a global, so this "
        "runs before the partition is readable and silently does nothing")
    assert "odometry->applyEnvCovariance();" in _src("firmware/src/main.cpp"), (
        "nothing calls applyEnvCovariance(), so the env values never load")


def test_the_simulated_imu_reads_the_same_covariance_keys():
    """Simulation mode publishes through SimIMUFromWheels, not IMUInterface, so
    without this the covariance a config sets reached every robot EXCEPT the
    simulated one -- which is the default here, and the one an EKF is usually
    tuned against first."""
    sim = _src("firmware/common/lib/encoder/sim_wheel.h")
    init = sim[sim.index("void initMsgs("):]
    init = init[:init.index("void update(")]
    for key in ("accel_cov", "gyro_cov", "ori_cov", "mag_cov"):
        assert f'envFloatVec("{key}"' in init, f"initMsgs ignores {key}"


def test_the_dac_pin_is_esp32_only():
    """Sweeping a hardware DAC is the only way to measure the ADC curve, and
    only the classic ESP32 has one. adc_lut.h gates the facility on exactly
    that, and adc_calibrate refuses to run anywhere else -- so writing dac_pin
    for an S2, an S3 or an RP2 spends bytes of a 4 KB partition describing a
    pin no code on that board will ever read."""
    for mcu, expected in (("esp32", 25), ("esp32s3", None),
                          ("pico2", None), ("pico", None)):
        cfg = copy.deepcopy(bare_config(mcu))
        cfg["base_controller"].setdefault("pins", {})["dac"] = 25
        assert _env(cfg).get("dac_pin") == expected, (
            f"{mcu}: dac_pin should be {expected}")
    # The S2 is gone from the family: the config engine rejects it, and a stale
    # config still naming it must not get a dac_pin either.
    cfg = copy.deepcopy(bare_config("esp32"))
    cfg["base_controller"]["mcu"] = "esp32s2"
    cfg["base_controller"].setdefault("pins", {})["dac"] = 25
    assert _env(cfg).get("dac_pin") is None, "esp32s2: dac_pin should be None"


def test_the_panel_does_not_offer_calibration_without_a_dac():
    """The firmware's own comment says "the app list is supposed to exclude it
    there" -- nothing did, so flashing adc_calibrate to a Pico left the robot
    running a tool that can only print an apology and idle."""
    js = _frontend_js()
    assert "function mcuHasDac(" in js and "applyDacAvailability" in js
    assert 'e === "esp32"' in js, (
        "mcuHasDac must not claim a DAC on the S2, the S3 or the RP2 boards")


def test_the_watchdog_timeout_is_one_key_for_both_families():
    """Until now the RP2 armed a hardware watchdog at a hardcoded 8000 ms and
    the ESP32 armed NOTHING: esp_task_wdt_reset() sat under a macro nobody
    defined and esp_task_wdt_init() was called from nowhere. One env key now,
    validated to the config engine's 1-300 s, with 0 meaning off."""
    for value, expected in ((None, None), (0, 0), (30, 30), (300, 300),
                            (301, None), (-1, None), ("x", None)):
        cfg = copy.deepcopy(bare_config("esp32"))
        if value is not None:
            cfg["base_controller"]["wdt_timeout"] = value
        assert _env(cfg).get("wdt_timeout") == expected, f"{value!r} -> {expected!r}"
    src = _src("firmware/src/main.cpp")
    assert "esp_task_wdt_init(" in src and "esp_task_wdt_add(" in src, (
        "the ESP32 watchdog is not armed")
    assert 'envU32("wdt_timeout"' in src


def test_the_calibration_tool_emits_the_curve_for_the_chart():
    """The table itself never leaves the board (it goes to the adclut
    partition); the chart needs the SHAPE, so the tool prints one tagged
    [ADC_JSON] line with the 257 knots it measured and a sample of the
    inverse -- the same convention as i2c_detect's [I2C_JSON]."""
    src = _src("firmware/src/tools/adc_calibrate.cpp")
    # In C source the JSON keys are written as \"knots\" -- the quotes are
    # escaped -- so look for the tag and the key names, not quoted JSON.
    assert '[ADC_JSON]' in src and 'knots' in src and '\\"lut\\"' in src
    js = _frontend_js()
    assert "adcCurveFromLine" in js and "[ADC_JSON]" in js
