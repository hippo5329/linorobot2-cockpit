"""The env partition: layout, CRC, and what a config turns into."""
import os
import zlib

import copy

import mcu_env
import yaml

from gen_bare_config import bare_config

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REF = os.path.join(REPO_ROOT, "config", "reference")
SECRETS_EXAMPLE = os.path.join(REPO_ROOT, "config", "secrets.yaml.example")


def test_encode_decode_roundtrip():
    env = {"baud": "1500000", "wifi_ssid": "bench", "m1_pwm": "25", "node": "x_base_node"}
    blob = mcu_env.encode(env)
    assert len(blob) == mcu_env.ENV_SIZE
    assert mcu_env.decode(blob) == env


def test_layout_is_uboot_crc32_then_nul_separated_pairs():
    blob = mcu_env.encode({"a": "1", "b": "two"})
    crc = int.from_bytes(blob[:4], "little")
    assert crc == zlib.crc32(blob[4:]) & 0xFFFFFFFF
    body = blob[4:]
    assert body.startswith(b"a=1\0b=two\0\0")
    assert set(body[len(b"a=1\0b=two\0\0"):]) == {0xFF}


def test_corrupt_crc_is_rejected():
    import pytest
    blob = bytearray(mcu_env.encode({"a": "1"}))
    blob[0] ^= 0xFF
    # decode() is CLI-shaped: a bad CRC is a hard stop, not a value.
    with pytest.raises(SystemExit):
        mcu_env.decode(bytes(blob))


def _env(name):
    return mcu_env.env_from_config(os.path.join(REF, f"{name}_config.yaml"), SECRETS_EXAMPLE, "192.0.2.1")


def reference_params(name):
    with open(os.path.join(REF, f"{name}_config.yaml")) as fh:
        return yaml.safe_load(fh)


def _with(params, **sections):
    """A copy of `params` with one or more sub-dicts of base_controller merged."""
    out = copy.deepcopy(params)
    for key, patch in sections.items():
        out["base_controller"].setdefault(key, {}).update(patch)
    return out


def _env_from_params(params):
    import tempfile
    fd, path = tempfile.mkstemp(suffix="_config.yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(params, fh, sort_keys=False)
    try:
        return mcu_env.env_from_config(path, SECRETS_EXAMPLE, "192.0.2.1")
    finally:
        os.unlink(path)


def _bare_env(mcu, tmp_path):
    """The generated bare config, through the same path as a shipped one.

    There is no bare *file* any more -- scripts/gen_bare_config.py is the rule
    -- so write the generated config out and read it back exactly as
    env_from_config would read a reference, rather than testing a dict.
    """
    path = tmp_path / f"bare_{mcu}_config.yaml"
    path.write_text(yaml.safe_dump(bare_config(mcu), sort_keys=False))
    return mcu_env.env_from_config(str(path), SECRETS_EXAMPLE, "192.0.2.1")


def test_gendrv_carries_the_boards_facts():
    env = _env("gendrv")
    assert env["baud"] == 1500000    # the runtime micro-ROS rate, not the upload rate
    assert env["transport"] == "serial"
    assert env["motor_driver"] == "bts7960"
    # BTS7960 order: in_a is the forward PWM (tests/test_gendrv_bts7960_pin_order.py)
    assert (env["m1_pwm"], env["m1_in_a"], env["m1_in_b"]) == (25, 17, 21)
    assert (env["m2_pwm"], env["m2_in_a"], env["m2_in_b"]) == (26, 23, 22)
    assert (env["m1_enc_a"], env["m1_enc_b"], env["m2_enc_a"], env["m2_enc_b"]) == (34, 35, 16, 27)
    assert (env["i2c_sda"], env["i2c_scl"]) == (32, 33)
    assert env["node"] == "gendrv_base_node"
    assert env["lidar_rx"] == 4 and env["lidar_baud"] == 230400
    assert "gpio_out" not in env, "the BTS7960 driver drives its own enable pins now"


def test_dual_core_key_follows_the_config():
    # Booleans reach the env as "1"/"0" strings; pins and rates as ints.
    # Both cases are BUILT: reading the "off" case out of gendrv made this a
    # test of that file, and it went red when gendrv turned dual core on.
    params = reference_params("gendrv")
    params["base_controller"]["use_dual_core"] = True
    assert str(_env_from_params(params)["dual_core"]) == "1"
    params["base_controller"]["use_dual_core"] = False
    assert str(_env_from_params(params)["dual_core"]) == "0"
    # RP2 has no dual-core port, so the key never reaches the env at all.
    assert "dual_core" not in _env("pico2_mecanum")


def test_sensor_three_state_mapping():
    # gendrv declares every chip on the Waveshare board: publish flags are 1s.
    env = _env("gendrv")
    assert (env["pub_mag"], env["pub_battery"], env["pub_env"]) == (1, 1, 1)
    # pico2_mecanum declares an ICM-20948 (with internal AK09916 mag), a battery
    # divider and a BMP280, so all publish flags are on.
    env = _env("pico2_mecanum")
    assert (env["pub_mag"], env["pub_battery"], env["pub_env"]) == (1, 1, 1)
    # Without a magnetometer and with simulation disabled, pub_mag is off.
    no_mag = _env_from_params(_with(reference_params("pico2_mecanum"), sensors={"mag": "NONE", "use_sim_mag": False}))
    assert (no_mag["pub_mag"], no_mag["pub_battery"], no_mag["pub_env"]) == (0, 1, 1)


def test_bare_config_has_no_real_pins(tmp_path):
    """Generated, not stored -- and the rule holds on every board.

    This used to read rover_pico2_config.yaml. The bare designs are generated
    now (one rule, four boards), so assert the rule on all of them: nothing
    driven, nothing on the bus, every sensor simulated.
    """
    for mcu in ("pico", "pico2", "esp32", "esp32s3"):
        env = _bare_env(mcu, tmp_path)
        assert str(env["sim_wheel"]) == "1", mcu
        # There is no sim_imu key: the IMU is chosen by name at runtime
        # (sensor_factory), and "sim" is the name of the simulated driver.
        assert str(env["imu"]).lower() == "sim", mcu
        assert str(env["sim_ld19"]) == "1", mcu
        assert all(env[f"m{i}_pwm"] == -1 for i in range(1, 5)), mcu
        # No battery, no environmental sensor -- but the simulated magnetometer
        # IS published. use_sim_mag rotates a world field to the room heading
        # for one purpose, anchoring madgwick, and `mag: NONE` here means "no
        # chip", not "silence the simulation of one". The old expectation of
        # pub_mag == 0 was the bug: /imu/mag had no publisher, madgwick with a
        # mag waited forever, /imu/data went to 0 Hz and the EKF lost its IMU.
        # The same holds for the barometer (`env: NONE` + use_sim_env) and the
        # battery (`current: NONE` + use_sim_battery): each is the simulated one,
        # and pub_* == 0 kept it off the air (2026-09-25).
        assert (env["pub_mag"], env["pub_battery"], env["pub_env"]) == (1, 1, 1), mcu


def test_mecanum_reference_has_four_motors():
    env = _env("pico2_mecanum")
    assert env["base"] == "mecanum"
    for i in range(1, 5):
        assert env[f"m{i}_in_a"] >= 0 and env[f"m{i}_enc_a"] >= 0
    assert env["m1_cpr"] == 887   # the MC200 kit's, by tachometer (kit_chassis.CHASSIS)


def test_one_encoders_counts_per_rev_overrides_the_kinematics():
    params = reference_params("pico2_mecanum")
    params["base_controller"]["pins"]["encoder3"]["counts_per_rev"] = 448   # a replaced motor
    env = _env_from_params(params)
    assert env["m3_cpr"] == 448
    assert [env[f"m{i}_cpr"] for i in (1, 2, 4)] == [887, 887, 887]


def test_redact_hides_the_psk():
    env = {"wifi_psk": "hunter2", "wifi_ssid": "bench"}
    r = mcu_env.redact(env)
    assert r["wifi_psk"] != "hunter2" and r["wifi_ssid"] == "bench"


def test_battery_sim_lidar_and_geometry_reach_the_env():
    env = _env("pico2_mecanum")
    assert (env["battery_pin"], env["bat_r1"], env["bat_r2"]) == (26, 30000, 7500)
    assert env["sim_ld19"] == "0"          # a real LD19 on the robot computer
    assert "lidar_x" in env
    # gendrv drives a real LD19 now (the merge with gendrv_real), so flip the
    # flag on a copy: what is under test is that the emulator raycasts from the
    # config's LiDAR pose, not which board happens to ship with it on.
    # Every default config now shares one chassis with the laser at the base
    # origin, so state the pose here: what is under test is that the emulator
    # raycasts from the config's LiDAR pose, not what that pose happens to be.
    params = _with(reference_params("gendrv"), sensors={"use_sim_ld19": True})
    params.setdefault("geometry", {}).setdefault("laser", {})["x"] = 0.12
    sim = _env_from_params(params)
    assert sim["sim_ld19"] == "1"
    assert float(sim["lidar_x"]) == 0.12   # the emulator raycasts from the config's LiDAR pose
    assert "pwm_min" not in sim and "pwm_max" not in sim   # derived from pwm_bits on the board


def test_sim_mode_overrides_a_config_that_names_real_hardware():
    """--mode sim means simulate what the bench lacks, whatever the YAML says.

    gendrv_config.yaml describes a real LD19 on GPIO 4 (use_sim_ld19: false).
    Under --mode sim the env still carried sim_ld19 0, the board emitted
    nothing on the LiDAR bridge, and /scan could never arrive -- both distros.
    """
    env = _env("gendrv")
    assert env["sim_ld19"] == "0" and env["imu"] != "sim"      # the config, as written
    changed = mcu_env.apply_sensor_mode(env, "sim")
    assert env["sim_ld19"] == "1" and env["sim_wheel"] == "1" and env["sim_env"] == "1"
    assert env["imu"] == "sim" and env["mag"] == "sim"
    assert "sim_ld19" in changed and "imu" in changed
    # the LED is not a sensor: simulation mode drives the real one
    assert env.get("led") == mcu_env.env_from_config(
        os.path.join(REF, "gendrv_config.yaml"), SECRETS_EXAMPLE, "192.0.2.1").get("led")


def test_real_mode_restores_the_named_drivers_and_config_mode_is_a_no_op():
    env = _env("gendrv")
    mcu_env.apply_sensor_mode(env, "sim")
    mcu_env.apply_sensor_mode(env, "real", os.path.join(REF, "gendrv_config.yaml"))
    assert env["sim_ld19"] == "0" and env["sim_wheel"] == "0"
    assert env["imu"] == "qmi8658" and env["mag"] == "ak09918"
    untouched = _env("gendrv")
    assert mcu_env.apply_sensor_mode(dict(untouched), "config") == []
    assert mcu_env.apply_sensor_mode(dict(untouched), None) == []


def test_the_pipeline_and_the_flasher_carry_the_mode_to_the_env():
    pipe = open(os.path.join(REPO_ROOT, "scripts", "one_click_pipeline.py")).read()
    assert 'return {"sim": "sim", "real": "real"}.get(mode)' in pipe
    assert pipe.count('argv += ["--sensors", sensors]') == 2, "both flash paths must forward it"
    assert "sensors=sensors_for_mode(args.mode)" in pipe
    flash = open(os.path.join(REPO_ROOT, "scripts", "flash_mcu.py")).read()
    assert 'cmd += ["--sensors", sensors]' in flash


def _auto_params():
    return {"kinematics": {"stamped_cmd_vel": "auto"}}


def test_stamped_cmd_vel_auto_resolves_from_ros_distro(monkeypatch):
    # Single distro-independent xrce-native firmware: `auto` must resolve
    # from ROS_DISTRO, not from a distro baked into the image.
    for distro, expected in (
        ("jazzy", "0"), ("humble", "0"), ("iron", "0"),
        ("lyrical", "1"), ("rolling", "1"), ("kilted", "1"),
    ):
        monkeypatch.setenv("ROS_DISTRO", distro)
        assert mcu_env.hardware_env(_auto_params())["stamped_cmd_vel"] == expected, distro
    # Case/whitespace-insensitive, like the rest of the env parsing.
    monkeypatch.setenv("ROS_DISTRO", "  Lyrical ")
    assert mcu_env.hardware_env(_auto_params())["stamped_cmd_vel"] == "1"


def test_stamped_cmd_vel_auto_omitted_when_ros_distro_unset_or_unknown(monkeypatch):
    monkeypatch.delenv("ROS_DISTRO", raising=False)
    assert "stamped_cmd_vel" not in mcu_env.hardware_env(_auto_params())
    monkeypatch.setenv("ROS_DISTRO", "noetic")
    assert "stamped_cmd_vel" not in mcu_env.hardware_env(_auto_params())
    monkeypatch.setenv("ROS_DISTRO", "")
    assert "stamped_cmd_vel" not in mcu_env.hardware_env(_auto_params())


def test_stamped_cmd_vel_explicit_yaml_overrides_auto(monkeypatch):
    # Explicit true/false/1/0/yes/no in YAML wins over ROS_DISTRO.
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    assert mcu_env.hardware_env({"kinematics": {"stamped_cmd_vel": True}})["stamped_cmd_vel"] == "1"
    assert mcu_env.hardware_env({"kinematics": {"stamped_cmd_vel": "yes"}})["stamped_cmd_vel"] == "1"
    monkeypatch.setenv("ROS_DISTRO", "lyrical")
    assert mcu_env.hardware_env({"kinematics": {"stamped_cmd_vel": False}})["stamped_cmd_vel"] == "0"
    assert mcu_env.hardware_env({"kinematics": {"stamped_cmd_vel": "0"}})["stamped_cmd_vel"] == "0"
    # base_controller spelling takes precedence over kinematics, as before.
    params = {"base_controller": {"stamped_cmd_vel": "false"},
              "kinematics": {"stamped_cmd_vel": "auto"}}
    assert mcu_env.hardware_env(params)["stamped_cmd_vel"] == "0"
