"""Every image links TwistStamped only, and the firmware subscribes to it only.

The failure has no symptom other than not moving. A board subscribing the
other /cmd_vel type receives nothing, while still enumerating, still
publishing odometry, still answering every topic query.

The contract is stamped-only: the firmware subscribes to
geometry_msgs/TwistStamped on /cmd_vel and nothing else -- no plain-Twist
subscription, no `stamped_cmd_vel` env key or runtime toggle. Plain Twist
is bridged host-side by scripts/twist_to_stamped.py
(cmd_vel_unstamped -> cmd_vel). One image and one env block serve jazzy,
lyrical and rolling. A bare distro name in `strings` cannot show that --
hence FW_ROS_DISTRO=.
"""
import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))

import build_prebuilt  # noqa: E402

UNSTAMPED = ("humble", "iron", "jazzy")


def test_build_prebuilt_checks_twist_stamped_only_and_the_native_stamp():
    src = open(os.path.join(REPO_ROOT, "scripts", "build_prebuilt.py")).read()
    assert '"geometry_msgs::msg::dds_::TwistStamped_"' in src, \
        "build_prebuilt no longer checks that the image links TwistStamped"
    assert '"FW_ROS_DISTRO=native"' in src, \
        "build_prebuilt no longer checks the image's native stamp"
    # The plain-Twist DDS type must be rejected, not required.
    assert '"geometry_msgs::msg::dds_::Twist_" in words' in src, \
        "build_prebuilt no longer rejects a plain-Twist DDS type in the image"


def test_the_firmware_is_twist_stamped_only():
    main = open(os.path.join(REPO_ROOT, "firmware", "src", "main.cpp")).read()
    assert re.search(r'"(\\0)?FW_ROS_DISTRO=" FW_ROS_DISTRO', main)
    # The banner prints from the tag, which is what keeps it in the linked image.
    assert re.search(r"toolName\(app_mode\), FW_DISTRO,", main)
    # Stamped-only: one subscription, no env toggle, no unstamped fallback.
    assert "stamped_cmd_vel" not in main.replace(
        "// key selects a type, and mcu_env writes no `stamped_cmd_vel` key.", "")
    assert "twist_subscriber" not in main
    assert "twistCallback" not in main
    assert 'topicName("cmd_vel_unstamped")' not in main
    assert 'ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, TwistStamped)' in main
    assert 'topicName("cmd_vel")' in main
    assert "const bool unstamped" not in main


def test_release_yml_check_is_not_the_only_one():
    """CI runs on a tag; a locally cut release must be checked too."""
    ci = open(os.path.join(REPO_ROOT, ".github", "workflows", "release.yml")).read()
    assert "check_cmd_vel_contract" in ci
    src = open(os.path.join(REPO_ROOT, "scripts", "build_prebuilt.py")).read()
    assert "check_cmd_vel_contract(profile, img, distro)" in src, \
        "the script must check the artifact itself, not rely on CI"


def test_every_profile_is_native():
    for profile, (_mcu, _env, distro, _desc) in build_prebuilt.PROFILES.items():
        assert distro == "native", f"{profile}: distro {distro!r} is not native"


def _uf2(payload, base=0x10000000):
    """`payload` as a UF2 file, 256 bytes per block, the way picotool writes it."""
    import struct
    chunks = [payload[i:i + 256] for i in range(0, len(payload), 256)]
    out = b""
    for n, c in enumerate(chunks):
        hdr = struct.pack("<8I", 0x0A324655, 0x9E5D5157, 0x2000, base + 256 * n,
                          len(c), n, len(chunks), 0xE48BFF59)
        out += hdr + c.ljust(476, b"\0") + struct.pack("<I", 0x0AB16F30)
    return out


def test_a_string_across_a_uf2_block_boundary_is_found(tmp_path):
    """pico-lyrical, 2026-09-25: `strings` on the .uf2 saw the type name in two
    pieces and the check called TwistStamped missing from a good image."""
    body = (b"\0" * 240 + b"geometry_msgs::msg::dds_::TwistStamped_\0"
            + b"FW_ROS_DISTRO=native\0").ljust(1024, b"\0")
    img = tmp_path / "firmware.uf2"
    img.write_bytes(_uf2(body))
    assert b"geometry_msgs::msg::dds_::TwistStamped_" not in img.read_bytes(), "the fixture must straddle"
    build_prebuilt.check_cmd_vel_contract("t", str(img), "native")


def test_the_wrong_stamp_or_a_missing_type_fails(tmp_path):
    import pytest
    img = tmp_path / "firmware.bin"
    img.write_bytes(b"geometry_msgs::msg::dds_::TwistStamped_\0FW_ROS_DISTRO=native\0")
    build_prebuilt.check_cmd_vel_contract("t", str(img), "native")
    with pytest.raises(SystemExit):  # a distro-stamped image is not native
        img.write_bytes(b"geometry_msgs::msg::dds_::TwistStamped_\0FW_ROS_DISTRO=jazzy\0")
        build_prebuilt.check_cmd_vel_contract("t", str(img), "native")
    with pytest.raises(SystemExit):  # a missing TwistStamped fails
        img.write_bytes(b"FW_ROS_DISTRO=native\0")
        build_prebuilt.check_cmd_vel_contract("t", str(img), "native")
    with pytest.raises(SystemExit):  # a plain-Twist DDS type fails
        img.write_bytes(b"geometry_msgs::msg::dds_::Twist_\0geometry_msgs::msg::dds_::TwistStamped_\0FW_ROS_DISTRO=native\0")
        build_prebuilt.check_cmd_vel_contract("t", str(img), "native")
