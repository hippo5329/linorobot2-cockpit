"""The UNO Q's Zephyr image is one distro-independent binary (native lino_xrce).

FW_ROS_DISTRO is "native", never a distro: /cmd_vel Twist vs TwistStamped is
chosen at run time from the env block's `stamped_cmd_vel`, so the same image
serves Jazzy, Lyrical and Rolling without reflashing. The build takes no
MICROROS_DISTRO, clones no micro_ros_zephyr_module, and runs no
microros_lyrical.py.
"""
import os
import re

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UNOQ = os.path.join(REPO_ROOT, "firmware", "zephyr", "unoq")


def _read(*p):
    return open(os.path.join(UNOQ, *p)).read()


def test_cmake_is_native_and_distro_independent():
    c = _read("fw", "CMakeLists.txt")
    assert 'FW_ROS_DISTRO="native"' in c
    assert not re.search(r'FW_ROS_DISTRO="(humble|iron|jazzy|kilted|lyrical|rolling)"', c)
    assert "LINO_XRCE_NATIVE" in c
    assert "micro_ros_zephyr_module" not in c
    assert "XRCE_CLIENT_ROOT" in c and "MICRO_CDR_ROOT" in c
    assert "lino_xrce_zephyr_transport.cpp" in c
    assert "lino_xrce_msgs.c" in c and "lino_xrce_session.c" in c and "lino_xrce_compat.cpp" in c


def test_prj_conf_has_no_microros_module():
    assert "CONFIG_MICROROS" not in _read("fw", "prj.conf")


def test_build_sh_takes_no_distro_and_no_module():
    b = _read("build.sh")
    assert "MICROROS_DISTRO" not in b
    assert "micro_ros_zephyr_module" not in b
    assert "microros_lyrical" not in b
    assert "xrce_pins.env" in b
    assert "UXRCE_CLIENT_REPO" in b and "MICRO_CDR_REPO" in b
    assert "gen_firmware_header.py" in b and "--distro" not in b


def test_no_microros_lyrical_or_module_files_remain():
    assert not os.path.exists(os.path.join(UNOQ, "microros_lyrical.py"))
    assert not os.path.exists(os.path.join(UNOQ, "patches"))
    assert not os.path.exists(os.path.join(UNOQ, "base"))
    assert not os.path.exists(os.path.join(UNOQ, "app"))
