"""Reference designs built on a vendor's own robot kit, and what they may differ in.

Every other reference is a board on the one default chassis (test_default_chassis):
nothing about its wheels or motors has been measured, so it ships the shared
numbers and two Nav2 results stay comparable. A kit is the opposite case -- the
chassis is a product with published wheels, gearmotors and encoders, and the
default chassis would be a guess about a robot whose numbers are known. So a
kit ships its vendor's numbers, and exactly these differences are allowed.

Nothing else is: the laser mount, the costmap radii, the frames and the rest of
the Nav2/EKF/SLAM template stay shared, so a kit still runs the same stack.
"""

KIT_CHASSIS = {
    # SparkFun XRP robot kit: 60 mm wheels on a 155 mm track, 140 rpm (4.5 V)
    # gearmotors with 585-count encoders, 0.8 kg. The left encoder is mounted
    # mirrored; the RP2 PIO encoder reads A and A+1, so the pins cannot be
    # swapped and the direction is an invert. All of it is from SparkFun's
    # schematic and XRPLib, and unverified on a kit until one is on the bench.
    "xrp": {
        "inverted": {"encoder1"},
        "simulation": {"robot_mass", "motor_stall_amps"},
    },
    # Maker's Pet mini (120 mm build pack): 43 mm wheels on a 105 mm track, 12 V
    # 200 rpm N20 gearmotors run to 180 rpm, 1035-count encoders, 0.34 kg. From
    # kaiaai/firmware's config_mini_bdc_30p.yaml; no unit is inverted there.
    # Unverified on a kit until one is on the bench.
    "makerspet_mini": {
        "inverted": set(),
        "simulation": {"robot_mass", "motor_stall_amps"},
    },
    # The MC200 4WD mecanum kit (MC200_CHASSIS below), under three designs: the Arduino
    # UNO Q, the Pico 2 mecanum and the Yahboom YB-EET01. No unit is inverted.
    "unoq": {
        "inverted": set(),
        "simulation": {"robot_mass", "motor_stall_amps"},
        "chassis": "MC200",
    },
    "pico2_mecanum": {
        "inverted": set(),
        "simulation": {"robot_mass", "motor_stall_amps"},
        "chassis": "MC200",
    },
    "yb_eet01": {
        "inverted": set(),
        "simulation": {"robot_mass", "motor_stall_amps"},
        "chassis": "MC200",
        # The one key this design may differ on: the board's ESP32-S3 PCNT counts
        # half-quadrature (attachHalfQuad, 2x), while the UNO Q's STM32 and the Pico 2's
        # PIO count full-quadrature (4x), so the same MC200 motor that counts 887
        # full-quadrature counts 444 here (120 rpm motor batches count ~473).
        "kinematics_overrides": {"counts_per_rev": 444},
    },
}

# One kit chassis under several designs: its numbers, once. Each design file still
# spells them out (every tool reads a design as plain YAML), and
# test_kit_designs_share_their_chassis holds every design that names a chassis here to
# exactly these values.
#
# The MC200: 80 mm mecanum wheels (37 mm wide) that ROLL as 75 mm, wheel centres
# 0.205 x 0.095 m, 25 mm gear motors with Hall encoders -- 887 counts per wheel turn and
# 177 rpm on a 3S pack -- a 200 x 150 mm plate, 1.65 kg built. Measured on an MC200: a
# tachometer for rpm and counts, the LiDAR (scripts/speed_check.py) for the wheel and the
# spacing (the 0.209 / 0.096 m read off the kit's photo and drawing sum to within 2 %).
# The 887 is a FULL-quadrature count (the UNO Q's STM32 and the Pico 2's PIO count 4x);
# the ESP32-S3's PCNT counts half-quadrature, so yb_eet01 overrides counts_per_rev to 444.
CHASSIS = {
    "MC200": {
        "kinematics": {
            "base_type": "mecanum",
            "wheel_diameter": 0.075,
            "lr_wheels_distance": 0.205,
            "fr_wheels_distance": 0.095,
            "max_rpm": 177,
            "counts_per_rev": 887,
            "motor_operating_voltage": 11.1,
            "motor_power_max_voltage": 11.1,
            # The wheel loop, by hand on the floor on our MC200s (UNO Q 2026-10-14,
            # Yahboom 2026-10-18): the same 10-bit PWM and PID code under both designs.
            "pid": {"kp": 4.0, "ki": 2.0, "kd": 0.0},
        },
        "geometry": {
            "body": {"length": 0.2, "width": 0.15, "mass": 1.0},
            "wheel": {"width": 0.037, "mass": 0.12},
        },
        "simulation": {"robot_mass": 1.65, "motor_stall_amps": 4.5},
    },
}

# What a kit's own motors change. These are the keys
# scripts/drivetrain_report.py derives from the drivetrain, so a kit's values
# are the tool's output for its motors rather than a second set of numbers.
DERIVED_NAV2_KEYS = {
    ("nav2", "velocity_smoother", "ros__parameters", "max_velocity"),
    ("nav2", "velocity_smoother", "ros__parameters", "min_velocity"),
    ("nav2", "velocity_smoother", "ros__parameters", "max_accel"),
    ("nav2", "velocity_smoother", "ros__parameters", "max_decel"),
    ("nav2", "controller_server", "ros__parameters", "FollowPath", "desired_linear_vel"),
    ("nav2", "controller_server", "ros__parameters", "FollowPath", "rotate_to_heading_angular_vel"),
    ("nav2", "controller_server", "ros__parameters", "FollowPath", "max_angular_accel"),
    ("nav2", "behavior_server", "ros__parameters", "max_rotational_vel"),
    ("nav2", "behavior_server", "ros__parameters", "min_rotational_vel"),
    ("nav2", "behavior_server", "ros__parameters", "rotational_acc_lim"),
}


def kit(config_name):
    """The kit entry for 'xrp_config.yaml' or 'xrp', or None for a default-chassis design."""
    name = config_name[: -len("_config.yaml")] if config_name.endswith("_config.yaml") else config_name
    return KIT_CHASSIS.get(name)
