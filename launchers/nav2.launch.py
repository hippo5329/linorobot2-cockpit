#!/usr/bin/env python3
# ==============================================================================
# nav2.launch.py — Linorobot2 Cockpit Nav2 Launcher
#
# Reads Nav2 configuration from <config dir>/<robot>_config.yaml as single source of truth.
# ==============================================================================

import copy
import os
import sys
import re
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
import cockpit_paths  # noqa: E402  (the user's config dir, never the repo's)

DEFAULT_ROBOT = cockpit_paths.DEFAULT_ROBOT
CONFIG_DIR = cockpit_paths.ensure_config_dir(quiet=True)


def default_params_path():
    """
    <config dir>/<robot>_config.yaml for the default robot, or whichever robot config
    exists. One robot per file, one base controller per robot.
    """
    preferred = os.path.join(CONFIG_DIR, f"{DEFAULT_ROBOT}_config.yaml")
    if os.path.isfile(preferred):
        return preferred
    if os.path.isdir(CONFIG_DIR):
        for f in sorted(os.listdir(CONFIG_DIR)):
            if f.endswith("_config.yaml") and not f.startswith("secrets"):
                return os.path.join(CONFIG_DIR, f)
    return preferred


DEFAULT_PARAMS = default_params_path()


def resolve_params_path(context):
    """Pick the robot config this launch is actually for.

    `controller:=` only ever relabelled what DEFAULT_PARAMS already held, so a
    launch for one robot ran with another robot's file: bringup for esp32_wifi
    (transport udp4, /dev/ttyUSB0) came up as transport='serial' on
    /dev/ttyACM0 because pico2_mecanum_config.yaml is the default. The name has to
    select the file, not decorate it -- §3, one robot per file.

    Order: an explicit config_file, then robot:=, then controller:= by filename,
    then the config whose base_controller.name matches. `robot:=` was being
    passed by one_click_pipeline.py and silently ignored, because an undeclared
    launch argument is still a launch configuration -- it just has to be read.
    """
    explicit = (context.launch_configurations.get("config_file") or "").strip()
    if explicit and os.path.isfile(explicit) and explicit != DEFAULT_PARAMS:
        return explicit

    for key in ("robot", "controller"):
        name = (context.launch_configurations.get(key) or "").strip()
        if not name:
            continue
        cand = os.path.join(CONFIG_DIR, f"{name}_config.yaml")
        if os.path.isfile(cand):
            return cand

    controller_name = (context.launch_configurations.get("controller") or "").strip()
    if controller_name and os.path.isdir(CONFIG_DIR):
        for fname in sorted(f for f in os.listdir(CONFIG_DIR)
                            if f.endswith("_config.yaml") and not f.startswith("secrets")):
            path = os.path.join(CONFIG_DIR, fname)
            cand = load_yaml(path)
            if (cand.get("base_controller") or {}).get("name") == controller_name:
                return path

    return explicit if explicit and os.path.isfile(explicit) else DEFAULT_PARAMS



def load_yaml(path):
    if not os.path.isfile(path):
        return {}
    with open(path, "r") as f:
        try:
            return yaml.safe_load(f) or {}
        except Exception:
            return {}


def _managed_node_names(src: str) -> list:
    """The servers navigation_launch.py starts, read from the file that will start them.

    Spelled two different ways across releases -- a module-level
    `lifecycle_nodes = [...]` in the jazzy era, a `get_lifecycle_nodes()` returning
    a tuple in nav2 1.5.1 -- and the set itself grew (route_server, docking_server,
    following_server). Reading it beats hardcoding either list: a manager handed a
    node that was never started waits for it forever, and one missing a node leaves
    that node unconfigured while the rest go active.
    """
    for pattern in (
        r"lifecycle_nodes\s*=\s*\[(.*?)\]",
        r"def get_lifecycle_nodes\([^)]*\):\s*return\s*[\(\[](.*?)[\)\]]",
    ):
        m = re.search(pattern, src, re.S)
        if m:
            names = re.findall(r"'([a-z0-9_]+)'", m.group(1))
            if names:
                return names
    return []


_NAV2_FRAME_KEYS = {"global_frame", "robot_base_frame", "odom_frame", "base_frame",
                    "base_frame_id", "odom_frame_id", "robot_base_frame_id", "fixed_frame"}
# Topic values nav2 names that are ROOT-absolute in the shipped config and so
# would ignore the namespace; rewrite them under /<prefix>/.
_NAV2_TOPIC_KEYS = {"topic", "scan_topic", "map_topic", "odom_topic",
                    "footprint_topic", "cmd_vel_in_topic", "cmd_vel_out_topic",
                    "local_costmap_topic", "global_costmap_topic",
                    "local_footprint_topic", "global_footprint_topic", "state_topic"}


def _prefix_nav2_namespace(node, ns):
    """Prefix nav2's frame names and its absolute topic references in place, so
    a namespaced nav2 stack refers to this robot's frames and topics.
    - frame values      -> <ns>/<frame>
    - absolute topics    (/scan) -> /<ns>/scan ; relative ones are left to the
      namespace to resolve.
    Booleans and non-strings are left alone (e.g. map_subscribe_transient_local)."""
    if isinstance(node, dict):
        for k, v in node.items():
            if isinstance(v, str) and k in _NAV2_FRAME_KEYS:
                node[k] = f"{ns}/{v}" if v and not v.startswith(f"{ns}/") else v
            elif isinstance(v, str) and k in _NAV2_TOPIC_KEYS and v.startswith("/"):
                node[k] = f"/{ns}{v}" if not v.startswith(f"/{ns}/") else v
            else:
                _prefix_nav2_namespace(v, ns)
    elif isinstance(node, list):
        for item in node:
            _prefix_nav2_namespace(item, ns)


def drop_cm_source(cm_params, name):
    """Take observation source `name` out of a collision_monitor block, with
    every polygon's reference to it. A polygon may name its sources
    (`sources_names`; unset means all of them), and the monitor refuses to
    configure when one names a source that is not declared -- so a polygon
    left with none is dropped too: it watched only that sensor."""
    cm_params["observation_sources"] = [
        s for s in (cm_params.get("observation_sources") or []) if s != name
    ]
    cm_params.pop(name, None)
    kept = []
    for poly in cm_params.get("polygons") or []:
        block = cm_params.get(poly)
        names = block.get("sources_names") if isinstance(block, dict) else None
        if names is not None and name in names:
            names = [s for s in names if s != name]
            if not names:
                cm_params.pop(poly, None)
                continue
            block["sources_names"] = names
        kept.append(poly)
    if "polygons" in cm_params:
        cm_params["polygons"] = kept


def footprint_reach(nav2_data) -> float:
    """How far the robot reaches from its centre (m): the local costmap's robot_radius, or the
    footprint polygon's farthest corner; 0.2 when the config says neither."""
    import math  # here: the tests lift this function out of the module, without its imports
    import yaml
    lc = ((nav2_data.get("local_costmap") or {}).get("local_costmap") or {}).get("ros__parameters") or {}
    fp = lc.get("footprint")
    if isinstance(fp, str) and fp.strip().startswith("["):
        try:
            pts = yaml.safe_load(fp)
            return max(math.hypot(float(x), float(y)) for x, y in pts)
        except Exception:
            pass
    try:
        return float(lc.get("robot_radius", 0.2))
    except (TypeError, ValueError):
        return 0.2


def sonar_forward_zones(cm_params, reach):
    """The sonar slows and stops forward motion only, in polygons of its own; the footprint polygons
    keep the other sources.

    A front sonar sees what lies under a LiDAR's plane, and right at the bumper -- inside a circular
    footprint, or the sensor itself inside it. An echo there puts its points inside the
    FootprintApproach polygon, whose collision time is then 0 for every command (nav2_collision_monitor
    Polygon::getCollisionTime): the monitor zeroes all of them, backing away included, and Nav2's own
    BackUp fails. A hexapod with its sonar inside its 0.17 m footprint stood frozen against a chair
    leg 8.5 cm ahead until it was reversed by hand (2026-11-09). So: SonarSlow (to 30 %) and SonarStop,
    velocity polygons that hold their zones only while x > 0.02 m/s and otherwise a sliver far behind
    the robot, where no echo of a forward sensor can be -- a velocity polygon keeps its last shape for
    a velocity no sub-polygon covers, so every velocity is covered. Left alone when the config already
    gives the sonar a polygon of its own (sources_names), or when the sonar is the only source."""
    sources = list(cm_params.get("observation_sources") or [])
    if "sonar" not in sources:
        return False
    others = [s for s in sources if s != "sonar"]
    polys = list(cm_params.get("polygons") or [])
    named = [cm_params.get(p) or {} for p in polys]
    if not others or any("sonar" in (b.get("sources_names") or []) for b in named if isinstance(b, dict)):
        return False
    for b in named:
        if isinstance(b, dict) and b.get("sources_names") is None:
            b["sources_names"] = list(others)

    def box(x, y):
        return f"[[{x:.2f}, {y:.2f}], [{x:.2f}, {-y:.2f}], [0.00, {-y:.2f}], [0.00, {y:.2f}]]"

    behind = f"[[{-reach - 0.35:.2f}, 0.01], [{-reach - 0.35:.2f}, -0.01], [{-reach - 0.37:.2f}, -0.01], [{-reach - 0.37:.2f}, 0.01]]"
    half = round(0.7 * reach, 2)
    for name, action, ahead, extra in (("SonarSlow", "slowdown", reach + 0.23, {"slowdown_ratio": 0.3}),
                                       ("SonarStop", "stop", reach + 0.08, {})):
        cm_params[name] = dict({
            "type": "velocity_polygon", "action_type": action, "sources_names": ["sonar"],
            "min_points": 3, "holonomic": False, "velocity_polygons": ["ahead", "other"],
            "ahead": {"points": box(ahead, half), "linear_min": 0.02, "linear_max": 10.0,
                      "theta_min": -10.0, "theta_max": 10.0},
            "other": {"points": behind, "linear_min": -10.0, "linear_max": 0.02,
                      "theta_min": -10.0, "theta_max": 10.0},
            "visualize": False, "enabled": True}, **extra)
        polys.append(name)
    cm_params["polygons"] = polys
    return True


def has_real_sonar(params) -> bool:
    """Does this robot actually have a sonar: an HC-SR04 wired, or one on I2C?

    The pins are the robot's own answer. The firmware reads the same two keys
    and publishes /sonar from the hardware only when both are >= 0; a board
    that reports -1 never drives a trigger line and never echoes one back.

    This matters far more than it looks. A collision_monitor source that does
    not publish does not degrade quietly -- it STOPS THE ROBOT, by design:

        [collision_monitor]: Robot to stop due to invalid source.
        Either due to data not published yet, or to lack of new data

    That is the correct fail-safe for a sensor that died mid-drive. It is also
    a robot that can never move if the sensor was never fitted. So the source
    is declared from the pins, not from taste, and a config that asks for one
    on a board with no pins is overruled below rather than obeyed.
    """
    base = (params or {}).get("base_controller") or {}
    # A sonar on a bus has no trigger or echo pin: its address is the answer
    # (base_controller.sonar.i2c_address, e.g. Hiwonder's I2C module at 0x77
    # on the miniHexa). Declared by the robot's config, like the pins.
    i2c = (base.get("sonar") or {}).get("i2c_address")
    try:
        if i2c is not None and (int(i2c, 0) if isinstance(i2c, str) else int(i2c)) >= 0:
            return True
    except (TypeError, ValueError):
        pass
    pins = base.get("pins") or {}
    sonar = pins.get("sonar") or {}
    try:
        return int(sonar.get("trigger", -1)) >= 0 and int(sonar.get("echo", -1)) >= 0
    except (TypeError, ValueError):
        return False


def add_tof_obstacle_source(nav2_data, params) -> list:
    """The 8x8 ToF (base_controller.tof) is an obstacle source for the costmaps and the
    collision monitor: tof/points, a PointCloud2 from tof_matrix_node.py.

    It is there for what a 2D LiDAR passes over -- a box, a step, a chair leg below the
    LiDAR's plane -- so its points are taken from just above the floor up to the robot's
    height (tof.floor_clearance, tof.max_height, both measured from the floor). Those two
    are converted here: base_link, and odom which starts at it, are ground_clearance ABOVE
    the floor (gen_robot_description.ground_clearance_m), so the floor is at minus that in
    the frames Nav2 filters in. For the same reason the voxel layer's grid is lowered to
    the floor (origin_z), or everything under axle height would fall outside it unmarked.

    In the collision monitor it gets its own forward slow/stop zones (TofSlow, TofStop),
    like the sonar (sonar_forward_zones): a sensor at the bumper puts points inside the
    footprint polygon, whose collision time is then 0 for every command, backing away
    included. The footprint polygons keep the other sources.

    Returns what it changed. Nothing when no ToF is fitted -- a declared source that never
    publishes stops the robot.
    """
    import math  # here: the tests lift this function out of the module
    import tof_matrix
    import gen_robot_description as grd
    controller = (params or {}).get("base_controller") or {}
    try:
        tof = tof_matrix.tof_settings(controller)
    except ValueError as e:
        print(f"[nav2] 8x8 ToF not added: {e}")
        return []
    if not tof:
        return []
    clearance = grd.ground_clearance_m(params or {})
    lo = round(tof["floor_clearance"] - clearance, 3)      # in base_link / odom: the floor is -clearance
    hi = round(tof["max_height"] - clearance, 3)
    topic = "/" + tof_matrix.POINTS_TOPIC
    changed = []
    for cm in ("local_costmap", "global_costmap"):
        block = nav2_data.get(cm) or {}
        rp = (block.get(cm) or {}).get("ros__parameters") or block.get("ros__parameters") or {}
        for layer in rp.get("plugins") or []:
            lp = rp.get(layer)
            if not isinstance(lp, dict):
                continue
            raw = lp.get("observation_sources") or ""
            sources = list(raw) if isinstance(raw, (list, tuple)) else str(raw).split()
            if "scan" not in sources or "tof" in sources or not isinstance(lp.get("scan"), dict):
                continue
            src = dict(lp["scan"])
            src.update({
                "topic": topic,
                "data_type": "PointCloud2",
                "min_obstacle_height": lo,
                "max_obstacle_height": hi,
                "obstacle_min_range": 0.0,
                "obstacle_max_range": min(tof["max_range"], 2.5),
                "raytrace_min_range": 0.0,
                "raytrace_max_range": tof["max_range"],
                "inf_is_valid": False,
            })
            lp["tof"] = src
            lp["observation_sources"] = (sources + ["tof"]) if isinstance(raw, (list, tuple)) \
                else " ".join(sources + ["tof"])
            # A voxel grid starts at origin_z; lower it to the floor so the ToF's low points
            # land in it (the LiDAR's, above, are unaffected).
            if "z_voxels" in lp:
                origin = float(lp.get("origin_z", 0.0))
                if origin > -clearance:
                    res = float(lp.get("z_resolution", 0.05))
                    lp["origin_z"] = -math.ceil(clearance * 1000.0) / 1000.0   # rounded DOWN: at or below the floor
                    lp["z_voxels"] = min(16, int(lp.get("z_voxels", 16)) + int(math.ceil((origin + clearance) / res)))
            changed.append(f"{cm}.{layer}")

    cm_params = (nav2_data.get("collision_monitor") or {}).get("ros__parameters")
    if isinstance(cm_params, dict) and "tof" not in (cm_params.get("observation_sources") or []):
        sources = list(cm_params.get("observation_sources") or [])
        others = [s for s in sources if s != "tof"]
        for p in cm_params.get("polygons") or []:
            b = cm_params.get(p)
            if isinstance(b, dict) and b.get("sources_names") is None and others:
                b["sources_names"] = list(others)
        cm_params["observation_sources"] = sources + ["tof"]
        cm_params["tof"] = {"type": "pointcloud", "topic": tof_matrix.POINTS_TOPIC,
                            "min_height": lo, "max_height": hi, "enabled": True}
        reach = footprint_reach(nav2_data)

        def box(x, y):
            return f"[[{x:.2f}, {y:.2f}], [{x:.2f}, {-y:.2f}], [0.00, {-y:.2f}], [0.00, {y:.2f}]]"

        behind = (f"[[{-reach - 0.35:.2f}, 0.01], [{-reach - 0.35:.2f}, -0.01], "
                  f"[{-reach - 0.37:.2f}, -0.01], [{-reach - 0.37:.2f}, 0.01]]")
        half = round(0.7 * reach, 2)
        polys = list(cm_params.get("polygons") or [])
        for name, action, ahead, extra in (("TofSlow", "slowdown", reach + 0.23, {"slowdown_ratio": 0.3}),
                                           ("TofStop", "stop", reach + 0.08, {})):
            cm_params[name] = dict({
                "type": "velocity_polygon", "action_type": action, "sources_names": ["tof"],
                "min_points": 3, "holonomic": False, "velocity_polygons": ["ahead", "other"],
                "ahead": {"points": box(ahead, half), "linear_min": 0.02, "linear_max": 10.0,
                          "theta_min": -10.0, "theta_max": 10.0},
                "other": {"points": behind, "linear_min": -10.0, "linear_max": 0.02,
                          "theta_min": -10.0, "theta_max": 10.0},
                "visualize": False, "enabled": True}, **extra)
            polys.append(name)
        cm_params["polygons"] = polys
        # A robot whose /scan IS the ToF (no LiDAR, no depth camera) would hear the same
        # sensor twice, and its `scan` copy feeds the footprint polygon -- the freeze above.
        # The ToF's own zones are its voice in the monitor: drop `scan`, and a polygon left
        # watching nothing with it.
        import depth_camera
        try:
            tof_is_scan = depth_camera.scan_source(controller) == "tof"
        except ValueError:
            tof_is_scan = False
        if tof_is_scan and "scan" in cm_params["observation_sources"]:
            cm_params["observation_sources"] = [s for s in cm_params["observation_sources"] if s != "scan"]
            cm_params.pop("scan", None)
            kept = []
            for p in cm_params["polygons"]:
                b = cm_params.get(p)
                names = b.get("sources_names") if isinstance(b, dict) else None
                if names is not None and "scan" in names:
                    names = [s for s in names if s != "scan"]
                    if not names:
                        cm_params.pop(p, None)
                        continue
                    b["sources_names"] = names
                kept.append(p)
            cm_params["polygons"] = kept
        changed.append("collision_monitor")
    if changed:
        print(f"[nav2] 8x8 ToF ({tof['connection']}): an obstacle source in {', '.join(changed)}, "
              f"points {tof['floor_clearance']:.2f}-{tof['max_height']:.2f} m above the floor")
    return changed


def add_camera_obstacle_source(nav2_data, params) -> list:
    """A depth camera beside a LiDAR is a second obstacle source for the costmaps.

    On a robot with both -- the Sim MCU with both of its simulated sensors on --
    SLAM maps on the LiDAR's /scan and the camera's scan arrives on camera/scan
    (depth_camera.camera_role "obstacles"). Every costmap layer that observes
    `scan` gets a `camera` source beside it: a copy of the scan source pointed
    at the camera's topic, starting where the camera can see (its near limit,
    depth_camera.scan_range_min: 0.45 m, 0.6 m for an Astra Pro) so the gap in front of it does not clear what the LiDAR marked.
    Returns the layers it changed. The topic is written absolute here and the
    namespace pass below prefixes it like every other topic.
    """
    import depth_camera
    try:
        role = depth_camera.camera_role((params or {}).get("base_controller") or {})
    except ValueError:
        return []
    if role != "obstacles":
        return []
    changed = []
    for cm in ("local_costmap", "global_costmap"):
        block = nav2_data.get(cm) or {}
        rp = (block.get(cm) or {}).get("ros__parameters") or block.get("ros__parameters") or {}
        for layer in rp.get("plugins") or []:
            lp = rp.get(layer)
            if not isinstance(lp, dict):
                continue
            raw = lp.get("observation_sources") or ""
            sources = list(raw) if isinstance(raw, (list, tuple)) else str(raw).split()
            if "scan" not in sources or "camera" in sources or not isinstance(lp.get("scan"), dict):
                continue
            cam = dict(lp["scan"])
            cam["topic"] = "/" + depth_camera.CAMERA_SCAN_TOPIC
            near = depth_camera.scan_range_min((params or {}).get("base_controller") or {})
            cam["raytrace_min_range"] = max(float(cam.get("raytrace_min_range", 0.0)), near)
            cam["obstacle_min_range"] = max(float(cam.get("obstacle_min_range", 0.0)), near)
            lp["camera"] = cam
            lp["observation_sources"] = (sources + ["camera"]) if isinstance(raw, (list, tuple)) \
                else " ".join(sources + ["camera"])
            changed.append(f"{cm}.{layer}")
    if changed:
        print(f"[nav2] depth camera beside the LiDAR: added as an obstacle source to {', '.join(changed)}")
    return changed


def resolve_relative_bt_xml(nav2_data, config_file) -> list:
    """A behaviour tree named by a relative path is the one beside the robot's config.

    bt_navigator reads default_nav_to_pose_bt_xml / default_nav_through_poses_bt_xml as file paths, and a
    robot that ships its own tree (one that backs up instead of spinning when it is boxed in) keeps it next to
    its <robot>_config.yaml -- wherever that file is installed. An absolute path, or none, is left alone; a
    relative one that does not exist there is left as written, and said, so bt_navigator's own error names it.
    Returns the keys it resolved."""
    bt = (nav2_data.get("bt_navigator") or {}).get("ros__parameters") or {}
    base = os.path.dirname(os.path.abspath(config_file))
    done = []
    for key in ("default_nav_to_pose_bt_xml", "default_nav_through_poses_bt_xml"):
        val = bt.get(key)
        if not isinstance(val, str) or not val or os.path.isabs(val):
            continue
        path = os.path.join(base, val)
        if os.path.isfile(path):
            bt[key] = path
            done.append(key)
        else:
            print(f"[nav2] bt_navigator.{key}: {val} is not beside {config_file}; left as written")
    return done


def amcl_params(params, map_file, pose, bringup_share=None):
    """AMCL's parameters for localising on a saved map.

    Upstream Nav2 is the reference: the base is the `amcl` block of the
    nav2_bringup package INSTALLED here (params/nav2_params.yaml), so each
    distro gets its own release's defaults (lyrical adds random_seed and
    introspection_mode). Only what this robot dictates is overridden: the base
    frame (this stack's tree is odom -> base_link; Nav2's default is
    base_footprint), the motion model (a mecanum base moves sideways, which the
    differential model would call noise), and the initial pose -- the origin on
    a map saved from a run that started there, unless the caller says
    otherwise; the Map Viewer's 2D pose estimate (/initialpose) corrects it.
    Last, the robot config's own `nav2.amcl` block, for anyone tuning further.
    """
    rp = {}
    try:
        share = bringup_share or FindPackageShare("nav2_bringup").find("nav2_bringup")
        with open(os.path.join(share, "params", "nav2_params.yaml")) as fh:
            rp = dict(((yaml.safe_load(fh) or {}).get("amcl") or {}).get("ros__parameters") or {})
    except Exception:  # no nav2_bringup, or no such file: AMCL's own code defaults
        rp = {}
    base_type = str((params.get("kinematics") or {}).get("base_type", "2wd")).lower()
    x, y, yaw = pose
    rp.update({
        "base_frame_id": (params.get("slam") or {}).get("base_frame", "base_link"),
        "robot_model_type": ("nav2_amcl::OmniMotionModel" if base_type == "mecanum"
                             else "nav2_amcl::DifferentialMotionModel"),
        "set_initial_pose": True,
        "initial_pose": {"x": float(x), "y": float(y), "z": 0.0, "yaw": float(yaw)},
    })
    rp.update(((params.get("nav2") or {}).get("amcl") or {}).get("ros__parameters") or {})
    return {"amcl": {"ros__parameters": rp},
            "map_server": {"ros__parameters": {"yaml_filename": map_file}}}


def mecanum_controller(nav2_data, params, bringup_share=None) -> bool:
    """A mecanum base follows the path with Nav2's MPPI and its omni model.

    The shared template's RotationShim + Regulated Pure Pursuit cannot command
    vy: a base that can strafe turns on the spot and drives forward instead.
    Upstream Nav2's own controller is MPPI (nav2_bringup nav2_params.yaml, on
    jazzy and lyrical), and it has an omni motion model. So on a mecanum base,
    and only while FollowPath is still the template's controller (a robot that
    names its own is left alone), FollowPath becomes the INSTALLED MPPI block
    with this robot's figures written over Nav2's:

      motion model   omni, in the installed release's spelling (jazzy "Omni";
                     lyrical "omni" plus the `omni.plugin` it loads by name)
      vx/vy/wz max   the template's cruise speed (desired_linear_vel) for vx_max,
                     vx_min = 0.0 (no MPPI reverse), vy_max capped at 0.08 m/s,
                     PreferForwardCritic.cost_weight = 50.0 (keep the forward-
                     facing camera pointed along the travel direction to see
                     obstacles lower than the LiDAR; Nav2 BackUp recovery still
                     handles trapped spots), and the velocity smoother's angular
                     ceiling -- the smoother clips anything above them anyway,
                     and MPPI samples around its limits, so a limit the robot
                     cannot reach wastes samples
      ax/ay/az max   the velocity smoother's accelerations
      transform_tolerance  0.3, the template's, where the release reads it
      goal checker   the template's SimpleGoalChecker becomes StoppedGoalChecker
                     (same tolerances, plus under 0.10 rad/s and 0.05 m/s)

    The goal checker, because SimpleGoalChecker ends a goal the moment the pose
    is inside its tolerance, whatever the robot is doing. Lyrical's MPPI reaches
    the goal heading still turning at 0.32-0.43 rad/s, and the base turns on for
    5-6.6 deg after Nav2's SUCCEEDED (jazzy arrives at 0.07-0.13 rad/s and settles
    within 1-2 deg); a slow robot computer adds to it, and a 1-Click home leg came
    back 11.7 deg off. With the robot required to be stopped, the coast was
    within 0.6 deg on both distros, for ~3 s more per goal (Sim MCU, 2026-10-28).
    Only MPPI: the rotation shim of the other bases turns at a fixed speed with no
    slow-down, so it would dither inside the tolerance until it happened to stop.

    Returns whether FollowPath was replaced.
    """
    base_type = str((params.get("kinematics") or {}).get("base_type", "2wd")).lower()
    cp = nav2_data.setdefault("controller_server", {}).setdefault("ros__parameters", {})
    fp = cp.get("FollowPath") or {}
    if base_type != "mecanum" or fp.get("plugin") != "nav2_rotation_shim_controller::RotationShimController":
        return False
    try:
        share = bringup_share or FindPackageShare("nav2_bringup").find("nav2_bringup")
        with open(os.path.join(share, "params", "nav2_params.yaml")) as fh:
            mppi = copy.deepcopy(((yaml.safe_load(fh) or {}).get("controller_server") or {})
                                 .get("ros__parameters", {}).get("FollowPath") or {})
    except Exception:
        mppi = {}
    if mppi.get("plugin") != "nav2_mppi_controller::MPPIController":
        return False    # no installed MPPI block to start from: keep the template's
    vs = (nav2_data.get("velocity_smoother") or {}).get("ros__parameters") or {}
    vmax = list(vs.get("max_velocity") or [0.5, 0.5, 1.9])
    amax = list(vs.get("max_accel") or [3.0, 3.0, 3.5])
    cruise = float(fp.get("desired_linear_vel", vmax[0]))
    vy_cap = min(cruise, 0.08)
    mppi.update({
        "vx_max": cruise, "vx_min": 0.0, "vy_max": vy_cap, "wz_max": float(vmax[2]),
        "ax_max": float(amax[0]), "ax_min": -float(amax[0]),
        "ay_max": float(amax[1]), "ay_min": -float(amax[1]), "az_max": float(amax[2]),
    })
    pfc = mppi.setdefault("PreferForwardCritic", {})
    if isinstance(pfc, dict):
        pfc["enabled"] = True
        pfc["cost_weight"] = 50.0
    critics = mppi.get("critics")
    if isinstance(critics, list) and "PreferForwardCritic" not in critics:
        critics.append("PreferForwardCritic")
    diff = mppi.get("motion_model", "DiffDrive")
    if diff == "diff_drive" or isinstance(mppi.get(diff), dict):
        # Lyrical: models are plugins, loaded from <FollowPath>.<name>.plugin.
        mppi.pop(diff, None)
        mppi["motion_model"] = "omni"
        mppi["omni"] = {"plugin": "mppi::OmniMotionModel"}
    else:
        mppi["motion_model"] = "Omni"
    if "transform_tolerance" in mppi:
        mppi["transform_tolerance"] = float(fp.get("transform_tolerance", mppi["transform_tolerance"]))
    cp["FollowPath"] = mppi
    gc = cp.get("general_goal_checker")
    if isinstance(gc, dict) and gc.get("plugin") == "nav2_controller::SimpleGoalChecker":
        gc["plugin"] = "nav2_controller::StoppedGoalChecker"
        gc.setdefault("rot_stopped_velocity", 0.10)
        gc.setdefault("trans_stopped_velocity", 0.05)
    return True


def localization_actions(params, map_file, pose, ns, tf_remaps, autostart, use_sim_time):
    """A map server, AMCL and their own lifecycle manager: navigating on a saved map.

    nav2_bringup's navigation_launch.py -- the only file this launcher includes
    -- starts neither a map server nor AMCL, so a `map:=` handed to it reached
    nothing: no map frame, and every goal failed. Upstream linorobot2 gets them
    from bringup_launch.py. They are started here as plain nodes with a manager
    of their own, so they do not depend on which distro's container or manager
    layout navigation_launch.py has.
    """
    loc = amcl_params(params, map_file, pose)
    f = tempfile.NamedTemporaryFile(mode="w", suffix="_localization.yaml", delete=False)
    yaml.safe_dump(cockpit_paths.namespace_params(loc, ns), f)
    f.close()
    truthy = lambda v: str(v).lower() in ("true", "1", "yes")  # noqa: E731
    nodes = [
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             namespace=ns or None, output="screen", parameters=[f.name], remappings=tf_remaps),
        Node(package="nav2_amcl", executable="amcl", name="amcl",
             namespace=ns or None, output="screen", parameters=[f.name], remappings=tf_remaps),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", namespace=ns or None, output="screen",
             parameters=[{"autostart": truthy(autostart), "use_sim_time": truthy(use_sim_time),
                          "node_names": ["map_server", "amcl"],
                          # No bond, as for the navigation and SLAM managers below. With
                          # four stacks on one host exploring the Nav2 warehouse map,
                          # map_server missed one 20 s heartbeat; the manager then shut
                          # map_server and amcl down mid-run, the map frame stopped, and
                          # all 50 goals failed "Failed to transform end pose to global
                          # frame" (2026-10-03). A heartbeat lost to load is not a dead
                          # server, and taking localization down is worse than either.
                          "bond_timeout": 0.0, "bond_heartbeat_period": 0.0}]),
    ]
    return [LogInfo(msg=f"[Linorobot2 Cockpit] Localising on the saved map {map_file} with AMCL "
                        f"(initial pose {pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})")] + nodes


def launch_setup(context, *args, **kwargs):
    config_file = resolve_params_path(context)
    use_sim_time = context.launch_configurations.get("use_sim_time", "false")
    autostart = context.launch_configurations.get("autostart", "true")
    map_file = context.launch_configurations.get("map", "")
    distro = context.launch_configurations.get("distro", os.environ.get("ROS_DISTRO", "lyrical")).strip().lower()

    params = load_yaml(config_file)
    nav2_data = copy.deepcopy(params.get("nav2", {}))
    resolve_relative_bt_xml(nav2_data, config_file)

    stamped_cmd_vel_arg = context.launch_configurations.get("stamped_cmd_vel", "").strip().lower()
    if stamped_cmd_vel_arg in ("true", "1", "yes"):
        stamped_cmd_vel = True
    elif stamped_cmd_vel_arg in ("false", "0", "no"):
        stamped_cmd_vel = False
    else:
        # Unified stamped contract: /cmd_vel is TwistStamped on every distro
        # (jazzy, lyrical, rolling), matching the firmware default. Only an
        # explicit `stamped_cmd_vel: false` in the config opts back to plain
        # Twist; `auto` (and any other distro) means stamped.
        kine_stamped = params.get("kinematics", {}).get("stamped_cmd_vel", "auto")
        if isinstance(kine_stamped, bool):
            stamped_cmd_vel = kine_stamped
        elif str(kine_stamped).strip().lower() in ("false", "0", "no"):
            stamped_cmd_vel = False
        else:
            stamped_cmd_vel = True

    # Synchronize stamped_cmd_vel across Nav2 servers
    for server_name in [
        "controller_server",
        "behavior_server",
        "velocity_smoother",
        "collision_monitor",
        "docking_server",
        "following_server",
    ]:
        srv_params = nav2_data.setdefault(server_name, {}).setdefault("ros__parameters", {})
        srv_params["enable_stamped_cmd_vel"] = stamped_cmd_vel

    # Before mecanum_controller(): MPPI's wz_max is derived from the smoother's
    # yaw ceiling there, so the cap reaches it too.
    import mapping_limits  # noqa: E402  (scripts/ is on sys.path)
    mapping_cap = mapping_limits.cap_mapping_turn_rate(nav2_data, params, map_file)
    uses_mppi = mecanum_controller(nav2_data, params)

    # Cross-distro adaptation: Lyrical/Rolling (Nav2 >= 1.5.1 / Kilted) vs Jazzy
    if distro in ("lyrical", "rolling"):
        # 1. bt_navigator uses error_code_name_prefixes instead of error_code_names
        bt_params = nav2_data.setdefault("bt_navigator", {}).setdefault("ros__parameters", {})
        if "error_code_names" in bt_params:
            del bt_params["error_code_names"]
        bt_params["error_code_name_prefixes"] = [
            "compute_path", "follow_path", "route", "assisted_teleop",
            "backup", "dock_robot", "drive_on_heading", "spin", "undock_robot", "wait"
        ]
        # 2. controller_server nests primary_controller inside FollowPath
        ctrl_params = nav2_data.setdefault("controller_server", {}).setdefault("ros__parameters", {})
        follow_path = ctrl_params.setdefault("FollowPath", {})
        if "primary_controller" in follow_path and isinstance(follow_path["primary_controller"], str):
            primary_plugin = follow_path["primary_controller"]
            # Keys Lyrical's RPP does not read, taken off FollowPath too so a
            # flat leftover cannot look like configuration.
            for dead in ("transform_tolerance", "max_robot_pose_search_dist", "stateful"):
                follow_path.pop(dead, None)
            follow_path["primary_controller"] = {
                "plugin": primary_plugin,
                # Nav2 1.5+ (Lyrical/Rolling) renamed RPP's desired_linear_vel -> max_linear_vel.
                "max_linear_vel": follow_path.pop(
                    "max_linear_vel", follow_path.pop("desired_linear_vel", 0.4)
                ),
                "lookahead_dist": follow_path.pop("lookahead_dist", 0.6),
                "min_lookahead_dist": follow_path.pop("min_lookahead_dist", 0.3),
                "max_lookahead_dist": follow_path.pop("max_lookahead_dist", 0.9),
                "lookahead_time": 1.5,
                # 0.75 here against 1.8 in every shipped config: on Lyrical the
                # robot turned to heading at under half the speed Jazzy uses,
                # on every leg, and no edit to the YAML could reach it.
                # Copied, not popped: the shim (FollowPath itself) reads the same two
                # names for its own rotation, and popping them left it on Nav2's
                # defaults -- 1.8 rad/s at 3.2 rad/s^2 against the config's 1.0 and 1.5
                # that Jazzy's flat FollowPath gives both controllers. Read off the
                # running controller_server on Lyrical, 2026-10-07: rotate-only was
                # 57-70 % of the commands of an exploration leg (45 % on Jazzy), and
                # "Failed to make progress" fired up to 143 times a leg (Jazzy: 0-5).
                "rotate_to_heading_angular_vel": follow_path.get(
                    "rotate_to_heading_angular_vel", 1.8),
                # NOT transform_tolerance, max_robot_pose_search_dist or stateful:
                # Nav2 1.5.1 moved all three out of RPP (Kilted -> Lyrical,
                # "Centralize Path Handler logic in Controller Server"), and its
                # libnav2_regulated_pure_pursuit_controller.so declares none of
                # them. Writing them here set nothing. The path handler now owns
                # max_robot_pose_search_dist (defaults kept), the goal checker
                # owns stateful (general_goal_checker sets it), and transforms
                # on the control path use the local costmap's transform_tolerance
                # (0.5 in every shipped config) -- looser than the 0.3 Jazzy's
                # RPP reads, not tighter. This comment used to credit a 0.1 -> 0.3
                # change here with the Lyrical Wi-Fi pass rate; the value never
                # reached the controller, so that cannot have been the cause.
                "use_velocity_scaled_lookahead_dist": False,
                "min_approach_linear_velocity": 0.05,
                "approach_velocity_scaling_dist": 0.6,
                "use_collision_detection": True,
                "max_allowed_time_to_collision_up_to_carrot": 1.0,
                "use_regulated_linear_velocity_scaling": True,
                "use_cost_regulated_linear_velocity_scaling": True,
                "regulated_linear_scaling_min_radius": 0.9,
                "regulated_linear_scaling_min_speed": 0.25,
                # The end-of-path projection (config comment at FollowPath): carried,
                # never hardcoded, or Lyrical's RPP would chase the goal itself again.
                "use_fixed_curvature_lookahead": follow_path.pop(
                    "use_fixed_curvature_lookahead", False),
                "curvature_lookahead_dist": follow_path.pop("curvature_lookahead_dist", 0.6),
                "interpolate_curvature_after_goal": follow_path.pop(
                    "interpolate_curvature_after_goal", False),
                # NOT RPP's own in-place turn: the shim in front of it already turns to
                # the path (angular_dist_threshold) and, below, to the goal's heading.
                # With both turning, near a goal they aimed at different points: the shim
                # at the goal itself (the replanned stub is shorter than its
                # forward_sampling_distance), RPP at the curvature point projected past
                # the goal along the stub's last segment (interpolate_curvature_after_goal,
                # below). A stub ending in a hook put the two ~110 deg apart; each turned
                # in place toward its own, handing over at 45 / 22.5 deg, and neither ever
                # drove: 0.33 rad/s back and forth 0.165 m from a 0.15 m tolerance until
                # the leg timed out (Astra skid_steer exploration, 2026-11-01, every cycle
                # read off controller_server's debug log). Without it RPP always drives
                # its arc, at least min_approach_linear_velocity, and the goal closes.
                "use_rotate_to_heading": False,
                "allow_reversing": False,
                "rotate_to_heading_min_angle": 0.785,
                "max_angular_accel": follow_path.get("max_angular_accel", 3.2),
            }
            # The shim turns to the goal's heading itself once the robot is within
            # the goal checker's xy tolerance. Lyrical's shim decides whether the goal
            # changed by comparing the whole PoseStamped, and the controller server
            # restamps the goal every cycle (FeasiblePathHandler::getTransformedGoal),
            # so rotate_to_heading_once never holds: every cycle the shim re-aims at a
            # point on the plan. At the goal that point is a few centimetres off to the
            # side, and the shim and RPP's rotate-to-goal-heading took turns: the
            # robot swung through a full circle, "Failed to make progress" fired, and
            # a replan that pruned to nothing aborted the goal ("Resulting plan has 0
            # poses in it"), the robot left 50-90 deg off. Measured 2026-10-11 on the
            # 2wd Sim MCU: one leg home in four stalled 20-25 s; with this, none did
            # (0 progress failures, every leg home 33-34 s, as Jazzy).
            follow_path["rotate_to_goal_heading"] = True
            # Jazzy's RPP rejects a one-pose plan by itself whenever
            # interpolate_curvature_after_goal is on (its reject_unit_path follows that
            # flag). Lyrical moved the check to the controller server's path handler,
            # default off, and nav2_util::getLookAheadPoint then projects past the goal
            # from the pose BEFORE the only one. Reject it there instead: the BT replans.
            if follow_path["primary_controller"].get("interpolate_curvature_after_goal"):
                ph = ctrl_params.setdefault("PathHandler", {})
                ph.setdefault("plugin", "nav2_controller::FeasiblePathHandler")
                ph.setdefault("reject_unit_path", True)
        # 3. bt_navigator has to discover the action servers it calls, and on a
        #    loaded box it loses that race at the 1 s default: it gave up on
        #    compute_path_to_pose while planner_server was alive and logging
        #    costmap work, and the navigation group aborted with "Error loading
        #    BT" -- naming the tree, not the discovery. linorobot2's console
        #    branch measured the same race at 10 s (67db8a3). This is a ceiling,
        #    not a delay: the wait returns as soon as the server appears.
        bt_params.setdefault("wait_for_service_timeout", 30000)
        # NOT allow_navigator_preemption. Tried 2026-09-26 for frontier
        # exploration, whose replanned goals Nav2 1.5.1 refused; with it on,
        # each was refused after a 500 ms "Timed out waiting for current
        # navigator to stop" instead. Left at upstream's default; explore_lite
        # no longer sends a goal over a running one (prepare_docker_vendor.sh).
        # 4. In a single-threaded composed container, servers share one thread;
        # heavy costmap or route computations cause bond heartbeats to starve.
        # Process-level lifecycle bonds within the same composed process are
        # redundant and harmful; setting bond_timeout to 0.0 disables bond
        # timers completely in nav2_lifecycle_manager.
        nav2_data.setdefault("lifecycle_manager_navigation", {})["ros__parameters"] = {"bond_timeout": 0.0, "bond_heartbeat_period": 0.0}
        nav2_data.setdefault("lifecycle_manager_slam", {})["ros__parameters"] = {"bond_timeout": 0.0, "bond_heartbeat_period": 0.0}
    else:
        # Jazzy standards
        # On Jazzy the flat FollowPath shares keys between RotationShimController
        # and RPP. Reference configs ship rotate_to_goal_heading: false, and with
        # interpolate_curvature_after_goal: true RPP projects past the goal instead
        # of rotating to the goal yaw once xy is reached, stalling SimpleGoalChecker
        # (yaw_goal_tolerance 4 deg) on return-home legs (TS100 4WD Jazzy, 2026-12-21).
        # Let RotationShimController own both in-place turns (to path and to goal
        # heading) and disable RPP's own use_rotate_to_heading, matching Lyrical/Rolling.
        ctrl_params = nav2_data.setdefault("controller_server", {}).setdefault("ros__parameters", {})
        follow_path = ctrl_params.setdefault("FollowPath", {})
        if "primary_controller" in follow_path and isinstance(follow_path["primary_controller"], str):
            follow_path["use_rotate_to_heading"] = False
            follow_path["rotate_to_goal_heading"] = True
        nav2_data.setdefault("lifecycle_manager_navigation", {})["ros__parameters"] = {"bond_timeout": 0.0, "bond_heartbeat_period": 0.0}
        nav2_data.setdefault("lifecycle_manager_slam", {})["ros__parameters"] = {"bond_timeout": 0.0, "bond_heartbeat_period": 0.0}

    # collision_monitor is the one Nav2 node with no usable code default: it
    # reads `observation_sources` during on_configure and errors out if the key
    # was never set. nav2_bringup hands OUR params file to every node it starts,
    # so a node the robot config does not describe gets nothing -- and because
    # lifecycle_manager brings the set up as a unit, that single node failing
    # aborts the whole stack ("Failed to bring up all requested nodes") after
    # planner, controller, behavior and smoother had all configured cleanly.
    #
    # Merge per key rather than testing for the node: the stamped_cmd_vel loop
    # above has already created collision_monitor.ros__parameters, so a
    # `"collision_monitor" not in nav2_data` guard can never fire, and assigning
    # the block wholesale would drop enable_stamped_cmd_vel. Keying off
    # observation_sources tests the thing that actually has to be there.
    #
    # base_frame_id follows the robot config (Nav2 ships base_footprint, but
    # this stack's tree is map -> odom -> base_link per REP-105 and a frame that
    # is not in the description would fail every transform lookup).
    cm_params = nav2_data.setdefault("collision_monitor", {}).setdefault("ros__parameters", {})
    sonar_fitted = has_real_sonar(params)
    if "observation_sources" not in cm_params:
        base_frame = params.get("slam", {}).get("base_frame", "base_link")
        for key, value in {
            "base_frame_id": base_frame,
            "odom_frame_id": "odom",
            "cmd_vel_in_topic": "cmd_vel_smoothed",
            "cmd_vel_out_topic": "cmd_vel",
            "state_topic": "collision_monitor_state",
            "transform_tolerance": 0.2,
            "source_timeout": 1.0,
            "base_shift_correction": True,
            "stop_pub_timeout": 2.0,
            "polygons": ["FootprintApproach"],
            "FootprintApproach": {
                "type": "polygon",
                "action_type": "approach",
                "footprint_topic": "/local_costmap/published_footprint",
                "time_before_collision": 1.2,
                "simulation_time_step": 0.1,
                "min_points": 6,
                "visualize": False,
                "enabled": True,
            },
            # Two ways to hear "something is in front of me", not one -- but
            # only on a robot that has the second one. The LiDAR was the only
            # obstacle input this stack had, so nothing could contradict it
            # when it was wrong; a wired HC-SR04 does, at the range and the
            # height a spinning LiDAR is worst at. On a board with no sonar
            # pins the same entry is not a missing opinion, it is a parking
            # brake -- see has_real_sonar().
            "observation_sources": ["scan", "sonar"] if sonar_fitted else ["scan"],
            "scan": {
                "type": "scan",
                "topic": "scan",
                "min_height": 0.15,
                "max_height": 2.0,
                "enabled": True,
            },
            # The firmware stamps Range with envPrefixed("sonar_link"), and
            # gen_robot_description.py publishes that frame whether or not a
            # sonar is fitted -- a source whose frame is not in the tree is
            # dropped without a word.
            "sonar": {
                "type": "range",
                "topic": "sonar",
                # One point per degree across the beam; field_of_view is 30
                # degrees, so 31 points, well under the monitor's ceiling.
                "obstacles_angle": 0.0175,
                "enabled": True,
            },
        }.items():
            cm_params.setdefault(key, value)

    # And the same rule over a config that declares the source itself. This is
    # not tidiness: on 2026-09-23 a sonar source reached every bench board --
    # the bench variants inherit the reference's whole Nav2 block and replace
    # only base_controller, so the source travelled while the pins did not --
    # and the monitor held all three drivetrains mid-route. The drive suite ran
    # 8/8 on the same board seconds later, which is what a braked robot looks
    # like from outside: the base is fine, something above it is saying stop.
    #
    # A config may not ask for a sensor the robot does not have, so the pins
    # win and the launcher says so out loud rather than leaving a stopped robot
    # to be diagnosed from a costmap.
    if not sonar_fitted and "sonar" in (cm_params.get("observation_sources") or []):
        drop_cm_source(cm_params, "sonar")
        print(
            "[nav2] collision_monitor: dropping the `sonar` source -- this robot "
            "reports no sonar pins (base_controller.pins.sonar), so the topic "
            "would never publish and the monitor would stop the robot."
        )

    if sonar_forward_zones(cm_params, footprint_reach(nav2_data)):
        print("[nav2] collision_monitor: the sonar slows and stops forward motion only (SonarSlow, SonarStop); "
              "the footprint polygons keep " + ", ".join(
                  s for s in cm_params["observation_sources"] if s != "sonar"))

    add_camera_obstacle_source(nav2_data, params)
    add_tof_obstacle_source(nav2_data, params)

    # docking_server is the second node of that same class, and it surfaced only
    # once bt_navigator stopped aborting the stack first: it reads `dock_plugins`
    # during on_configure and fails with "Charging dock plugins not given!" when
    # the robot config -- which describes no dock -- leaves the key unset. Same
    # merge discipline as above: per key, keyed off the parameter that actually
    # has to be there, because the stamped_cmd_vel loop already created
    # docking_server.ros__parameters.
    #
    # A dock *instance* is deliberately not supplied. Nav2's own defaults leave
    # `docks` commented out, and inventing a home dock at the map origin would
    # make `dock_robot` drive at a fiction. This block exists to let the node
    # configure, so the lifecycle set comes up; a robot with real docking
    # hardware declares its docks in its own config and these defaults yield.
    dock_params = nav2_data.setdefault("docking_server", {}).setdefault("ros__parameters", {})
    if "dock_plugins" not in dock_params:
        base_frame = params.get("slam", {}).get("base_frame", "base_link")
        for key, value in {
            "controller_frequency": 50.0,
            "initial_perception_timeout": 5.0,
            "wait_charge_timeout": 5.0,
            "dock_approach_timeout": 30.0,
            "undock_linear_tolerance": 0.05,
            "undock_angular_tolerance": 0.1,
            "max_retries": 3,
            "base_frame": base_frame,
            "fixed_frame": "odom",
            "dock_backwards": False,
            "dock_prestaging_tolerance": 0.5,
            "dock_plugins": ["simple_charging_dock"],
            "simple_charging_dock": {
                "plugin": "opennav_docking::SimpleChargingDock",
                "docking_threshold": 0.05,
                "staging_x_offset": -0.7,
                "use_external_detection_pose": True,
                "use_battery_status": False,
                "use_stall_detection": False,
                "external_detection_timeout": 1.0,
                "external_detection_translation_x": -0.18,
                "external_detection_translation_y": 0.0,
                "external_detection_rotation_roll": -1.57,
                "external_detection_rotation_pitch": -1.57,
                "external_detection_rotation_yaw": 0.0,
                "filter_coef": 0.1,
            },
            "controller": {
                "k_phi": 3.0,
                "k_delta": 2.0,
                "v_linear_min": 0.15,
                "v_linear_max": 0.15,
                "use_collision_detection": True,
                "costmap_topic": "local_costmap/costmap_raw",
                "footprint_topic": "local_costmap/published_footprint",
                "transform_tolerance": 0.1,
                "projection_time": 5.0,
                "simulation_step": 0.1,
                "dock_collision_threshold": 0.3,
            },
        }.items():
            dock_params.setdefault(key, value)

    # Multi-robot: run the whole nav2 stack under /<prefix> and prefix its frames
    # and the /scan,/odom,/map topics it names, so it plans for THIS robot in its
    # own namespace. Unset -> "" -> nav2_data and the launch are untouched. Full
    # two-robot validation is still open; this makes a single prefixed robot's
    # nav2 self-consistent.
    ns = cockpit_paths.robot_namespace(params)
    if ns:
        _prefix_nav2_namespace(nav2_data, ns)

    # Fully-qualified section names, the job nav2's own RewrittenYaml(root_key)
    # would do if this launch handed navigation_launch.py a namespace. A COPY is
    # dumped: nav2_data is read again below for the lifecycle manager's params,
    # and those lookups use the bare names.
    nav2_temp = tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False)
    yaml.dump(cockpit_paths.namespace_params(nav2_data, ns), nav2_temp)
    nav2_temp.flush()
    nav2_params_path = nav2_temp.name

    nav2_bringup_pkg = FindPackageShare("nav2_bringup").find("nav2_bringup")
    nav2_launch_path = os.path.join(nav2_bringup_pkg, "launch", "navigation_launch.py")

    try:
        with open(nav2_launch_path) as f:
            _nav_launch_src = f.read()
    except OSError:
        _nav_launch_src = ""

    # nav2 1.5.1 took the lifecycle manager OUT of navigation_launch.py: that
    # file now starts the servers and nothing else, and bringup_launch.py owns
    # the single manager that drives slam/localization, the zones and navigation
    # together. Jazzy's navigation_launch.py still carries its own. That one
    # difference decides all three things below, so it is asked once, of the file
    # that will actually run, rather than guessed from a distro name.
    needs_own_manager = bool(_nav_launch_src) and "lifecycle_manager" not in _nav_launch_src

    launch_args = {
        "use_sim_time": use_sim_time,
        "autostart": autostart,
        "params_file": nav2_params_path,
    }
    if _nav_launch_src:
        # Compose the stack into one container process, on every distro.
        #
        # Participants are per PROCESS in rmw_fastrtps (__rmw_create_node reuses
        # context->impl->common), so an uncomposed nav2 is ~20 participants all
        # discovering each other at once. linorobot2's console branch measured
        # bt_navigator's client node timing out after 30 s on whichever server it
        # asked for first -- follow_path, is_path_valid and compute_path_to_pose
        # on three different runs -- and composed bringup passing 2 runs of 2
        # where uncomposed passed 1 of 2 (e991673). Composition needs the service
        # QoS profile one_click_pipeline.py exports, because load_node is itself a
        # service and drops the same way.
        #
        # It was lyrical-only until 2026-09-26, on the grounds that
        # navigation_launch.py defaults use_composition to False. But that file
        # is not how Nav2 is brought up: nav2_bringup's bringup_launch.py
        # defaults it to True on jazzy and lyrical alike, and upstream Nav2 is
        # this project's reference. Jazzy's lost change_state replies (an RP2040
        # leg, 2026-09-26) are the same too-many-participants traffic.
        launch_args["use_composition"] = "True"
    # Costmap filter zones are a kilted+ feature, and IncludeLaunchDescription
    # raises on an argument the included description never declared -- so passing
    # these to jazzy's navigation_launch.py would not be harmlessly ignored, it
    # would kill the nav2 launch outright. Ask the launch file that is actually
    # installed rather than keying off a distro name, so this keeps working on
    # whatever follows lyrical (console 675db40).
    #
    # They go off where they exist: nav2_bringup defaults both to True while the
    # mask paths default to '', which starts map_servers with no mask file. In
    # bringup_launch.py those publish empty maps on /map next to slam_toolbox and
    # the global costmap latches one of them ("Can't update static costmap layer,
    # no map received" forever, with nav2 fully active). This launcher includes
    # navigation_launch.py, where they are only YAML value rewrites, but the
    # default is wrong for this robot either way and we do not configure zones.
    supports_zones = ("'use_keepout_zones'" in _nav_launch_src
                      and "'use_speed_zones'" in _nav_launch_src)
    if supports_zones:
        launch_args["use_keepout_zones"] = "False"
        launch_args["use_speed_zones"] = "False"
    # The map is NOT handed to navigation_launch.py, which declares no such
    # argument on either distro and starts nothing that would read it; the
    # localization nodes below serve it.

    # navigation_launch.py COMPOSES but does not CONTAIN: with use_composition
    # it only issues LoadComposableNodes(target_container='nav2_container') and
    # leaves creating that container to bringup_launch.py, which is what
    # linorobot2's console branch includes. Include navigation_launch.py alone
    # with composition on and the load requests go to a container that does not
    # exist -- silently. The measured result is a nav2.log holding nothing but
    # the launch banner, no node output at all, and lifecycle_manager never
    # reporting either way because lifecycle_manager_navigation is itself one of
    # the composable nodes that never loaded. So start the container here, the
    # way bringup_launch.py does.
    # Under a namespace, TF must stay on the GLOBAL /tf with frame names prefixed
    # (the ROS 2 multi-robot convention, and what bringup does via frame_prefix);
    # the default single-robot layout keeps the historical /tf->tf remap. So the
    # remap is dropped when namespaced, leaving /tf and /tf_static global.
    tf_remaps = [] if ns else [("/tf", "tf"), ("/tf_static", "tf_static")]
    nav2_container = None if not _nav_launch_src else Node(
        name="nav2_container",
        namespace=ns or None,
        package="rclcpp_components",
        executable="component_container",
        parameters=[nav2_params_path, {"autostart": autostart}],
        arguments=["--isolated", "--executor-type", "single-threaded"],
        remappings=tf_remaps,
        output="screen",
    )

    # nav2 1.5.1 took the lifecycle manager OUT of navigation_launch.py: that file
    # now starts the eleven servers and nothing else, and bringup_launch.py owns
    # the single `lifecycle_manager_nav2` that drives slam/localization, the zones
    # and navigation together. Including navigation_launch.py alone therefore
    # leaves every server loaded and stuck in state 1 (unconfigured) with nobody
    # to transition it -- measured exactly that: 11 "Loaded node" lines, not one
    # configure, and lifecycle_manager reporting neither success nor failure
    # because there was no lifecycle_manager. On jazzy the file still carries its
    # own manager, so ours would be a second one fighting it for the same nodes.
    #
    # Detect, do not guess by distro: start a manager only where the installed
    # launch file has none, and take the node list from that same file so the set
    # cannot drift from what it actually started (lyrical added route_server,
    # docking_server and following_server).
    manager_actions = []
    if needs_own_manager:
        managed = _managed_node_names(_nav_launch_src)
        if not managed:
            manager_actions = [LogInfo(msg=(
                "[Linorobot2 Cockpit] WARNING: navigation_launch.py has no lifecycle "
                "manager and its managed-node list could not be read, so no manager "
                "was started -- the Nav2 servers will load and stay unconfigured."))]
        if managed:
            mgr_params = dict(nav2_data.get("lifecycle_manager_navigation", {}).get("ros__parameters", {}))
            # The manager drives nodes by name; under a namespace the servers are
            # /<ns>/<server>, so the managed names carry the prefix too.
            managed_names = [f"/{ns}/{n.lstrip('/')}" for n in managed] if ns else managed
            mgr_params.update({
                "autostart": autostart.lower() in ("true", "1", "yes"),
                "node_names": managed_names,
                "use_sim_time": use_sim_time.lower() in ("true", "1", "yes"),
            })
            manager_actions = [LoadComposableNodes(
                target_container=f"/{ns}/nav2_container" if ns else "/nav2_container",
                composable_node_descriptions=[ComposableNode(
                    package="nav2_lifecycle_manager",
                    plugin="nav2_lifecycle_manager::LifecycleManager",
                    name="lifecycle_manager_navigation",
                    parameters=[mgr_params],
                )],
            )]

    controller = "MPPI (omni)" if uses_mppi else \
        str(((nav2_data.get("controller_server") or {}).get("ros__parameters", {})
             .get("FollowPath") or {}).get("plugin", "?")).split("::")[-1]
    actions = [
        SetParameter("bond_timeout", 0.0),
        SetParameter("bond_heartbeat_period", 0.0),
        *([LogInfo(msg=f"[Linorobot2 Cockpit] Mapping from a narrow scan: yaw rate capped at {mapping_cap} rad/s")]
          if mapping_cap else []),
        LogInfo(msg=f"[Linorobot2 Cockpit] Launching Nav2 Navigation Stack (distro='{distro}', "
                    f"FollowPath={controller}, composed)"),
    ]
    if nav2_container is not None:
        # The container already carries namespace=ns; it is not wrapped again.
        actions.append(nav2_container)
    nav2_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch_path),
        launch_arguments=launch_args.items(),
    )
    # Namespace the servers navigation_launch.py starts, so they are
    # /<ns>/<server> for the manager to drive. The manager (LoadComposableNodes)
    # names the container by its absolute path, so it stays outside the group.
    actions.append(GroupAction([PushRosNamespace(ns), nav2_include]) if ns else nav2_include)
    if map_file:
        pose = tuple(float(context.launch_configurations.get(k, "0.0") or 0.0)
                     for k in ("initial_x", "initial_y", "initial_yaw"))
        actions += localization_actions(params, map_file, pose, ns, tf_remaps, autostart, use_sim_time)
    return actions + manager_actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=DEFAULT_PARAMS,
            description="Path to the robot's config YAML (single source of truth)",
        ),
        DeclareLaunchArgument(
            "distro",
            default_value=os.environ.get("ROS_DISTRO", "lyrical"),
            description="ROS 2 distribution (jazzy, lyrical, rolling)",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation (Gazebo) clock if true",
        ),
        DeclareLaunchArgument(
            "autostart",
            default_value="true",
            description="Automatically startup the nav2 stack",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="",
            description="Full path to map yaml file to load",
        ),
        DeclareLaunchArgument("initial_x", default_value="0.0",
                              description="With map:=, AMCL's initial x in the map frame (m)"),
        DeclareLaunchArgument("initial_y", default_value="0.0",
                              description="With map:=, AMCL's initial y in the map frame (m)"),
        DeclareLaunchArgument("initial_yaw", default_value="0.0",
                              description="With map:=, AMCL's initial heading in the map frame (rad)"),
        DeclareLaunchArgument(
            "stamped_cmd_vel",
            default_value="",
            description="Explicitly enable or disable stamped cmd_vel across Nav2 (empty to inherit from the robot config)",
        ),
        OpaqueFunction(function=launch_setup),
    ])
