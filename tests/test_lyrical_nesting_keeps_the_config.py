"""The Lyrical nesting must carry the config's values -- and only keys Lyrical reads.

Lyrical (Nav2 1.5.1) nests the primary controller under
FollowPath.primary_controller, where Jazzy reads a flat FollowPath block. The
launcher rewrites one into the other, and every key it moves is taken from the
config (.pop, or .get for a key the shim reads too) so the robot's own tuning survives.

A key BOTH read -- the shim (FollowPath itself) and RPP -- must stay on FollowPath as
well: popping rotate_to_heading_angular_vel and max_angular_accel left Lyrical's shim
turning at Nav2's 1.8 rad/s and 3.2 rad/s^2 against the config's 1.0 and 1.5
(controller_server's own parameters, 2026-10-07), and lyrical exploration failed on it.

It also used to carry transform_tolerance, max_robot_pose_search_dist and
stateful into that block, with a comment crediting transform_tolerance for the
Lyrical Wi-Fi pass rate. Nav2 1.5.1 moved all three out of RPP (Kilted ->
Lyrical, "Centralize Path Handler logic in Controller Server"): the image's
libnav2_regulated_pure_pursuit_controller.so declares none of them, where
Jazzy's declares all three. Writing them set nothing. A key that reads as
configuration and is not is worse than a missing one.
"""
import ast
import glob
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAUNCHER = os.path.join(ROOT, "launchers", "nav2.launch.py")


def _src():
    with open(LAUNCHER, encoding="utf-8") as fh:
        return fh.read()


# Declared by Jazzy's RPP, not by Lyrical's (strings of the installed .so, 2026-09-26).
NOT_READ_BY_LYRICAL_RPP = {"transform_tolerance", "max_robot_pose_search_dist", "stateful"}


def test_the_nesting_writes_no_key_lyrical_does_not_read():
    nested = _nested_block()
    keys = {k.value for k in nested.keys if isinstance(k, ast.Constant) and isinstance(k.value, str)}
    dead = sorted(keys & NOT_READ_BY_LYRICAL_RPP)
    assert not dead, f"the Lyrical primary_controller block sets {dead}, which Nav2 1.5.1's RPP never reads"
    assert "desired_linear_vel" not in keys, (
        "the Lyrical primary_controller block should emit max_linear_vel, not deprecated desired_linear_vel"
    )


def _nested_block():
    tree = ast.parse(_src())
    for node in ast.walk(tree):
        if (isinstance(node, ast.Assign) and isinstance(node.value, ast.Dict)
                and any(isinstance(k, ast.Constant) and k.value == "plugin"
                        for k in node.value.keys if k is not None)):
            keys = [k.value for k in node.value.keys
                    if isinstance(k, ast.Constant) and isinstance(k.value, str)]
            if "lookahead_dist" in keys and "max_linear_vel" in keys:
                return node.value
    raise AssertionError("the Lyrical primary_controller block is gone")


def test_no_key_in_the_nesting_silently_drops_a_configured_value():
    """Any key the flat block can carry must be popped, not invented.

    The trap is specific: a hardcoded value here does not override the config,
    it makes the config unreachable -- the flat key is left behind in a block
    the nested controller never reads.
    """
    nested = _nested_block()

    configured = set()
    for f in glob.glob(os.path.join(ROOT, "config", "reference", "*_config.yaml")):
        with open(f, encoding="utf-8") as fh:
            d = yaml.safe_load(fh)
        fp = ((d.get("nav2") or {}).get("controller_server", {})
              .get("ros__parameters", {}).get("FollowPath") or {})
        configured |= {k for k, v in fp.items() if not isinstance(v, dict)}

    popped = set()
    for k, v in zip(nested.keys, nested.values):
        if not (isinstance(k, ast.Constant) and isinstance(k.value, str)):
            continue
        if (isinstance(v, ast.Call) and isinstance(v.func, ast.Attribute)
                and v.func.attr in ("pop", "get")):
            popped.add(k.value)

    nested_keys = {k.value for k in nested.keys
                   if isinstance(k, ast.Constant) and isinstance(k.value, str)}
    # a key the configs actually set, that the nesting also sets, must be popped
    must_carry = (configured & nested_keys) - {"plugin", "primary_controller"}
    missing = sorted(must_carry - popped)
    assert not missing, (
        f"the Lyrical nesting hardcodes {missing}, which the reference configs set -- "
        f"the flat value is then unreachable rather than overridden")


# What Lyrical's RotationShimController declares (strings of the image's .so, 2026-10-07).
SHIM_READS = {"angular_disengage_threshold", "angular_dist_threshold", "closed_loop",
              "forward_sampling_distance", "max_angular_accel", "max_cost_threshold",
              "rotate_to_goal_heading", "rotate_to_heading_angular_vel",
              "rotate_to_heading_once", "simulate_ahead_time", "use_path_orientations"}


def test_the_nesting_leaves_the_shim_its_own_keys():
    nested = _nested_block()
    popped = sorted(
        k.value for k, v in zip(nested.keys, nested.values)
        if isinstance(k, ast.Constant) and isinstance(v, ast.Call)
        and isinstance(v.func, ast.Attribute) and v.func.attr == "pop" and k.value in SHIM_READS)
    assert not popped, f"the Lyrical nesting takes {popped} off FollowPath, where the shim reads them"


def test_lyricals_shim_turns_to_the_goal_heading_itself():
    """Lyrical's shim compares the whole goal PoseStamped, which the controller server
    restamps every cycle, so rotate_to_heading_once never holds and the shim re-aims at
    the plan every cycle. At the goal that fought RPP's own turn to the goal heading: a
    full circle, "Failed to make progress", and an aborted leg home (2026-10-11). The
    shim's rotate_to_goal_heading takes the turn before the path check runs."""
    src = open(os.path.join(ROOT, "launchers", "nav2.launch.py")).read()
    lyr = src[src.index('if distro in ("lyrical", "rolling"):'):]
    lyr = lyr[:lyr.index("# 3. bt_navigator")]
    assert 'follow_path["rotate_to_goal_heading"] = True' in lyr
    # set after the nesting, so no later step can put the config's false back
    assert lyr.index('follow_path["primary_controller"] = {') < lyr.index(
        'follow_path["rotate_to_goal_heading"] = True')
    assert "rotate_to_goal_heading" in SHIM_READS


def test_lyricals_rpp_leaves_the_in_place_turns_to_the_shim():
    """Behind Lyrical's shim RPP must not turn in place itself. Near a goal the shim aims
    at the goal point and RPP's rotate-to-path at the curvature point projected past it;
    a replanned stub ending in a hook put those ~110 deg apart and the two took turns
    rotating toward their own, never driving, until the leg timed out (2026-11-01). The
    shim keeps both turns: to the path, and to the goal heading."""
    nested = _nested_block()
    vals = {k.value: v for k, v in zip(nested.keys, nested.values)
            if isinstance(k, ast.Constant) and isinstance(k.value, str)}
    assert "use_rotate_to_heading" in vals, "the Lyrical primary_controller block must say it"
    v = vals["use_rotate_to_heading"]
    assert isinstance(v, ast.Constant) and v.value is False, ast.dump(v)
    assert 'follow_path["rotate_to_goal_heading"] = True' in _src()


def test_jazzys_shim_also_turns_to_goal_heading_and_disables_rpp_rotate():
    """On Jazzy (flat FollowPath), RotationShimController must also own the final
    in-place turn to goal heading (rotate_to_goal_heading=True) with RPP's own
    use_rotate_to_heading=False so return-home legs satisfy SimpleGoalChecker
    without stalling (TS100 4WD Jazzy, 2026-12-21)."""
    src = _src()
    jazzy = src[src.index("# Jazzy standards"):src.index("# collision_monitor")]
    assert 'follow_path["rotate_to_goal_heading"] = True' in jazzy
    assert 'follow_path["use_rotate_to_heading"] = False' in jazzy
