#!/usr/bin/env python3
"""No-movement stall watchdog with guarded LiDAR + 360-deg vision escape recovery.

Watches the robot's pose (/odom) and triggers an automatic recovery whenever the
robot moves less than --min-move (default 5 cm) and turns less than --min-yaw-deg
(default 15 deg) for --timeout seconds (default 120 s = 2 min).

Recovery sequence:
  1. Pause explore_lite (/explore/resume = False).
  2. Temporarily deactivate /collision_monitor (lifecycle) so it does not
     zero out the escape command while the robot is close to a wall/object.
  3. Inspect 360-deg /scan AND /camera/obstacle_scan_360 clearances (taking the
     minimum of both!) and pick the clearest escape direction (F/B/L/R for
     holonomic bases, F/B for diff-drive). This prevents backing onto low
     vision-detected obstacles like chair foot bars that LiDAR shoots over.
  4. Drive --escape-dist (default 0.22 m) at --escape-speed (default 0.18 m/s)
     with live IMU tilt guard (--max-tilt-deg) and fused LiDAR+vision guard.
  5. Stop cleanly (zero /cmd_vel), clear /local_costmap, reactivate
     /collision_monitor, and resume explore_lite (/explore/resume = True).
"""
import argparse
import math
import sys
import time


def is_stalled(poses, now: float, timeout_s: float,
               min_move_m: float = 0.05, min_yaw_deg: float = 15.0) -> bool:
    """Return True if poses span timeout_s and stay within min_move_m & min_yaw_deg."""
    if timeout_s <= 0 or not poses or now - poses[0][0] < timeout_s:
        return False
    recent = [p for p in poses if p[0] >= now - timeout_s]
    if not recent:
        return False
    _, x0, y0, a0 = recent[0]
    for _, x, y, a in recent:
        turn_deg = abs(math.degrees(math.atan2(math.sin(a - a0), math.cos(a - a0))))
        if math.hypot(x - x0, y - y0) >= min_move_m or turn_deg >= min_yaw_deg:
            return False
    return True


def sector_min_range(ranges, angle_min: float, angle_inc: float,
                     deg_lo: float, deg_hi: float,
                     min_valid: float = 0.08) -> float:
    """Minimum finite scan range in [deg_lo, deg_hi] (degrees in [-180, 180])."""
    best = float("inf")
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < min_valid:
            continue
        ang = ((math.degrees(angle_min + i * angle_inc) + 180.0) % 360.0) - 180.0
        ok = (deg_lo <= ang <= deg_hi) if deg_lo <= deg_hi else (ang >= deg_lo or ang <= deg_hi)
        if ok and r < best:
            best = r
    return best if math.isfinite(best) else 9.9


def rank_escape_vectors(ranges, angle_min: float, angle_inc: float,
                        holonomic: bool = True,
                        min_clearance: float = 0.42,
                        vision_ranges=None,
                        vision_angle_min: float = 0.0,
                        vision_angle_inc: float = 0.0):
    """Return all cardinal escape directions with >= min_clearance (m).

    Prefers forward (F, where the camera looks), then lateral strafe (L/R),
    and only falls back to backwards (B) when F, L, and R are all blocked.
    Within the same priority tier, larger clearance wins.

    Each entry is (ux, uy, clearance_m, label, cone_deg_lo, cone_deg_hi).
    """
    candidates = [
        ("F",  1.0,  0.0,  -35.0,   35.0, 0),
        ("B", -1.0,  0.0,  145.0, -145.0, 2),
    ]
    if holonomic:
        candidates.extend([
            ("L", 0.0,  1.0,   55.0,  125.0, 1),
            ("R", 0.0, -1.0, -125.0,  -55.0, 1),
        ])
    scored = []
    for label, ux, uy, a0, a1, tier in candidates:
        clr = sector_min_range(ranges, angle_min, angle_inc, a0, a1)
        if vision_ranges is not None and vision_angle_inc != 0.0:
            vclr = sector_min_range(vision_ranges, vision_angle_min, vision_angle_inc, a0, a1)
            clr = min(clr, vclr)
        if clr >= min_clearance:
            scored.append((tier, -clr, clr, ux, uy, label, a0, a1))
    scored.sort(key=lambda item: (item[0], item[1]))
    return [(ux, uy, clr, label, a0, a1) for _, _, clr, ux, uy, label, a0, a1 in scored]


def pick_escape_vector(ranges, angle_min: float, angle_inc: float,
                       holonomic: bool = True,
                       min_clearance: float = 0.42,
                       vision_ranges=None,
                       vision_angle_min: float = 0.0,
                       vision_angle_inc: float = 0.0):
    """Choose the clearest cardinal escape direction with >= min_clearance (m).

    When vision_ranges is provided (e.g. /camera/obstacle_scan_360), each
    sector's clearance is min(lidar_clr, vision_clr) so low obstacles behind
    or beside the robot are respected.

    Returns (ux, uy, clearance_m, label, cone_deg_lo, cone_deg_hi) or None.
    """
    ranked = rank_escape_vectors(
        ranges, angle_min, angle_inc,
        holonomic=holonomic,
        min_clearance=min_clearance,
        vision_ranges=vision_ranges,
        vision_angle_min=vision_angle_min,
        vision_angle_inc=vision_angle_inc,
    )
    return ranked[0] if ranked else None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--timeout", type=float, default=120.0,
                    help="seconds of no movement before triggering recovery (default: 120)")
    ap.add_argument("--min-move", type=float, default=0.05,
                    help="minimum translation (m) to count as movement (default: 0.05)")
    ap.add_argument("--min-yaw-deg", type=float, default=15.0,
                    help="minimum rotation (deg) to count as movement (default: 15)")
    ap.add_argument("--escape-dist", type=float, default=0.22,
                    help="distance (m) to move during escape pulse (default: 0.22)")
    ap.add_argument("--escape-speed", type=float, default=0.18,
                    help="escape linear speed (m/s, default: 0.18)")
    ap.add_argument("--min-clearance", type=float, default=0.42,
                    help="minimum fused clearance (m) required in escape cone (default: 0.42)")
    ap.add_argument("--stop-clearance", type=float, default=0.32,
                    help="abort escape if clearance drops below this (m, default: 0.32)")
    ap.add_argument("--max-tilt-deg", type=float, default=4.5,
                    help="IMU roll/pitch abort threshold during escape (deg, default: 4.5)")
    ap.add_argument("--vision-scan-topic", default="/camera/obstacle_scan_360",
                    help="360-deg vision obstacle LaserScan topic (default: /camera/obstacle_scan_360)")
    ap.add_argument("--no-holonomic", action="store_true",
                    help="diff-drive mode (F/B escape only, no lateral strafe)")
    ap.add_argument("--max-recoveries", type=int, default=8,
                    help="max consecutive recoveries before pausing explore and exiting 7")
    ap.add_argument("--trigger-now", action="store_true",
                    help="run one escape recovery immediately on startup, then keep watching")
    args = ap.parse_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav2_msgs.srv import ClearEntireCostmap
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Bool

    rclpy.init()
    node = Node("stall_watchdog")
    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 10)
    resume_pub = node.create_publisher(Bool, "/explore/resume", 10)
    cm_cli = node.create_client(ChangeState, "/collision_monitor/change_state")
    clear_cli = node.create_client(ClearEntireCostmap,
                                   "/local_costmap/clear_entirely_local_costmap")

    state = {"odom": None, "scan": None, "vscan": None, "vscan_t": 0.0, "tilt": 0.0}

    def on_odom(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        state["odom"] = (p.x, p.y, yaw)

    def on_imu(m):
        q = m.orientation
        r = abs(math.degrees(math.atan2(2.0 * (q.w * q.x + q.y * q.z),
                                        1.0 - 2.0 * (q.x * q.x + q.y * q.y))))
        p = abs(math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))))
        state["tilt"] = max(r, p)

    def on_vscan(m):
        state["vscan"] = m
        state["vscan_t"] = time.time()

    node.create_subscription(Odometry, "/odom", on_odom, 10)
    node.create_subscription(LaserScan, "/scan",
                             lambda m: state.__setitem__("scan", m),
                             qos_profile_sensor_data)
    if args.vision_scan_topic:
        node.create_subscription(LaserScan, args.vision_scan_topic,
                                 on_vscan, qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu/data", on_imu, qos_profile_sensor_data)

    def fresh_vscan():
        if state["vscan"] is not None and (time.time() - state["vscan_t"] < 2.0):
            return state["vscan"]
        return None

    def stop_robot():
        if not rclpy.ok():
            return
        z = Twist()
        for _ in range(8):
            if not rclpy.ok():
                break
            cmd_pub.publish(z)
            rclpy.spin_once(node, timeout_sec=0.04)

    def set_collision_monitor(transition_id: int) -> bool:
        if not cm_cli.wait_for_service(timeout_sec=2.0):
            return False
        req = ChangeState.Request()
        req.transition = Transition(id=transition_id)
        fut = cm_cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=3.0)
        return bool(fut.done() and fut.result() and fut.result().success)

    def clear_local_costmap():
        if not clear_cli.wait_for_service(timeout_sec=1.5):
            return
        fut = clear_cli.call_async(ClearEntireCostmap.Request())
        rclpy.spin_until_future_complete(node, fut, timeout_sec=2.5)

    def do_escape(count: int) -> bool:
        print(f"⚠️ WATCHDOG: recovery #{count} triggered at odom={state['odom']}", flush=True)
        resume_pub.publish(Bool(data=False))
        rclpy.spin_once(node, timeout_sec=0.2)

        deactivated = set_collision_monitor(Transition.TRANSITION_DEACTIVATE)
        print(f"  watchdog: collision_monitor deactivate={deactivated}", flush=True)
        moved = 0.0
        try:
            t_ref = time.time()
            while (state["scan"] is None or state["odom"] is None) and time.time() - t_ref < 2.0:
                rclpy.spin_once(node, timeout_sec=0.05)
            s = state["scan"]
            if s is None or state["odom"] is None:
                print("  watchdog: missing /scan or /odom, skipping escape", flush=True)
                return False
            vs = fresh_vscan()
            ranked = rank_escape_vectors(
                s.ranges, s.angle_min, s.angle_increment,
                holonomic=not args.no_holonomic,
                min_clearance=args.min_clearance,
                vision_ranges=vs.ranges if vs is not None else None,
                vision_angle_min=vs.angle_min if vs is not None else 0.0,
                vision_angle_inc=vs.angle_increment if vs is not None else 0.0,
            )
            if not ranked:
                print("  watchdog: boxed in on all sides (< min_clearance), cannot escape", flush=True)
                return False
            for ux, uy, clr, label, a0, a1 in ranked:
                print(f"  watchdog: escaping {label} (clearance={clr:.2f}m, vision={'on' if vs else 'off'}, "
                      f"dist={args.escape_dist:.2f}m)", flush=True)
                x0, y0, _ = state["odom"]
                tw = Twist()
                tw.linear.x = ux * args.escape_speed
                tw.linear.y = uy * args.escape_speed
                t1 = time.time()
                max_dur = max(2.5, args.escape_dist / max(args.escape_speed, 0.05) + 1.0)
                vis_hits = 0
                seg_moved = 0.0
                while time.time() - t1 < max_dur:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    seg_moved = math.hypot(state["odom"][0] - x0, state["odom"][1] - y0)
                    if seg_moved >= args.escape_dist:
                        break
                    if state["tilt"] > args.max_tilt_deg:
                        print(f"  watchdog: IMU tilt guard ({state['tilt']:.2f} deg), stopping",
                              flush=True)
                        break
                    l_clr = sector_min_range(state["scan"].ranges,
                                             state["scan"].angle_min,
                                             state["scan"].angle_increment, a0, a1)
                    vs_live = fresh_vscan()
                    v_clr = (sector_min_range(vs_live.ranges, vs_live.angle_min,
                                              vs_live.angle_increment, a0, a1)
                             if vs_live is not None else 9.9)
                    if l_clr < args.stop_clearance:
                        print(f"  watchdog: obstacle guard (lidar={l_clr:.2f}m, vision={v_clr:.2f}m), stopping",
                              flush=True)
                        break
                    if v_clr < args.stop_clearance:
                        vis_hits += 1
                        if vis_hits >= 2:
                            print(f"  watchdog: obstacle guard (lidar={l_clr:.2f}m, vision={v_clr:.2f}m), stopping",
                                  flush=True)
                            break
                    else:
                        vis_hits = 0
                    cmd_pub.publish(tw)
                stop_robot()
                moved = max(moved, seg_moved)
                print(f"  watchdog: escaped {seg_moved:.2f} m via {label} (tilt={state['tilt']:.2f} deg)", flush=True)
                if seg_moved >= 0.08:
                    break
            clear_local_costmap()
        finally:
            stop_robot()
            if deactivated:
                act = set_collision_monitor(Transition.TRANSITION_ACTIVATE)
                print(f"  watchdog: collision_monitor reactivate={act}", flush=True)
            if rclpy.ok():
                resume_pub.publish(Bool(data=True))
                rclpy.spin_once(node, timeout_sec=0.1)
        return moved >= 0.05

    print(f"✅ WATCHDOG: watching /odom (timeout={args.timeout:.0f}s, "
          f"min_move={args.min_move:.2f}m, min_yaw={args.min_yaw_deg:.0f}deg, "
          f"holonomic={not args.no_holonomic}, vision={args.vision_scan_topic})", flush=True)

    poses = []
    recoveries = 0
    if args.trigger_now:
        t_wait = time.time()
        while (state["odom"] is None or state["scan"] is None) and time.time() - t_wait < 5.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        recoveries += 1
        do_escape(recoveries)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.time()
            if state["odom"] is not None:
                x, y, yaw = state["odom"]
                poses.append((now, x, y, yaw))
                poses = [p for p in poses if now - p[0] <= args.timeout + 5.0]
            if is_stalled(poses, now, args.timeout, args.min_move, args.min_yaw_deg):
                recoveries += 1
                if recoveries > args.max_recoveries:
                    print(f"❌ WATCHDOG: exceeded max recoveries ({args.max_recoveries}), pausing explore",
                          flush=True)
                    resume_pub.publish(Bool(data=False))
                    stop_robot()
                    return 7
                do_escape(recoveries)
                poses.clear()
    except KeyboardInterrupt:
        pass
    finally:
        stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
