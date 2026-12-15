#!/usr/bin/env python3
"""360-degree LiDAR scan-matched docking and undocking controller.

Uses coarse-to-fine 2D distance-grid search + trimmed point-to-point SVD ICP
over the full 360-degree /scan_raw ring against a saved docked reference scan.
Aligns laterally and rotationally on the grippy floor before reversing, then
runs 10 Hz closed-loop LiDAR lateral + heading tracking all the way into the
dock with an IMU roll/pitch tilt guard and a gentle spring-seating push.
"""

import argparse
import json
import math
import statistics
import sys
import time

import numpy as np


def wrap_rad(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_to_rpy(q) -> tuple[float, float, float]:
    roll = math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


class ScanMatcher2D:
    """Coarse-to-fine 2D scan matcher (distance lookup grid + trimmed SVD ICP)."""

    def __init__(self, ref_pts, res: float = 0.02, max_dist: float = 0.25):
        self.ref = np.asarray(ref_pts, dtype=np.float64)
        if self.ref.ndim != 2 or self.ref.shape[1] != 2 or len(self.ref) < 20:
            raise ValueError("ref_pts must be an (N>=20, 2) array")
        self.res = float(res)
        self.max_dist = float(max_dist)
        pad = 1.0
        self.xmin = float(self.ref[:, 0].min()) - pad
        self.xmax = float(self.ref[:, 0].max()) + pad
        self.ymin = float(self.ref[:, 1].min()) - pad
        self.ymax = float(self.ref[:, 1].max()) + pad
        self.nx = int(math.ceil((self.xmax - self.xmin) / self.res)) + 1
        self.ny = int(math.ceil((self.ymax - self.ymin) / self.res)) + 1
        self.grid = np.full((self.nx, self.ny), self.max_dist, dtype=np.float32)

        rad_cells = int(math.ceil(self.max_dist / self.res))
        offsets = []
        for dx in range(-rad_cells, rad_cells + 1):
            for dy in range(-rad_cells, rad_cells + 1):
                d = math.hypot(dx, dy) * self.res
                if d < self.max_dist:
                    offsets.append((dx, dy, d))
        ix0 = np.round((self.ref[:, 0] - self.xmin) / self.res).astype(np.int32)
        iy0 = np.round((self.ref[:, 1] - self.ymin) / self.res).astype(np.int32)
        for dx, dy, d in offsets:
            ix = ix0 + dx
            iy = iy0 + dy
            m = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
            np.minimum.at(self.grid, (ix[m], iy[m]), d)

    def _icp(self, pts: np.ndarray, x: float, y: float, th: float, max_it: int = 18):
        for it in range(max_it):
            c, s = math.cos(th), math.sin(th)
            tx = c * pts[:, 0] - s * pts[:, 1] + x
            ty = s * pts[:, 0] + c * pts[:, 1] + y
            tpts = np.column_stack((tx, ty))
            diff = tpts[:, None, :] - self.ref[None, :, :]
            d2 = np.einsum("ijk,ijk->ij", diff, diff)
            nn = np.argmin(d2, axis=1)
            min_d = np.sqrt(d2[np.arange(len(pts)), nn])
            thresh = 0.10 if it < 5 else 0.045
            inliers = min_d < thresh
            if inliers.sum() < 30:
                break
            P = tpts[inliers]
            Q = self.ref[nn[inliers]]
            p_mean = P.mean(axis=0)
            q_mean = Q.mean(axis=0)
            Pc = P - p_mean
            Qc = Q - q_mean
            H = Pc.T @ Qc
            U, _, Vt = np.linalg.svd(H)
            R = Vt.T @ U.T
            if np.linalg.det(R) < 0:
                Vt[-1, :] *= -1
                R = Vt.T @ U.T
            dth = math.atan2(R[1, 0], R[0, 0])
            dt = q_mean - R @ p_mean
            nx = R[0, 0] * x + R[0, 1] * y + dt[0]
            ny = R[1, 0] * x + R[1, 1] * y + dt[1]
            nth = wrap_rad(th + dth)
            if math.hypot(nx - x, ny - y) < 1e-4 and abs(dth) < 1e-4:
                x, y, th = float(nx), float(ny), float(nth)
                break
            x, y, th = float(nx), float(ny), float(nth)

        c, s = math.cos(th), math.sin(th)
        tx = c * pts[:, 0] - s * pts[:, 1] + x
        ty = s * pts[:, 0] + c * pts[:, 1] + y
        tpts = np.column_stack((tx, ty))
        diff = tpts[:, None, :] - self.ref[None, :, :]
        d2 = np.einsum("ijk,ijk->ij", diff, diff)
        min_d = np.sqrt(np.min(d2, axis=1))
        inlier_frac = float((min_d < 0.05).mean())
        rmse = float(np.sqrt(np.mean(min_d[min_d < 0.05] ** 2))) if (min_d < 0.05).any() else 9.99
        return (x, y, th, inlier_frac, rmse)

    def match_fast(self, cur_pts, init_x: float, init_y: float, init_th: float):
        pts = np.asarray(cur_pts, dtype=np.float64)
        if len(pts) < 30:
            return None
        return self._icp(pts, init_x, init_y, init_th, max_it=12)

    def match(
        self,
        cur_pts,
        init_x: float = 0.0,
        init_y: float = 0.0,
        init_th: float = 0.0,
        search_xy: float = 0.35,
        search_deg: float = 18.0,
    ):
        pts = np.asarray(cur_pts, dtype=np.float64)
        if len(pts) < 30:
            return None
        sub = pts[::2] if len(pts) > 200 else pts
        best_s = 1e9
        best = (init_x, init_y, init_th)
        step_xy = 0.04
        step_th = math.radians(3.0)
        xs = np.arange(init_x - search_xy, init_x + search_xy + 1e-6, step_xy)
        ys = np.arange(init_y - search_xy, init_y + search_xy + 1e-6, step_xy)
        ths = np.arange(
            init_th - math.radians(search_deg),
            init_th + math.radians(search_deg) + 1e-6,
            step_th,
        )
        for th in ths:
            c, s = math.cos(th), math.sin(th)
            rx = c * sub[:, 0] - s * sub[:, 1]
            ry = s * sub[:, 0] + c * sub[:, 1]
            for x in xs:
                ix = np.round((rx + x - self.xmin) / self.res).astype(np.int32)
                mx = (ix >= 0) & (ix < self.nx)
                for y in ys:
                    iy = np.round((ry + y - self.ymin) / self.res).astype(np.int32)
                    m = mx & (iy >= 0) & (iy < self.ny)
                    if m.sum() < 20:
                        continue
                    sc = float(self.grid[ix[m], iy[m]].sum() + (len(sub) - m.sum()) * self.max_dist) / len(sub)
                    if sc < best_s:
                        best_s = sc
                        best = (float(x), float(y), float(th))
        return self._icp(pts, best[0], best[1], best[2], max_it=20)

    def match_global(
        self,
        cur_pts,
        x_range: tuple[float, float] = (0.0, 2.0),
        y_range: tuple[float, float] = (-0.7, 0.7),
        step_xy: float = 0.12,
        step_deg: float = 10.0,
        top_k: int = 3,
    ):
        """Coarse full-360° search over a hallway box, refining top distinct candidates."""
        pts = np.asarray(cur_pts, dtype=np.float64)
        if len(pts) < 30:
            return None
        sub = pts[::3] if len(pts) > 150 else pts
        xs = np.arange(x_range[0], x_range[1] + 1e-6, step_xy)
        ys = np.arange(y_range[0], y_range[1] + 1e-6, step_xy)
        ths = np.arange(-math.pi, math.pi, math.radians(step_deg))

        candidates = []
        for th in ths:
            c, s = math.cos(th), math.sin(th)
            rx = c * sub[:, 0] - s * sub[:, 1]
            ry = s * sub[:, 0] + c * sub[:, 1]
            for x in xs:
                ix = np.round((rx + x - self.xmin) / self.res).astype(np.int32)
                mx = (ix >= 0) & (ix < self.nx)
                for y in ys:
                    iy = np.round((ry + y - self.ymin) / self.res).astype(np.int32)
                    m = mx & (iy >= 0) & (iy < self.ny)
                    if m.sum() < 20:
                        continue
                    sc = float(self.grid[ix[m], iy[m]].sum() + (len(sub) - m.sum()) * self.max_dist) / len(sub)
                    candidates.append((sc, float(x), float(y), float(th)))

        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])

        distinct = []
        for _, cx, cy, cth in candidates:
            if all(
                math.hypot(cx - dx, cy - dy) > 0.25 or abs(wrap_rad(cth - dth)) > math.radians(25.0)
                for dx, dy, dth in distinct
            ):
                distinct.append((cx, cy, cth))
                if len(distinct) >= top_k:
                    break

        best_res = None
        for cx, cy, cth in distinct:
            res = self.match(pts, cx, cy, cth, search_xy=max(0.14, step_xy * 1.3), search_deg=max(10.0, step_deg * 1.2))
            if res is None:
                continue
            if best_res is None or (res[3] > best_res[3] + 0.02) or (abs(res[3] - best_res[3]) <= 0.02 and res[4] < best_res[4]):
                best_res = res
        return best_res


def record_reference_scan(ref_path: str, scan_topic: str = "/scan_raw", duration: float = 3.0) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState, Imu, LaserScan

    rclpy.init()
    node = Node("lidar_dock_record")
    bat, imu, scans = [], [], []
    node.create_subscription(BatteryState, "/battery", lambda m: bat.append(m.voltage), qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu/data", lambda m: imu.append(m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, scan_topic, lambda m: scans.append(m), qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()

    if len(scans) < 5:
        print(f"ERROR: only {len(scans)} scans received on {scan_topic}", file=sys.stderr)
        return 1

    bins = [[] for _ in range(360)]
    for s in scans:
        for i, r in enumerate(s.ranges):
            if math.isfinite(r) and 0.05 <= r <= 10.0:
                ang = s.angle_min + i * s.angle_increment
                deg = int(round(math.degrees(ang))) % 360
                bins[deg].append(r)

    pts = []
    for deg in range(360):
        if len(bins[deg]) >= max(2, len(scans) // 3):
            r = statistics.median(bins[deg])
            rad = math.radians(deg)
            pts.append([round(r * math.cos(rad), 4), round(r * math.sin(rad), 4), deg, round(r, 4)])

    roll = pitch = yaw = 0.0
    if imu:
        r, p, y = quat_to_rpy(imu[-1].orientation)
        roll, pitch, yaw = math.degrees(r), math.degrees(p), math.degrees(y)

    ref = {
        "bat_docked": round(statistics.median(bat), 3) if bat else 0.0,
        "imu_yaw": round(yaw, 2),
        "imu_roll": round(roll, 2),
        "imu_pitch": round(pitch, 2),
        "n_scans": len(scans),
        "n_pts": len(pts),
        "pts": pts,
    }
    with open(ref_path, "w") as f:
        json.dump(ref, f)
    print(f"Saved {ref_path}: {len(pts)} median beams, bat={ref['bat_docked']:.3f}V, imu=({roll:+.2f},{pitch:+.2f},{yaw:+.2f})deg")
    return 0


def run_dock_controller(args) -> int:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import BatteryState, Imu, LaserScan

    class DockController(Node):
        def __init__(self, matcher: ScanMatcher2D, ref_imu_yaw: float, scan_topic: str):
            super().__init__("lidar_dock")
            self.matcher = matcher
            self.ref_imu_yaw = ref_imu_yaw
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.latest_scan = None
            self.scan_t = 0.0
            self.scan_seq = 0
            self.bat_hist = []
            self.roll = 0.0
            self.pitch = 0.0
            self.yaw = 0.0
            self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)
            self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)
            self.create_subscription(BatteryState, "/battery", self._on_bat, qos_profile_sensor_data)

        def _on_scan(self, msg):
            self.latest_scan = msg
            self.scan_t = time.monotonic()
            self.scan_seq += 1

        def obstacle_fault(self, vx: float, vy: float, radius: float = 0.20, margin: float = 0.12) -> str:
            """Fail-closed LiDAR corridor guard for open-loop pulses and undocking."""
            import os as _os
            if _os.path.dirname(_os.path.abspath(__file__)) not in sys.path:
                sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
            import scan_match as _sm
            age = time.monotonic() - self.scan_t if self.latest_scan is not None else float("inf")
            why = _sm.scan_health_fault(self.latest_scan, age)
            if why:
                return f"scan_fault({why})"
            v = math.hypot(vx, vy)
            if v == 0.0:
                return ""
            ux, uy = vx / v, vy / v
            pts = self.scan_to_pts(self.latest_scan)
            if not pts:
                return "scan_fault(0_pts)"
            for px, py in pts:
                along = px * ux + py * uy
                across = abs(py * ux - px * uy)
                if 0.0 < along < radius + margin and across < radius:
                    return f"obstacle({along:.2f}m)"
            return ""

        def _on_imu(self, msg):
            r, p, y = quat_to_rpy(msg.orientation)
            self.roll, self.pitch, self.yaw = math.degrees(r), math.degrees(p), math.degrees(y)

        def _on_bat(self, msg):
            self.bat_hist.append((time.time(), msg.voltage))
            if len(self.bat_hist) > 30:
                self.bat_hist.pop(0)

        def stop(self):
            t = Twist()
            for _ in range(5):
                self.pub.publish(t)
                rclpy.spin_once(self, timeout_sec=0.02)

        def spin_for(self, sec: float):
            t0 = time.time()
            while time.time() - t0 < sec:
                rclpy.spin_once(self, timeout_sec=0.02)

        def bat_now(self, window: float = 1.5) -> float:
            now = time.time()
            vs = [v for ts, v in self.bat_hist if now - ts <= window]
            if not vs and self.bat_hist:
                return self.bat_hist[-1][1]
            return statistics.median(vs) if vs else 0.0

        def scan_to_pts(self, s):
            pts = []
            for i, r in enumerate(s.ranges):
                if math.isfinite(r) and 0.06 <= r <= 10.0:
                    ang = s.angle_min + i * s.angle_increment
                    pts.append((r * math.cos(ang), r * math.sin(ang)))
            return pts

        def measure_pose(self, init_x=0.0, init_y=0.0, init_th=None, search_xy=0.35, search_deg=18.0, n_scans=3):
            if init_th is None:
                init_th = wrap_rad(math.radians(self.yaw - self.ref_imu_yaw))
            xs, ys, ths, inls, rmses = [], [], [], [], []
            last_seq = self.scan_seq
            t0 = time.time()
            while len(xs) < n_scans and time.time() - t0 < 3.0:
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.scan_seq != last_seq and self.latest_scan is not None:
                    last_seq = self.scan_seq
                    pts = self.scan_to_pts(self.latest_scan)
                    if not xs:
                        res = self.matcher.match(pts, init_x, init_y, init_th, search_xy, search_deg)
                    else:
                        res = self.matcher.match_fast(pts, init_x, init_y, init_th)
                    if res is not None:
                        x, y, th, inl, rmse = res
                        xs.append(x)
                        ys.append(y)
                        ths.append(th)
                        inls.append(inl)
                        rmses.append(rmse)
                        init_x, init_y, init_th = x, y, th
            if not xs:
                return None
            return (
                statistics.median(xs),
                statistics.median(ys),
                statistics.median(ths),
                statistics.median(inls),
                statistics.median(rmses),
            )

        def measure_pose_global(self, x_range=(0.0, 2.0), y_range=(-0.7, 0.7), n_scans=3):
            xs, ys, ths, inls, rmses = [], [], [], [], []
            last_seq = self.scan_seq
            t0 = time.time()
            init_x = init_y = init_th = 0.0
            while len(xs) < n_scans and time.time() - t0 < 8.0:
                rclpy.spin_once(self, timeout_sec=0.02)
                if self.scan_seq != last_seq and self.latest_scan is not None:
                    last_seq = self.scan_seq
                    pts = self.scan_to_pts(self.latest_scan)
                    if not xs:
                        res = self.matcher.match_global(pts, x_range=x_range, y_range=y_range)
                    else:
                        res = self.matcher.match_fast(pts, init_x, init_y, init_th)
                    if res is not None:
                        x, y, th, inl, rmse = res
                        xs.append(x)
                        ys.append(y)
                        ths.append(th)
                        inls.append(inl)
                        rmses.append(rmse)
                        init_x, init_y, init_th = x, y, th
            if not xs:
                return None
            return (
                statistics.median(xs),
                statistics.median(ys),
                statistics.median(ths),
                statistics.median(inls),
                statistics.median(rmses),
            )

        def drive_pulse(self, vx: float, vy: float, wz: float, dur: float, tilt_limit: float = 4.0) -> str:
            t0 = time.time()
            reason = "time"
            while time.time() - t0 < dur:
                rclpy.spin_once(self, timeout_sec=0.02)
                if abs(self.roll) > tilt_limit or abs(self.pitch) > tilt_limit:
                    reason = f"tilt(r={self.roll:.1f},p={self.pitch:.1f})"
                    break
                obs = self.obstacle_fault(vx, vy)
                if obs:
                    reason = obs
                    break
                tw = Twist()
                tw.linear.x = float(vx)
                tw.linear.y = float(vy)
                tw.angular.z = float(wz)
                self.pub.publish(tw)
            self.stop()
            return reason

    with open(args.ref) as f:
        ref = json.load(f)
    ref_pts = [[p[0], p[1]] for p in ref["pts"]]
    matcher = ScanMatcher2D(ref_pts)
    print(f"Loaded ref scan: {len(ref_pts)} pts, bat_docked={ref['bat_docked']}V", flush=True)

    rclpy.init()
    ctrl = DockController(matcher, ref["imu_yaw"], args.scan_topic)
    try:
        ctrl.spin_for(1.2)
        if args.mode == "redock" and args.global_search:
            p0 = ctrl.measure_pose_global((0.0, args.global_x_max), (-args.global_y_max, args.global_y_max))
        else:
            p0 = ctrl.measure_pose(0.0, 0.0, 0.0, search_xy=0.45, search_deg=25.0)
            if args.mode == "redock" and (p0 is None or p0[3] < args.min_inliers):
                inl_str = f"{p0[3]:.2f}" if p0 is not None else "none"
                print(
                    f"Local scan match low (inl={inl_str} < {args.min_inliers:.2f}); "
                    f"running global 360-deg search (x=[0,{args.global_x_max}], y=[±{args.global_y_max}])...",
                    flush=True,
                )
                p0 = ctrl.measure_pose_global((0.0, args.global_x_max), (-args.global_y_max, args.global_y_max))
        if p0 is None or p0[3] < args.min_inliers:
            inl_str = f"{p0[3]:.2f}" if p0 is not None else "none"
            print(
                f"ABORT: initial scan match inlier fraction too low (inl={inl_str} < {args.min_inliers:.2f})",
                file=sys.stderr,
            )
            return 1
        print(
            f"START pose: x={p0[0]:+.4f} y={p0[1]:+.4f} th={math.degrees(p0[2]):+.2f}deg "
            f"inl={p0[3]:.2f} rmse={p0[4]*1000:.1f}mm bat={ctrl.bat_now():.3f}V "
            f"roll={ctrl.roll:+.2f} pitch={ctrl.pitch:+.2f}",
            flush=True,
        )

        def gentle_seat(x, y, th):
            base_pitch = ctrl.pitch
            t_seat = time.time()
            last_seq = ctrl.scan_seq
            seat_reason = "time"
            while time.time() - t_seat < args.seat_timeout:
                rclpy.spin_once(ctrl, timeout_sec=0.02)
                if ctrl.pitch < min(-3.2, base_pitch - 1.8) or abs(ctrl.roll) > 3.5:
                    seat_reason = f"pitch_guard(r={ctrl.roll:+.2f},p={ctrl.pitch:+.2f})"
                    break
                if ctrl.scan_seq != last_seq and ctrl.latest_scan is not None:
                    last_seq = ctrl.scan_seq
                    res = matcher.match_fast(ctrl.scan_to_pts(ctrl.latest_scan), x, y, th)
                    if res is not None and res[3] >= 0.70:
                        x, y, th = res[0], res[1], res[2]
                        if x <= args.seat_x:
                            seat_reason = f"compressed(x={x:+.4f}m)"
                            break
                vx = -0.045
                vy = max(-0.06, min(0.06, -args.crab_ff * abs(vx) - 1.6 * y))
                wz = max(-0.25, min(0.25, -2.2 * th))
                tw = Twist()
                tw.linear.x = float(vx)
                tw.linear.y = float(vy)
                tw.angular.z = float(wz)
                ctrl.pub.publish(tw)
            ctrl.stop()
            return x, y, th, seat_reason

        if args.mode == "seat-only":
            x, y, th = p0[0], p0[1], p0[2]
            v_before = ctrl.bat_now(1.5)
            x, y, th, reason = gentle_seat(x, y, th)
            ctrl.spin_for(2.0)
            pf = ctrl.measure_pose(x, y, th, search_xy=0.10, search_deg=6.0, n_scans=5)
            v_after = ctrl.bat_now(1.5)
            print(
                f"SEATED ({reason}): x={pf[0]:+.4f}m y={pf[1]:+.4f}m th={math.degrees(pf[2]):+.2f}deg "
                f"roll={ctrl.roll:+.2f} pitch={ctrl.pitch:+.2f} bat={v_before:.3f}V->{v_after:.3f}V",
                flush=True,
            )
            return 0

        if args.mode in ("undock-redock", "offset-redock"):
            print(f"\n=== STEP 1: UNDOCK FORWARD {args.undock_dist:.2f}m ===", flush=True)
            yaw_hold = ctrl.yaw
            t0 = time.time()
            dur = args.undock_dist / 0.20
            while time.time() - t0 < dur:
                rclpy.spin_once(ctrl, timeout_sec=0.02)
                if abs(ctrl.roll) > args.tilt_limit + 0.5 or abs(ctrl.pitch) > args.tilt_limit + 0.5:
                    break
                obs = ctrl.obstacle_fault(0.20, 0.0)
                if obs:
                    print(f"UNDOCK STOPPED: {obs}", flush=True)
                    break
                yerr = wrap_rad(math.radians(ctrl.yaw - yaw_hold))
                tw = Twist()
                tw.linear.x = 0.20
                tw.angular.z = max(-0.4, min(0.4, -1.8 * yerr))
                ctrl.pub.publish(tw)
            ctrl.stop()
            ctrl.spin_for(0.8)

            if args.mode == "offset-redock":
                print(
                    f"=== ADDING OFFSET (y={args.offset_y:+.2f}m, deg={args.offset_deg:+.1f}) ===",
                    flush=True,
                )
                if abs(args.offset_y) > 0.01:
                    vy = math.copysign(0.18, args.offset_y)
                    ctrl.drive_pulse(0.0, vy, 0.0, abs(args.offset_y) / 0.18, args.tilt_limit)
                    ctrl.spin_for(0.3)
                if abs(args.offset_deg) > 1.0:
                    wz = math.copysign(0.50, args.offset_deg)
                    ctrl.drive_pulse(0.0, 0.0, wz, abs(math.radians(args.offset_deg)) / 0.50, args.tilt_limit)
                    ctrl.spin_for(0.5)

        if args.mode in ("undock-redock", "offset-redock"):
            init_x = args.undock_dist
            init_y = args.offset_y if args.mode == "offset-redock" else p0[1]
            p = ctrl.measure_pose(init_x, init_y, None, search_xy=0.55, search_deg=35.0)
        else:
            p = p0
        if p is None or p[3] < args.min_inliers:
            inl_str = f"{p[3]:.2f}" if p is not None else "none"
            print(f"ABORT: approach scan match lost (inl={inl_str} < {args.min_inliers:.2f})", file=sys.stderr)
            return 1
        v_undocked = ctrl.bat_now(1.5)
        print(
            f"APPROACH pose: x={p[0]:+.4f} y={p[1]:+.4f} th={math.degrees(p[2]):+.2f}deg "
            f"inl={p[3]:.2f} rmse={p[4]*1000:.1f}mm bat={v_undocked:.3f}V",
            flush=True,
        )

        if args.mode == "redock" and (abs(math.degrees(p[2])) > 20.0 or p[0] > 0.75 or abs(p[1]) > 0.25):
            print("\n=== STEP 1.5: HALLWAY RECOVERY TO APPROACH POINT (0.50, 0.00, 0deg) ===", flush=True)
            x, y, th, inl, rmse = p
            for _ in range(12):
                if abs(math.degrees(th)) <= 4.0:
                    break
                wz = -math.copysign(min(0.65, max(0.30, abs(th) * 1.5)), th)
                dur = min(1.0, max(0.10, abs(th) / abs(wz) * 0.85))
                ctrl.drive_pulse(0.0, 0.0, wz, dur, args.tilt_limit)
                ctrl.spin_for(0.35)
                p = ctrl.measure_pose(x, y, th, search_xy=0.25, search_deg=35.0)
                if p is None or p[3] < args.min_inliers:
                    print("ABORT: scan match lost during recovery rotation", file=sys.stderr)
                    return 1
                x, y, th, inl, rmse = p
                print(f"  rec_rot: x={x:+.3f} y={y:+.3f} th={math.degrees(th):+.1f}deg inl={inl:.2f}", flush=True)

            for _ in range(12):
                dx = x - 0.50
                if abs(dx) <= 0.08 and abs(y) <= 0.08 and abs(math.degrees(th)) <= 4.0:
                    break
                if abs(math.degrees(th)) > 4.0:
                    wz = -math.copysign(min(0.50, max(0.25, abs(th) * 1.5)), th)
                    ctrl.drive_pulse(0.0, 0.0, wz, min(0.6, max(0.08, abs(th) / abs(wz) * 0.85)), args.tilt_limit)
                elif abs(dx) > 0.08:
                    vx = -math.copysign(min(0.18, max(0.10, abs(dx) * 0.8)), dx)
                    ctrl.drive_pulse(vx, 0.0, 0.0, min(1.2, max(0.15, abs(dx) / abs(vx) * 0.80)), args.tilt_limit)
                else:
                    vy = -math.copysign(min(0.18, max(0.12, abs(y) * 1.2)), y)
                    ctrl.drive_pulse(0.0, vy, 0.0, min(0.8, max(0.12, abs(y) / abs(vy) * 0.80)), args.tilt_limit)
                ctrl.spin_for(0.35)
                p = ctrl.measure_pose(x, y, th, search_xy=0.30, search_deg=15.0)
                if p is None or p[3] < args.min_inliers:
                    print("ABORT: scan match lost during recovery approach", file=sys.stderr)
                    return 1
                x, y, th, inl, rmse = p
                print(f"  rec_move: x={x:+.3f} y={y:+.3f} th={math.degrees(th):+.1f}deg inl={inl:.2f}", flush=True)

        print("\n=== STEP 2: 360-DEG LIDAR ALIGN ON FLOOR ===", flush=True)
        for step in range(1, 13):
            x, y, th, inl, rmse = p
            th_deg = math.degrees(th)
            print(f"  align[{step}]: x={x:+.4f} y={y:+.4f} th={th_deg:+.2f}deg", flush=True)
            if abs(y) <= 0.008 and abs(th_deg) <= 1.2 and 0.30 <= x <= 0.70:
                print("  ALIGNED WITHIN ±8mm / ±1.2deg!", flush=True)
                break
            if x < 0.30:
                ctrl.drive_pulse(0.16, 0.0, 0.0, max(0.18, min(1.0, (0.38 - x) / 0.16)), args.tilt_limit)
            elif abs(th_deg) > 1.2:
                wz = -math.copysign(min(0.45, max(0.24, abs(th) * 2.0)), th)
                ctrl.drive_pulse(0.0, 0.0, wz, min(0.7, max(0.07, abs(th) / abs(wz) * 0.85)), args.tilt_limit)
            elif abs(y) > 0.008:
                vy = -math.copysign(min(0.20, max(0.14, abs(y) * 2.2)), y)
                ctrl.drive_pulse(0.0, vy, 0.0, min(0.6, max(0.07, abs(y) / abs(vy) * 0.85)), args.tilt_limit)
            ctrl.spin_for(0.35)
            p = ctrl.measure_pose(x, y, th, search_xy=0.20, search_deg=12.0)
            if p is None or p[3] < args.min_inliers:
                print("ABORT: scan match lost during floor alignment", file=sys.stderr)
                return 1

        print("\n=== STEP 3: CLOSED-LOOP 360-DEG LIDAR REVERSE TO DOCK ===", flush=True)
        x, y, th, inl, rmse = p
        stop_bat = v_undocked + 0.25 if v_undocked > 5.0 else 99.0
        last_seq = ctrl.scan_seq
        t0 = time.time()
        reason = "timeout"
        last_log = 0.0
        while time.time() - t0 < 14.0:
            rclpy.spin_once(ctrl, timeout_sec=0.02)
            if abs(ctrl.roll) > args.tilt_limit or abs(ctrl.pitch) > args.tilt_limit:
                reason = f"tilt(r={ctrl.roll:.1f},p={ctrl.pitch:.1f})"
                break
            bnow = ctrl.bat_now(0.6)
            if x < 0.04 and bnow >= stop_bat:
                reason = f"bat_jump({bnow:.3f}V >= {stop_bat:.3f}V)"
                break
            if ctrl.scan_seq != last_seq and ctrl.latest_scan is not None:
                last_seq = ctrl.scan_seq
                res = matcher.match_fast(ctrl.scan_to_pts(ctrl.latest_scan), x, y, th)
                if res is not None and res[3] >= 0.70:
                    x, y, th, inl, rmse = res
                    if time.time() - last_log > 0.5:
                        last_log = time.time()
                        print(
                            f"  track: x={x:+.4f} y={y:+.4f} th={math.degrees(th):+.2f}deg "
                            f"bat={bnow:.3f}V p={ctrl.pitch:+.1f}",
                            flush=True,
                        )
                    if x <= 0.005:
                        reason = f"lidar_target(x={x:+.4f}m, y={y:+.4f}m)"
                        break
            vx = -0.085 if x > 0.12 else -0.050
            vy = max(-0.09, min(0.09, -args.crab_ff * abs(vx) - 1.6 * y))
            wz = max(-0.35, min(0.35, -2.2 * th))
            tw = Twist()
            tw.linear.x = float(vx)
            tw.linear.y = float(vy)
            tw.angular.z = float(wz)
            ctrl.pub.publish(tw)

        ctrl.stop()
        ctrl.spin_for(0.3)

        if not reason.startswith("tilt") and args.seat_timeout > 0:
            print(f"  seating push (x={x:+.4f}m, base_pitch={ctrl.pitch:+.2f}deg)...", flush=True)
            x, y, th, seat_reason = gentle_seat(x, y, th)
            reason = f"{reason} + seat({seat_reason})"

        ctrl.spin_for(2.0)
        pf = ctrl.measure_pose(x, y, th, search_xy=0.12, search_deg=8.0, n_scans=5)
        v_final = ctrl.bat_now(1.5)
        print(
            f"\nFINAL ({reason}): x={pf[0]:+.4f}m y={pf[1]:+.4f}m th={math.degrees(pf[2]):+.2f}deg "
            f"inl={pf[3]:.2f} rmse={pf[4]*1000:.1f}mm",
            flush=True,
        )
        print(
            f"BATTERY: undocked={v_undocked:.3f}V -> final={v_final:.3f}V "
            f"(delta={v_final - v_undocked:+.3f}V) roll={ctrl.roll:+.2f} pitch={ctrl.pitch:+.2f}",
            flush=True,
        )
        return 0
    finally:
        ctrl.stop()
        ctrl.destroy_node()
        rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description="360-degree LiDAR scan-matched docking controller")
    ap.add_argument("--ref", required=True, help="Path to 360-deg docked reference scan JSON")
    ap.add_argument(
        "--mode",
        choices=["record", "redock", "undock-redock", "offset-redock", "seat-only"],
        default="redock",
    )
    ap.add_argument("--scan-topic", default="/scan_raw")
    ap.add_argument("--undock-dist", type=float, default=0.50)
    ap.add_argument("--offset-y", type=float, default=0.12)
    ap.add_argument("--offset-deg", type=float, default=15.0)
    ap.add_argument("--crab-ff", type=float, default=0.125, help="Reverse lateral crab feedforward ratio")
    ap.add_argument("--seat-x", type=float, default=-0.008, help="Target x (m) for gentle spring seating push")
    ap.add_argument("--seat-timeout", type=float, default=1.0, help="Max duration (s) for gentle seating push")
    ap.add_argument("--tilt-limit", type=float, default=4.0, help="IMU roll/pitch stop limit in degrees")
    ap.add_argument("--min-inliers", type=float, default=0.65, help="Minimum scan-match inlier fraction to proceed")
    ap.add_argument("--global-search", action="store_true", help="Force full-360-deg hallway search before docking")
    ap.add_argument("--global-x-max", type=float, default=2.0, help="Max x (m) for global hallway search")
    ap.add_argument("--global-y-max", type=float, default=0.7, help="Max |y| (m) for global hallway search")
    args = ap.parse_args()

    if args.mode == "record":
        sys.exit(record_reference_scan(args.ref, args.scan_topic))
    sys.exit(run_dock_controller(args))


if __name__ == "__main__":
    main()
