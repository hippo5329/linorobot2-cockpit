import math
import unittest
from types import SimpleNamespace

import numpy as np

from scripts.lidar_dock import ScanMatcher2D, quat_to_rpy, wrap_rad


def _synthetic_room_scan(n_angles: int = 360):
    """Ray-cast a simple asymmetric rectangular room + doorway notch."""
    pts = []
    # Walls: x in [-0.15, 3.5], y in [-1.1, 2.4] with an alcove notch on y=-1.1 for x in [0.5, 1.5]
    for deg in range(n_angles):
        rad = math.radians(deg)
        dx, dy = math.cos(rad), math.sin(rad)
        best_r = 10.0
        for wx in (-0.15, 3.5):
            if abs(dx) > 1e-6:
                t = wx / dx
                if 0.05 < t < best_r:
                    wy = t * dy
                    if -1.15 <= wy <= 2.45:
                        best_r = t
        for wy in (-1.1, 2.4):
            if abs(dy) > 1e-6:
                t = wy / dy
                if 0.05 < t < best_r:
                    wx = t * dx
                    if -0.2 <= wx <= 3.55:
                        if wy < 0 and 0.5 <= wx <= 1.5:
                            continue  # open doorway
                        best_r = t
        if best_r < 9.5:
            pts.append((best_r * dx, best_r * dy))
    return np.asarray(pts, dtype=np.float64)


class TestLidarDock(unittest.TestCase):
    def test_wrap_rad_and_quat_to_rpy(self):
        self.assertAlmostEqual(wrap_rad(math.pi * 1.5), -math.pi * 0.5, places=6)
        self.assertAlmostEqual(wrap_rad(-math.pi * 1.5), math.pi * 0.5, places=6)
        # 90 deg yaw quaternion
        yaw_rad = math.radians(30.0)
        q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw_rad / 2.0), w=math.cos(yaw_rad / 2.0))
        r, p, y = quat_to_rpy(q)
        self.assertAlmostEqual(r, 0.0, places=6)
        self.assertAlmostEqual(p, 0.0, places=6)
        self.assertAlmostEqual(y, yaw_rad, places=6)

    def test_scan_matcher_identity_and_pose_recovery(self):
        ref = _synthetic_room_scan()
        matcher = ScanMatcher2D(ref)

        # Identity
        x, y, th, inl, rmse = matcher.match(ref, 0.0, 0.0, 0.0, search_xy=0.12, search_deg=6.0)
        self.assertLess(abs(x), 0.002)
        self.assertLess(abs(y), 0.002)
        self.assertLess(abs(math.degrees(th)), 0.2)
        self.assertGreater(inl, 0.98)
        self.assertLess(rmse, 0.005)

        # Known robot displacement (true pose in dock frame): x=+0.22m, y=-0.09m, th=+11deg
        true_x, true_y, true_th = 0.22, -0.09, math.radians(11.0)
        c, s = math.cos(-true_th), math.sin(-true_th)
        # Current scan points = R(-true_th) * (ref - [true_x, true_y])
        shifted = ref - np.array([true_x, true_y])
        cur = np.column_stack((c * shifted[:, 0] - s * shifted[:, 1], s * shifted[:, 0] + c * shifted[:, 1]))
        # Add 3 mm Gaussian noise and drop 10% of points to simulate doorway/occlusion
        rng = np.random.default_rng(42)
        cur = cur + rng.normal(0.0, 0.003, size=cur.shape)
        cur = cur[rng.random(len(cur)) > 0.10]

        mx, my, mth, inl, rmse = matcher.match(cur, 0.15, 0.0, 0.0, search_xy=0.25, search_deg=18.0)
        self.assertLess(abs(mx - true_x), 0.01)
        self.assertLess(abs(my - true_y), 0.01)
        self.assertLess(abs(math.degrees(wrap_rad(mth - true_th))), 1.2)
        self.assertGreater(inl, 0.95)

        # Fast ICP tracking from nearby initial guess
        fx, fy, fth, finl, _ = matcher.match_fast(cur, mx + 0.015, my - 0.012, mth + math.radians(1.5))
        self.assertLess(abs(fx - true_x), 0.01)
        self.assertLess(abs(fy - true_y), 0.01)
        self.assertLess(abs(math.degrees(wrap_rad(fth - true_th))), 1.2)
        self.assertGreater(finl, 0.95)

    def test_global_hallway_localization_any_heading(self):
        ref = _synthetic_room_scan()
        matcher = ScanMatcher2D(ref)

        # Far-away arbitrary heading: x=+1.35m, y=-0.42m, th=+118deg (no initial guess)
        true_x, true_y, true_th = 1.35, -0.42, math.radians(118.0)
        c, s = math.cos(-true_th), math.sin(-true_th)
        shifted = ref - np.array([true_x, true_y])
        cur = np.column_stack((c * shifted[:, 0] - s * shifted[:, 1], s * shifted[:, 0] + c * shifted[:, 1]))
        rng = np.random.default_rng(7)
        cur = cur + rng.normal(0.0, 0.004, size=cur.shape)
        cur = cur[rng.random(len(cur)) > 0.12]

        gx, gy, gth, ginl, grmse = matcher.match_global(cur, x_range=(0.0, 2.0), y_range=(-0.7, 0.7))
        self.assertLess(abs(gx - true_x), 0.015)
        self.assertLess(abs(gy - true_y), 0.015)
        self.assertLess(abs(math.degrees(wrap_rad(gth - true_th))), 1.5)
        self.assertGreater(ginl, 0.90)
        self.assertLess(grmse, 0.015)


if __name__ == "__main__":
    unittest.main()
