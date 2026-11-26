"""Unit tests for scripts/stall_watchdog.py."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import stall_watchdog as sw


class TestStallWatchdog(unittest.TestCase):
    def test_not_stalled_before_timeout(self):
        poses = [(0.0, 0.0, 0.0, 0.0), (60.0, 0.0, 0.0, 0.0)]
        self.assertFalse(sw.is_stalled(poses, 60.0, timeout_s=120.0))

    def test_stalled_after_two_minutes(self):
        poses = [(float(t), 1.0, -2.0, 0.5) for t in range(0, 125, 5)]
        self.assertTrue(sw.is_stalled(poses, 125.0, timeout_s=120.0))

    def test_not_stalled_when_moved_6cm(self):
        poses = [(float(t), 1.0, -2.0, 0.5) for t in range(0, 120, 5)]
        poses.append((122.0, 1.06, -2.0, 0.5))
        self.assertFalse(sw.is_stalled(poses, 125.0, timeout_s=120.0))

    def test_not_stalled_when_rotated_20deg(self):
        poses = [(float(t), 1.0, -2.0, 0.0) for t in range(0, 120, 5)]
        poses.append((122.0, 1.0, -2.0, math.radians(20.0)))
        self.assertFalse(sw.is_stalled(poses, 125.0, timeout_s=120.0))

    def test_pick_escape_vector_chooses_open_right(self):
        # 360 rays, 1 deg each, starting at -pi
        n = 360
        angle_min = -math.pi
        angle_inc = 2 * math.pi / n
        ranges = [0.60] * n
        for i in range(n):
            deg = -180.0 + i
            if 60 <= deg <= 120:       # Left blocked at 0.30 m
                ranges[i] = 0.30
            elif -130 <= deg <= -50:   # Right wide open at 1.50 m (covers the whole R cone)
                ranges[i] = 1.50
        choice = sw.pick_escape_vector(ranges, angle_min, angle_inc, holonomic=True)
        self.assertIsNotNone(choice)
        ux, uy, clr, label, _, _ = choice
        self.assertEqual(label, "R")
        self.assertAlmostEqual(ux, 0.0)
        self.assertAlmostEqual(uy, -1.0)
        self.assertAlmostEqual(clr, 1.50, places=2)

    def test_pick_escape_vector_boxed_in_returns_none(self):
        n = 360
        ranges = [0.25] * n
        self.assertIsNone(sw.pick_escape_vector(ranges, -math.pi, 2 * math.pi / n, min_clearance=0.42))


if __name__ == "__main__":
    unittest.main()
