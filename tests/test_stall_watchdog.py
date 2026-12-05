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

    def test_pick_escape_vector_prefers_forward_then_strafe_then_back(self):
        # 360 rays, 1 deg each, starting at -pi
        n = 360
        angle_min = -math.pi
        angle_inc = 2 * math.pi / n
        # All directions clear; Right is widest (1.50 m) but Forward (0.60 m) wins tier 0
        ranges = [0.60] * n
        for i in range(n):
            deg = -180.0 + i
            if 60 <= deg <= 120:       # Left blocked at 0.30 m
                ranges[i] = 0.30
            elif -130 <= deg <= -50:   # Right wide open at 1.50 m
                ranges[i] = 1.50
            elif deg >= 140 or deg <= -140:  # Back wide open at 2.00 m
                ranges[i] = 2.00
        choice = sw.pick_escape_vector(ranges, angle_min, angle_inc, holonomic=True)
        self.assertIsNotNone(choice)
        self.assertEqual(choice[3], "F")

        # Block Front -> prefers Right strafe (tier 1) over Back (tier 2, even though 2.00 m)
        for i in range(n):
            deg = -180.0 + i
            if -40 <= deg <= 40:
                ranges[i] = 0.30
        choice = sw.pick_escape_vector(ranges, angle_min, angle_inc, holonomic=True)
        self.assertIsNotNone(choice)
        ux, uy, clr, label, _, _ = choice
        self.assertEqual(label, "R")
        self.assertAlmostEqual(ux, 0.0)
        self.assertAlmostEqual(uy, -1.0)
        self.assertAlmostEqual(clr, 1.50, places=2)

        # Block Right too -> falls back to Back (tier 2)
        for i in range(n):
            deg = -180.0 + i
            if -130 <= deg <= -50:
                ranges[i] = 0.30
        choice = sw.pick_escape_vector(ranges, angle_min, angle_inc, holonomic=True)
        self.assertIsNotNone(choice)
        self.assertEqual(choice[3], "B")

        # Vision scan detects a low obstacle behind at 0.30 m -> refuses Back
        vision = [9.9] * n
        for i in range(n):
            deg = -180.0 + i
            if deg >= 140 or deg <= -140:
                vision[i] = 0.30
        self.assertIsNone(sw.pick_escape_vector(
            ranges, angle_min, angle_inc, holonomic=True,
            vision_ranges=vision, vision_angle_min=angle_min, vision_angle_inc=angle_inc,
        ))

    def test_pick_escape_vector_boxed_in_returns_none(self):
        n = 360
        ranges = [0.25] * n
        self.assertIsNone(sw.pick_escape_vector(ranges, -math.pi, 2 * math.pi / n, min_clearance=0.42))


if __name__ == "__main__":
    unittest.main()
