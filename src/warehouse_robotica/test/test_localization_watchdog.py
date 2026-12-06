"""Unit tests for the stale map->odom detector (no ROS)."""

import math
import unittest

from warehouse_robotica.localization_watchdog import AmclFreezeDetector, compose

TOL = 1.0  # AMCL transform_tolerance


def feed(detector, start, seconds, rate=10.0, amcl="ok", frozen_stamp=None):
    """Scans at ``rate`` Hz.  amcl: "ok" (fresh TF per scan), "silent" (no TF)
    or "old" (TF keeps arriving but with a frozen stamp)."""
    t = start
    for _ in range(int(round(seconds * rate))):
        detector.on_scan(t)
        if amcl == "ok":
            detector.on_map_to_odom(t + TOL, (0.5, -0.2, 0.1))
        elif amcl == "old":
            detector.on_map_to_odom(frozen_stamp, (0.5, -0.2, 0.1))
        t += 1.0 / rate
    return t


class ComposeTest(unittest.TestCase):
    def test_compose_rotates_then_translates(self):
        x, y, yaw = compose((1.0, 2.0, math.pi / 2), (1.0, 0.0, math.pi / 2))
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 3.0)
        self.assertAlmostEqual(yaw, math.pi)

    def test_identity(self):
        self.assertEqual(compose((0.0, 0.0, 0.0), (1.5, -2.0, 0.3)), (1.5, -2.0, 0.3))


class StaleDetectorTest(unittest.TestCase):
    def test_not_armed_before_amcl_starts(self):
        d = AmclFreezeDetector(TOL)
        feed(d, 0.0, 5.0, amcl="silent")
        self.assertFalse(d.stale(0.8))

    def test_healthy_stream_is_fresh(self):
        d = AmclFreezeDetector(TOL)
        feed(d, 0.0, 10.0)
        self.assertLess(d.age(), 0.05)
        self.assertFalse(d.stale(0.8))

    def test_detects_missing_transforms(self):
        d = AmclFreezeDetector(TOL)
        t = feed(d, 0.0, 5.0)
        t = feed(d, t, 0.5, amcl="silent")
        self.assertFalse(d.stale(0.8))
        feed(d, t, 0.5, amcl="silent")
        self.assertTrue(d.stale(0.8))
        self.assertEqual(d.stale_arrivals, 0)

    def test_detects_transforms_with_frozen_stamp(self):
        # The 17:34 run: AMCL kept publishing, Nav2 never saw a newer stamp.
        d = AmclFreezeDetector(TOL)
        t = feed(d, 0.0, 5.0)
        frozen = d.newest_tf_stamp
        feed(d, t, 2.0, amcl="old", frozen_stamp=frozen)
        self.assertTrue(d.stale(1.5))
        self.assertEqual(d.stale_arrivals, 20)

    def test_clock_catches_a_stalled_laser(self):
        # Laser and AMCL both stop (Gazebo busy spawning markers) while the
        # simulation clock and odometry keep going: Nav2's view goes stale.
        d = AmclFreezeDetector(TOL)
        t = feed(d, 0.0, 5.0)
        self.assertFalse(d.stale(0.8, now=t))
        self.assertFalse(d.stale(0.8))  # by laser stamps it never ages
        self.assertTrue(d.stale(0.8, now=t + 1.0))
        self.assertAlmostEqual(d.scan_age(t + 1.0), 1.1, places=5)

    def test_paused_simulation_is_not_stale(self):
        d = AmclFreezeDetector(TOL)
        feed(d, 0.0, 5.0)
        self.assertFalse(d.stale(0.8))  # no new scans: nothing to judge

    def test_reset_waits_for_a_new_stream(self):
        d = AmclFreezeDetector(TOL)
        t = feed(d, 0.0, 5.0)
        t = feed(d, t, 3.0, amcl="silent")
        self.assertTrue(d.stale(0.8))
        d.reset()
        self.assertFalse(d.armed)
        feed(d, t, 1.0)
        self.assertTrue(d.armed)
        self.assertFalse(d.stale(0.8))

    def test_pose_in_map_uses_last_correction(self):
        d = AmclFreezeDetector(TOL)
        self.assertIsNone(d.pose_in_map((1.0, 0.0, 0.0)))
        d.on_map_to_odom(1.0, (2.0, 1.0, math.pi / 2))
        x, y, yaw = d.pose_in_map((1.0, 0.0, 0.0))
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, 2.0)
        self.assertAlmostEqual(yaw, math.pi / 2)


if __name__ == "__main__":
    unittest.main()
