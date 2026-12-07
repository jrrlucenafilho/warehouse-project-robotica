"""Unit tests for LiDAR moving-obstacle tracking and escape planning (no ROS)."""

import math
import unittest

import numpy as np

from warehouse_robotica.obstacle_avoidance import (
    Cluster,
    FreeSpaceMap,
    free_segment_ends,
    ObstacleTracker,
    closest_approach,
    obstacle_radius,
    plan_escape,
    scan_points,
    sector_clearance,
    segment_clusters,
    transform_points,
    wrap_angle,
)


def free_everywhere(_rel_angle):
    return float("inf")


class GeometryTest(unittest.TestCase):
    def test_wrap_angle(self):
        self.assertAlmostEqual(wrap_angle(3 * math.pi / 2), -math.pi / 2)
        self.assertAlmostEqual(wrap_angle(-3 * math.pi / 2), math.pi / 2)

    def test_scan_points_skip_invalid_returns(self):
        pts = scan_points([1.0, float("inf"), 0.05, 2.0], 0.0, math.pi / 2, 0.12, 12.0)
        # Beams at 0 and 270 degrees survive; inf and below range_min are dropped.
        np.testing.assert_allclose(pts, [[1.0, 0.0], [0.0, -2.0]], atol=1e-9)

    def test_transform_points(self):
        out = transform_points(np.array([[1.0, 0.0]]), 2.0, 3.0, math.pi / 2)
        np.testing.assert_allclose(out, [[2.0, 4.0]], atol=1e-9)

    def test_sector_clearance(self):
        ranges = [5.0, 0.8, 5.0, 5.0]  # beams at 0, 90, 180, 270 degrees
        self.assertAlmostEqual(
            sector_clearance(ranges, 0.0, math.pi / 2, 0.12, math.pi / 2), 0.8
        )
        self.assertAlmostEqual(sector_clearance(ranges, 0.0, math.pi / 2, 0.12, 0.0), 5.0)

    def test_closest_approach(self):
        t, d = closest_approach(4.0, 0.5, -1.0, 0.0, horizon=10.0)
        self.assertAlmostEqual(t, 4.0)
        self.assertAlmostEqual(d, 0.5)
        t, d = closest_approach(4.0, 0.5, 1.0, 0.0, horizon=10.0)  # moving away
        self.assertEqual(t, 0.0)

    def test_obstacle_radius_is_bounded(self):
        self.assertEqual(obstacle_radius(0.1, 0.35), 0.35)
        self.assertEqual(obstacle_radius(3.0, 0.35), 0.65)


class ClusterTest(unittest.TestCase):
    def test_split_on_gaps_and_drop_small_groups(self):
        pts = np.array(
            [[1.0, 0.0], [1.0, 0.1], [1.0, 0.2],      # object A
             [3.0, 0.0],                             # lone noise point
             [0.0, 2.0], [0.1, 2.0], [0.2, 2.0], [0.3, 2.0]]  # object B
        )
        clusters = segment_clusters(pts, gap=0.3, min_points=3)
        self.assertEqual(len(clusters), 2)
        self.assertAlmostEqual(clusters[0].x, 1.0)
        self.assertAlmostEqual(clusters[1].y, 2.0)

    def test_wraparound_is_merged(self):
        pts = np.array([[1.0, 0.05], [1.0, 0.1], [0.0, 3.0], [0.0, 3.1], [0.0, 3.2],
                        [1.0, -0.1], [1.0, -0.05]])
        clusters = segment_clusters(pts, gap=0.3, min_points=3)
        self.assertEqual(sorted(c.count for c in clusters), [3, 4])


def cast_scan(robot_x, robot_y, wall_x, circle=None, beams=720, max_range=12.0):
    """Ranges from a robot facing +x: a wall x = wall_x and an optional circle."""
    angles = -math.pi + (2 * math.pi / beams) * np.arange(beams)
    ranges = np.full(beams, np.inf)
    for i, a in enumerate(angles):
        dx, dy = math.cos(a), math.sin(a)
        if dx > 1e-6:
            t = (wall_x - robot_x) / dx
            if abs(robot_y + t * dy) <= 4.0:
                ranges[i] = t
        if circle is not None:
            cx, cy, rad = circle
            fx, fy = robot_x - cx, robot_y - cy
            b = fx * dx + fy * dy
            disc = b * b - (fx * fx + fy * fy - rad * rad)
            if disc >= 0.0:
                t = -b - math.sqrt(disc)
                if 0.0 < t < ranges[i]:
                    ranges[i] = t
    ranges[ranges > max_range] = np.inf
    return ranges, -math.pi, 2 * math.pi / beams


def dynamic_hits(grid, stamp, robot_x, robot_y, scan):
    ranges, amin, inc = scan
    hits = transform_points(scan_points(ranges, amin, inc, 0.12, 5.0), robot_x, robot_y, 0.0)
    ends = transform_points(free_segment_ends(ranges, amin, inc, 0.12, 5.0), robot_x, robot_y, 0.0)
    return hits[grid.update(stamp, (robot_x, robot_y), hits, ends)]


class FreeSpaceTest(unittest.TestCase):
    def test_static_wall_seen_from_moving_robot_is_not_dynamic(self):
        grid = FreeSpaceMap()
        flagged = 0
        for i in range(24):  # robot drives towards the wall at 0.5 m/s
            t = i / 12.0
            x = 0.5 * t
            dyn = dynamic_hits(grid, t, x, 0.0, cast_scan(x, 0.0, wall_x=3.0))
            if i >= 3:
                flagged += len(dyn)
        self.assertLessEqual(flagged, 2)

    def test_cart_entering_free_space_is_dynamic(self):
        grid = FreeSpaceMap()
        found = 0
        for i in range(24):  # cart approaches the parked robot along y = 0.6
            t = i / 12.0
            scan = cast_scan(0.0, 0.0, wall_x=4.5, circle=(3.0 - 0.38 * t, 0.6, 0.35))
            dyn = dynamic_hits(grid, t, 0.0, 0.0, scan)
            if i >= 6 and len(dyn) >= 3:
                found += 1
                self.assertTrue(np.all(np.abs(dyn[:, 1] - 0.6) < 0.5))
        self.assertGreaterEqual(found, 12)

    def test_pipeline_estimates_cart_velocity(self):
        grid, tracker = FreeSpaceMap(), ObstacleTracker()
        for i in range(30):
            t = i / 12.0
            scan = cast_scan(0.0, 0.0, wall_x=4.5, circle=(3.0 - 0.38 * t, 0.6, 0.35))
            dyn = dynamic_hits(grid, t, 0.0, 0.0, scan)
            tracker.update(t, segment_clusters(dyn, 0.30, 3))
        moving = tracker.moving(t)
        self.assertEqual(len(moving), 1)
        self.assertAlmostEqual(moving[0].vx, -0.38, delta=0.08)
        self.assertAlmostEqual(moving[0].vy, 0.0, delta=0.08)


class TrackerTest(unittest.TestCase):
    def run_track(self, vx, vy, noise=0.0, seconds=1.5, rate=12.0):
        rng = np.random.default_rng(0)
        tracker = ObstacleTracker()
        for i in range(int(seconds * rate)):
            t = i / rate
            x = 3.0 + vx * t + rng.normal(0.0, noise)
            y = -1.0 + vy * t + rng.normal(0.0, noise)
            tracker.update(t, [Cluster(x, y, 0.6, 10)])
        return tracker, t

    def test_estimates_cart_velocity(self):
        tracker, t = self.run_track(-0.38, 0.0, noise=0.02)
        moving = tracker.moving(t)
        self.assertEqual(len(moving), 1)
        self.assertAlmostEqual(moving[0].vx, -0.38, delta=0.06)
        self.assertAlmostEqual(moving[0].vy, 0.0, delta=0.06)

    def test_static_object_is_not_moving(self):
        tracker, t = self.run_track(0.0, 0.0, noise=0.02)
        self.assertEqual(tracker.moving(t), [])
        self.assertEqual(len(tracker.tracks), 1)

    def test_lost_tracks_are_dropped(self):
        tracker, t = self.run_track(0.3, 0.0)
        tracker.update(t + 5.0, [])
        self.assertEqual(tracker.tracks, [])

    def test_two_objects_keep_separate_tracks(self):
        tracker = ObstacleTracker()
        for i in range(18):
            t = i / 12.0
            tracker.update(t, [Cluster(2.0 - 0.38 * t, 0.0, 0.6, 8),
                               Cluster(-2.0, 1.0 + 0.31 * t, 0.6, 8)])
        moving = sorted(tracker.moving(t), key=lambda tr: tr.x)
        self.assertEqual(len(moving), 2)
        self.assertAlmostEqual(moving[0].vy, 0.31, delta=0.05)
        self.assertAlmostEqual(moving[1].vx, -0.38, delta=0.05)


class EscapeTest(unittest.TestCase):
    # Cart lane along y = 0.35 moving towards -x, robot parked just below it
    # (the PACK_A situation from the logs).
    SAFE = 0.35 + 0.30 + 0.15  # obstacle_radius + robot_radius + margin

    def test_steps_out_of_the_lane(self):
        plan = plan_escape(0.0, 0.0, 0.0, 2.5, 0.35, -0.38, 0.0, self.SAFE, free_everywhere)
        self.assertIsNotNone(plan)
        self.assertGreaterEqual(plan.predicted_min, self.SAFE)
        self.assertLess(plan.stay_min, self.SAFE)
        # Moves away from the lane (negative y), never across it.
        self.assertLess(math.sin(plan.heading), -0.5)

    def test_uses_reverse_instead_of_turning_around(self):
        # Robot faces +y (towards the lane): backing up needs no rotation.
        plan = plan_escape(0.0, 0.0, math.pi / 2, 2.5, 0.35, -0.38, 0.0, self.SAFE,
                           free_everywhere)
        self.assertTrue(plan.reverse)
        self.assertAlmostEqual(wrap_angle(plan.facing - math.pi / 2), 0.0, delta=0.3)

    def test_respects_blocked_directions(self):
        # A shelf right below the robot: it must not drive into it.
        def shelf_below(rel_angle):
            return 0.45 if math.sin(rel_angle) < -0.3 else float("inf")

        plan = plan_escape(0.0, 0.0, 0.0, 2.5, 0.35, -0.38, 0.0, self.SAFE, shelf_below)
        self.assertIsNotNone(plan)
        self.assertGreater(math.sin(plan.heading), -0.3)
        self.assertGreater(plan.predicted_min, plan.stay_min)

    def test_does_not_run_ahead_of_the_cart(self):
        # Reproduces the 16:24 run: robot faces the oncoming cart, whose
        # velocity estimate is too fast and tilted away from the robot.
        # Backing up along the lane only looks safe with that bad estimate.
        plan = plan_escape(0.0, 0.0, 0.0, 1.0, 0.25, -0.50, 0.15, 0.80, free_everywhere)
        self.assertIsNotNone(plan)
        self.assertGreater(math.cos(plan.heading), -0.8)  # not along -x
        self.assertLess(math.sin(plan.heading), -0.5)     # away from the lane

    def test_goal_breaks_the_tie_between_sides(self):
        # Cart coming head-on along y = 0: both sides are equally good.
        up = plan_escape(0.0, 0.0, 0.0, 3.0, 0.0, -0.38, 0.0, self.SAFE, free_everywhere,
                         goal=(1.0, 3.0))
        down = plan_escape(0.0, 0.0, 0.0, 3.0, 0.0, -0.38, 0.0, self.SAFE, free_everywhere,
                           goal=(1.0, -3.0))
        self.assertGreater(math.sin(up.heading), 0.5)
        self.assertLess(math.sin(down.heading), -0.5)

    def test_no_manoeuvre_when_already_safe(self):
        plan = plan_escape(0.0, 0.0, 0.0, 2.5, 2.0, -0.38, 0.0, self.SAFE, free_everywhere)
        self.assertIsNone(plan)


if __name__ == "__main__":
    unittest.main()
