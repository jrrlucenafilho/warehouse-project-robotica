"""Stale ``map -> odom`` detection (pure Python, no ROS).

AMCL publishes ``map -> odom`` for every laser scan it processes, stamped
``scan stamp + transform_tolerance``.  Nav2 uses the transform with the newest
stamp and rejects it once it is too old.  In several runs that newest stamp
stopped advancing while AMCL itself kept running: Nav2 drove on a frozen
correction (with no error at first) and hit a wall.

The detector measures exactly what Nav2 sees, using simulation stamps only:

    age = newest laser stamp - (newest map->odom stamp - transform_tolerance)

A healthy stream stays around one scan period plus AMCL's processing time.
The age grows both when no transform arrives and when transforms arrive with
old stamps.  A paused simulation (no scans) never looks stale.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple


Pose2D = Tuple[float, float, float]  # x, y, yaw


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    """Return ``a * b`` for 2-D rigid transforms (apply ``b`` inside ``a``)."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    c, s = math.cos(ayaw), math.sin(ayaw)
    yaw = math.atan2(math.sin(ayaw + byaw), math.cos(ayaw + byaw))
    return (ax + c * bx - s * by, ay + s * bx + c * by, yaw)


class AmclFreezeDetector:
    """Tracks how far the newest map->odom stamp lags behind the laser."""

    def __init__(self, tf_tolerance: float = 1.0):
        self.tf_tolerance = float(tf_tolerance)
        self.map_to_odom: Optional[Pose2D] = None  # most recently received
        self.newest_tf_stamp: Optional[float] = None
        self.last_tf_stamp: Optional[float] = None  # stamp of the last arrival
        self.last_scan_stamp: Optional[float] = None
        self.tf_count = 0
        # Arrivals that did not advance the newest stamp (old/repeated).
        self.stale_arrivals = 0

    def on_map_to_odom(self, stamp: float, transform: Pose2D) -> None:
        stamp = float(stamp)
        self.map_to_odom = transform
        self.last_tf_stamp = stamp
        self.tf_count += 1
        if self.newest_tf_stamp is None or stamp > self.newest_tf_stamp:
            self.newest_tf_stamp = stamp
            self.stale_arrivals = 0
        else:
            self.stale_arrivals += 1

    def on_scan(self, stamp: float) -> None:
        stamp = float(stamp)
        if self.last_scan_stamp is not None and stamp < self.last_scan_stamp - 1.0:
            self.reset()  # simulation time jumped backwards (world reset)
        self.last_scan_stamp = stamp

    def reset(self) -> None:
        """Forget the newest stamp (after a restart, wait for a new stream)."""
        self.newest_tf_stamp = None
        self.stale_arrivals = 0

    @property
    def armed(self) -> bool:
        return self.newest_tf_stamp is not None and self.last_scan_stamp is not None

    def age(self, now: Optional[float] = None) -> float:
        """How old the correction Nav2 would use is, in simulation seconds.

        ``now`` is the simulation clock (/clock), the reference Nav2 itself
        uses (odometry stamps).  Without it the newest laser stamp is used,
        which misses the case where the laser itself stops or its stamps
        freeze (seen while Gazebo spawned/deleted the challenge markers).
        """
        if not self.armed:
            return 0.0
        reference = self.last_scan_stamp if now is None else float(now)
        return max(0.0, reference - (self.newest_tf_stamp - self.tf_tolerance))

    def scan_age(self, now: float) -> float:
        """Simulation seconds since the newest laser stamp (diagnostic)."""
        if self.last_scan_stamp is None:
            return 0.0
        return max(0.0, float(now) - self.last_scan_stamp)

    def stale(self, threshold: float, now: Optional[float] = None) -> bool:
        return self.armed and self.age(now) > threshold

    def pose_in_map(self, odom_pose: Pose2D) -> Optional[Pose2D]:
        """Latest AMCL correction applied to the current odometry pose."""
        if self.map_to_odom is None:
            return None
        return compose(self.map_to_odom, odom_pose)
