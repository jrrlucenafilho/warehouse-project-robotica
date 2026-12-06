"""Moving-obstacle detection and escape planning from the LiDAR (no ROS).

The challenge carts are only visible through ``sensor_msgs/LaserScan``.  This
module turns scans into tracked moving objects and decides where the robot
should step to get out of their way:

1. ``scan_points`` converts a scan to points in the robot frame.
2. The caller drops points that belong to the static map (shelves, walls)
   and expresses the rest in the *odometry* frame.  Odometry is smooth, so a
   static object stays still there even when the AMCL pose is corrected; this
   is what makes the velocity estimate trustworthy.
3. ``segment_clusters`` groups neighbouring points into objects and
   ``ObstacleTracker`` follows them over time, estimating each velocity with
   a least-squares fit over the last second.
4. ``closest_approach`` predicts how close a moving object will get.
5. ``plan_escape`` simulates a set of "rotate, then drive" manoeuvres of a
   differential robot against the predicted obstacle motion and picks the
   cheapest one that keeps a safe distance, using the LiDAR free space.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, List, Optional, Sequence, Tuple

import numpy as np


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def scan_points(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    max_range: float,
) -> np.ndarray:
    """Valid scan returns as an (N, 2) array in the sensor frame, in beam order."""
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(r.size)
    valid = np.isfinite(r) & (r >= range_min) & (r <= max_range)
    r, angles = r[valid], angles[valid]
    return np.column_stack((r * np.cos(angles), r * np.sin(angles)))


def free_segment_ends(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    max_range: float,
    margin: float = 0.25,
) -> np.ndarray:
    """End of the free part of every beam, in the sensor frame.

    A hit is pulled back by ``margin`` (the surface cell itself is not free);
    a beam with no return within ``max_range`` is free up to ``max_range``.
    """
    r = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(r.size)
    no_return = ~np.isfinite(r) | (r > max_range)
    usable = no_return | (r >= range_min)
    free = np.where(no_return, max_range, r - margin)
    keep = usable & (free > 0.2)
    free, angles = free[keep], angles[keep]
    return np.column_stack((free * np.cos(angles), free * np.sin(angles)))


def transform_points(points: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    """Express robot-frame points in a world frame where the robot is at (x, y, yaw)."""
    if points.size == 0:
        return points.reshape(0, 2)
    c, s = math.cos(yaw), math.sin(yaw)
    out = np.empty_like(points)
    out[:, 0] = x + c * points[:, 0] - s * points[:, 1]
    out[:, 1] = y + s * points[:, 0] + c * points[:, 1]
    return out


def sector_clearance(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    direction: float,
    half_width: float = math.radians(25.0),
) -> float:
    """Smallest range inside +-half_width around ``direction`` (robot frame)."""
    r = np.asarray(ranges, dtype=float)
    if r.size == 0 or angle_increment <= 0.0:
        return float("inf")
    angles = angle_min + angle_increment * np.arange(r.size)
    diff = np.abs(np.arctan2(np.sin(angles - direction), np.cos(angles - direction)))
    sel = r[(diff <= half_width) & np.isfinite(r) & (r >= range_min)]
    return float(sel.min()) if sel.size else float("inf")


class FreeSpaceMap:
    """Odometry-frame grid that flags scan hits landing in recently free space.

    Every beam marks the cells it crossed as *free* (up to a margin before the
    hit) and its end cell as *hit*.  A hit is dynamic when its cell was seen
    free within ``memory`` seconds and has not been hit steadily (decayed hit
    count below ``static_hits``).  Shelves and walls never appear inside space
    a ray just crossed, whatever the robot pose or how much of them is
    visible; the front of a moving cart does.  Only odometry is needed.
    """

    def __init__(
        self,
        resolution: float = 0.10,
        size: float = 40.0,
        memory: float = 3.0,
        hit_decay: float = 2.0,
        static_hits: float = 2.0,
        free_margin: float = 0.25,
    ):
        self.resolution = resolution
        self.cells = int(round(size / resolution))
        self.half = size / 2.0
        self.memory = memory
        self.hit_decay = hit_decay
        self.static_hits = static_hits
        self.free_margin = free_margin
        self.free_time = np.full((self.cells, self.cells), -np.inf)
        self.hit_count = np.zeros((self.cells, self.cells))
        self.hit_time = np.zeros((self.cells, self.cells))

    def _index(self, xy: np.ndarray):
        idx = np.floor((xy + self.half) / self.resolution).astype(int)
        inside = np.all((idx >= 0) & (idx < self.cells), axis=1)
        return idx, inside

    def update(
        self,
        stamp: float,
        origin: Tuple[float, float],
        hits: np.ndarray,
        free_ends: np.ndarray,
    ) -> np.ndarray:
        """Classify ``hits`` (N, 2) and integrate the scan.

        ``free_ends`` (M, 2) are the end points of every beam's free segment
        (hits pulled back by ``free_margin`` and no-return beams at the
        detection range), all in the odometry frame.  Returns a boolean mask
        of the dynamic hits.
        """
        dynamic = np.zeros(len(hits), dtype=bool)
        idx, inside = self._index(hits)
        if inside.any():
            r, c = idx[inside, 0], idx[inside, 1]
            decayed = self.hit_count[r, c] * np.exp(
                -(stamp - self.hit_time[r, c]) / self.hit_decay
            )
            dynamic[inside] = (stamp - self.free_time[r, c] <= self.memory) & (
                decayed < self.static_hits
            )
        # Integrate free space first so that a cell hit in this scan keeps
        # its hit evidence even if a neighbouring ray grazed it.
        if len(free_ends):
            ox, oy = origin
            vec = free_ends - np.array([ox, oy])
            length = np.hypot(vec[:, 0], vec[:, 1])
            step = 0.8 * self.resolution
            steps = np.arange(0.15, max(float(length.max(initial=0.0)), 0.15), step)
            if steps.size:
                frac = steps[None, :] / np.maximum(length[:, None], 1e-6)
                valid = frac <= 1.0
                px = ox + vec[:, 0:1] * frac
                py = oy + vec[:, 1:2] * frac
                cells, ok = self._index(np.column_stack((px[valid], py[valid])))
                cells = cells[ok]
                self.free_time[cells[:, 0], cells[:, 1]] = stamp
        if inside.any():
            r, c = idx[inside, 0], idx[inside, 1]
            self.hit_count[r, c] = (
                self.hit_count[r, c]
                * np.exp(-(stamp - self.hit_time[r, c]) / self.hit_decay)
                + 1.0
            )
            self.hit_time[r, c] = stamp
        return dynamic


@dataclass
class Cluster:
    x: float
    y: float
    extent: float
    count: int


def segment_clusters(
    points: np.ndarray, gap: float = 0.30, min_points: int = 3
) -> List[Cluster]:
    """Split beam-ordered points wherever consecutive points are > gap apart."""
    if len(points) == 0:
        return []
    jumps = np.hypot(np.diff(points[:, 0]), np.diff(points[:, 1])) > gap
    groups = np.split(points, np.nonzero(jumps)[0] + 1)
    # A 360 degree scan wraps around: join the last group with the first.
    if len(groups) > 1 and math.hypot(*(groups[0][0] - groups[-1][-1])) <= gap:
        groups[0] = np.vstack((groups[-1], groups[0]))
        groups.pop()
    clusters = []
    for g in groups:
        if len(g) < min_points:
            continue
        lo, hi = g.min(axis=0), g.max(axis=0)
        clusters.append(
            Cluster(
                x=float(g[:, 0].mean()),
                y=float(g[:, 1].mean()),
                extent=float(math.hypot(*(hi - lo))),
                count=len(g),
            )
        )
    return clusters


@dataclass
class Track:
    track_id: int
    history: Deque[Tuple[float, float, float]] = field(default_factory=deque)
    extent: float = 0.0
    first_seen: float = 0.0
    last_seen: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    velocity_valid: bool = False
    moving_updates: int = 0

    @property
    def x(self) -> float:
        return self.history[-1][1]

    @property
    def y(self) -> float:
        return self.history[-1][2]

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


class ObstacleTracker:
    """Nearest-neighbour tracker with least-squares velocity estimates."""

    def __init__(
        self,
        gate: float = 0.5,
        gate_speed: float = 1.0,
        window: float = 1.0,
        lost_after: float = 1.5,
        min_samples: int = 4,
        min_span: float = 0.4,
        min_speed: float = 0.15,
        max_speed: float = 1.5,
    ):
        self.gate = gate
        self.gate_speed = gate_speed
        self.window = window
        self.lost_after = lost_after
        self.min_samples = min_samples
        self.min_span = min_span
        self.min_speed = min_speed
        self.max_speed = max_speed
        self.tracks: List[Track] = []
        self._next_id = 1

    def update(self, stamp: float, clusters: Sequence[Cluster]) -> None:
        self.tracks = [t for t in self.tracks if stamp - t.last_seen <= self.lost_after]
        pairs = []
        for ti, track in enumerate(self.tracks):
            gate = self.gate + self.gate_speed * (stamp - track.last_seen)
            for ci, c in enumerate(clusters):
                d = math.hypot(c.x - track.x, c.y - track.y)
                if d <= gate:
                    pairs.append((d, ti, ci))
        pairs.sort()
        used_tracks, used_clusters = set(), set()
        for _, ti, ci in pairs:
            if ti in used_tracks or ci in used_clusters:
                continue
            used_tracks.add(ti)
            used_clusters.add(ci)
            self._add(self.tracks[ti], stamp, clusters[ci])
        for ci, c in enumerate(clusters):
            if ci not in used_clusters:
                track = Track(track_id=self._next_id, first_seen=stamp)
                self._next_id += 1
                self._add(track, stamp, c)
                self.tracks.append(track)

    def _add(self, track: Track, stamp: float, c: Cluster) -> None:
        track.history.append((stamp, c.x, c.y))
        track.extent = c.extent
        track.last_seen = stamp
        while track.history and stamp - track.history[0][0] > self.window:
            track.history.popleft()
        samples = np.asarray(track.history)
        span = samples[-1, 0] - samples[0, 0]
        if len(samples) < self.min_samples or span < self.min_span:
            track.velocity_valid = False
            track.moving_updates = 0
            return
        t = samples[:, 0] - samples[:, 0].mean()
        denom = float(np.dot(t, t))
        track.vx = float(np.dot(t, samples[:, 1] - samples[:, 1].mean()) / denom)
        track.vy = float(np.dot(t, samples[:, 2] - samples[:, 2].mean()) / denom)
        track.velocity_valid = True
        if self.min_speed <= track.speed <= self.max_speed:
            track.moving_updates += 1
        else:
            track.moving_updates = 0

    def moving(self, stamp: float, min_updates: int = 3, max_age: float = 0.5) -> List[Track]:
        """Tracks seen recently whose speed has been plausible for a while."""
        return [
            t
            for t in self.tracks
            if t.velocity_valid
            and t.moving_updates >= min_updates
            and stamp - t.last_seen <= max_age
        ]


def closest_approach(
    rel_x: float, rel_y: float, rel_vx: float, rel_vy: float, horizon: float
) -> Tuple[float, float]:
    """Time in [0, horizon] and distance of the closest approach of a relative motion."""
    v2 = rel_vx * rel_vx + rel_vy * rel_vy
    t = 0.0 if v2 < 1e-9 else -(rel_x * rel_vx + rel_y * rel_vy) / v2
    t = min(max(t, 0.0), horizon)
    return t, math.hypot(rel_x + rel_vx * t, rel_y + rel_vy * t)


def obstacle_radius(extent: float, min_radius: float, max_radius: float = 0.65) -> float:
    """Conservative obstacle radius from the visible extent of its cluster."""
    return min(max(0.5 * extent, min_radius), max_radius)


@dataclass
class EscapePlan:
    heading: float          # direction of travel / of the chord (odometry frame, rad)
    reverse: bool           # drive backwards
    distance: float         # metres to travel (path length)
    predicted_min: float    # worst-case closest distance to the obstacle
    stay_min: float         # same prediction if the robot stays still
    turn_rate: float = 0.0  # != 0: drive an arc at this yaw rate, no turn first

    @property
    def is_arc(self) -> bool:
        return self.turn_rate != 0.0

    @property
    def facing(self) -> float:
        """Yaw the robot must face before driving (turn-then-drive only)."""
        return wrap_angle(self.heading + math.pi) if self.reverse else self.heading


def plan_escape(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    obs_x: float,
    obs_y: float,
    obs_vx: float,
    obs_vy: float,
    safe_distance: float,
    clearance: Callable[[float], float],
    robot_radius: float = 0.30,
    linear_speed: float = 0.35,
    angular_speed: float = 1.2,
    distances: Sequence[float] = (0.3, 0.5, 0.8, 1.0),
    heading_step: float = math.radians(15.0),
    horizon: float = 4.0,
    dt: float = 0.1,
    goal: Optional[Tuple[float, float]] = None,
    goal_weight: float = 0.15,
    direction_spread: float = math.radians(10.0),
    speed_factors: Sequence[float] = (0.8, 1.3),
) -> Optional[EscapePlan]:
    """Cheapest manoeuvre of a differential robot that keeps ``safe_distance``.

    Two families are simulated: *turn, then drive straight* (forwards or
    backwards, every ``heading_step``) and *arcs* (drive and turn at the same
    time, forwards or backwards), which leave a lane without standing still
    while turning.  ``clearance(rel_angle)`` returns the free LiDAR range in
    a direction relative to the robot heading; a candidate whose path is not
    free is skipped.

    The score saturates once the robot is safe, so among safe options the
    one needing the least turning in place and travel wins.  With a ``goal``
    (same frame as the robot), progress towards it is rewarded and moving
    away is penalised.  Returns None when staying still is already as good.

    The velocity of a cart seen by a LiDAR is noisy (the visible faces change
    as it approaches), so every candidate is checked against a fan of
    obstacle motions (+-``direction_spread``, speed scaled by
    ``speed_factors``) and must be safe in the worst case.  This rules out
    "running ahead" along the obstacle's lane, which only looks safe when the
    estimated direction is slightly off.
    """
    speed = math.hypot(obs_vx, obs_vy)
    course = math.atan2(obs_vy, obs_vx)
    # Simulate until even the slowest hypothesis has passed the robot:
    # a short horizon makes "running ahead" of the obstacle look safe.
    reach = math.hypot(obs_x - robot_x, obs_y - robot_y) + 1.5
    horizon = min(max(horizon, reach / max(speed_factors[0] * speed, 0.1)), 15.0)
    t = np.arange(0.0, horizon + 1e-9, dt)
    fan = [
        (factor * speed * math.cos(course + delta), factor * speed * math.sin(course + delta))
        for delta in (-direction_spread, -direction_spread / 2, 0.0,
                      direction_spread / 2, direction_spread)
        for factor in (speed_factors[0], 1.0, speed_factors[-1])
    ]
    vx = np.array([v[0] for v in fan])[:, None]
    vy = np.array([v[1] for v in fan])[:, None]
    ox = obs_x + vx * t  # (K, T): one row per obstacle hypothesis
    oy = obs_y + vy * t
    cap = safe_distance + 0.2

    def score(min_dist, t_rot, dist, end_x=robot_x, end_y=robot_y):
        value = min(min_dist, cap) - 0.08 * t_rot - 0.05 * dist
        if goal is not None:
            progress = math.hypot(goal[0] - robot_x, goal[1] - robot_y) - math.hypot(
                goal[0] - end_x, goal[1] - end_y
            )
            value += goal_weight * progress
        return value

    def path_is_free(points_x, points_y):
        for px, py in zip(points_x, points_y):
            dx, dy = px - robot_x, py - robot_y
            reach = math.hypot(dx, dy)
            if reach < 1e-3:
                continue
            rel = wrap_angle(math.atan2(dy, dx) - robot_yaw)
            if clearance(rel) < reach + robot_radius + 0.10:
                return False
        return True

    stay_min = float(np.min(np.hypot(ox - robot_x, oy - robot_y)))
    best, best_score = None, score(stay_min, 0.0, 0.0)

    def consider(rx, ry, t_rot, dist, plan_args):
        nonlocal best, best_score
        min_dist = float(np.min(np.hypot(ox - rx, oy - ry)))
        value = score(min_dist, t_rot, dist, rx[-1], ry[-1])
        if value > best_score + 0.02:
            best_score = value
            best = EscapePlan(*plan_args(min_dist))

    # Turn in place, then drive straight.
    for k in range(int(round(2 * math.pi / heading_step))):
        heading = k * heading_step
        rel = wrap_angle(heading - robot_yaw)
        reverse = abs(rel) > math.pi / 2
        rotation = abs(wrap_angle(rel - math.pi)) if reverse else abs(rel)
        t_rot = rotation / max(angular_speed, 1e-3)
        free = clearance(rel) - robot_radius - 0.10
        for dist in distances:
            if dist > free:
                break
            travelled = np.clip((t - t_rot) * linear_speed, 0.0, dist)
            rx = robot_x + math.cos(heading) * travelled
            ry = robot_y + math.sin(heading) * travelled
            consider(rx, ry, t_rot, dist,
                     lambda m, h=heading, r=reverse, d=dist: (h, r, d, m, stay_min))

    # Arcs: drive and turn at the same time, starting immediately.
    for direction in (1.0, -1.0):
        v = direction * linear_speed
        for w in (-angular_speed, -angular_speed / 2, angular_speed / 2, angular_speed):
            for dist in distances:
                tau = np.minimum(t, dist / linear_speed)
                psi = robot_yaw + w * tau
                rx = robot_x + (v / w) * (np.sin(psi) - math.sin(robot_yaw))
                ry = robot_y - (v / w) * (np.cos(psi) - math.cos(robot_yaw))
                end = int(np.searchsorted(t, dist / linear_speed))
                mid = end // 2
                if not path_is_free((rx[mid], rx[min(end, len(t) - 1)]),
                                    (ry[mid], ry[min(end, len(t) - 1)])):
                    break
                chord = math.atan2(ry[-1] - robot_y, rx[-1] - robot_x)
                consider(rx, ry, 0.0, dist,
                         lambda m, c=chord, d=dist, rate=w, back=direction < 0:
                         (c, back, d, m, stay_min, rate))
    return best
