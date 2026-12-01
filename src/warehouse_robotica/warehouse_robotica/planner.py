"""Pure task-planning utilities for the warehouse challenge.

This module deliberately has no ROS imports so the optimisation logic can be
tested with plain Python (see ``test/test_planner.py``).

The evaluator scores the submitted plan with two metrics:

* coverage / precedence  -> the plan must contain every pending task exactly
  once and a task may never appear before one of its dependencies;
* route efficiency       -> the Euclidean length of the submitted order is
  compared with the shortest order that respects the dependencies, starting
  from the real robot pose at submission time.

``optimal_order`` returns that shortest order.  With at most seven tasks a
Held-Karp dynamic program over subsets is exact and runs in microseconds.
"""

from __future__ import annotations

import math
from typing import Dict, Iterable, List, Sequence, Tuple


def task_table(tasks: Iterable[dict]) -> Dict[str, dict]:
    """Return ``{task_id: task}`` for a list of task dictionaries."""
    return {task["id"]: task for task in tasks}


def completed_ids(mission: dict) -> set:
    """Task ids the evaluator already considers completed."""
    return set(mission.get("completed_tasks") or [])


def pending_tasks(mission: dict) -> List[dict]:
    """Tasks that still have to be executed, in mission-file order."""
    done = completed_ids(mission)
    return [task for task in mission.get("tasks", []) if task["id"] not in done]


def station_xy(stations: dict, station_name: str) -> Tuple[float, float]:
    station = stations[station_name]
    return float(station["x"]), float(station["y"])


def route_distance(
    order: Sequence[str],
    tasks: Iterable[dict],
    stations: dict,
    start_xy: Tuple[float, float],
) -> float:
    """Euclidean length of ``start -> order[0] -> ... -> order[-1]``."""
    table = task_table(tasks)
    total = 0.0
    last_x, last_y = start_xy
    for task_id in order:
        x, y = station_xy(stations, table[task_id]["station"])
        total += math.hypot(x - last_x, y - last_y)
        last_x, last_y = x, y
    return total


def optimal_order(
    mission: dict,
    start_xy: Tuple[float, float],
) -> Tuple[List[str], float]:
    """Shortest dependency-respecting order for all pending tasks.

    Returns ``(order, distance)``.  Dependencies that are not part of the
    pending set are treated as already completed, matching the evaluator.
    """
    tasks = pending_tasks(mission)
    stations = mission["stations"]
    if not tasks:
        return [], 0.0

    ids = [task["id"] for task in tasks]
    index = {task_id: i for i, task_id in enumerate(ids)}
    count = len(ids)

    # Dependencies restricted to the pending set.  A dependency outside the
    # pending set is already completed and therefore imposes no ordering.
    dependencies = []
    for task in tasks:
        dependencies.append(
            frozenset(
                index[dep]
                for dep in (task.get("depends_on") or [])
                if dep in index
            )
        )

    points = [station_xy(stations, task["station"]) for task in tasks]

    infinity = float("inf")
    # dp[mask][last] = shortest distance to visit ``mask`` and stop at ``last``.
    dp = [[infinity] * count for _ in range(1 << count)]
    parent = [[-1] * count for _ in range(1 << count)]

    for i in range(count):
        if not dependencies[i]:
            dp[1 << i][i] = math.hypot(
                points[i][0] - start_xy[0], points[i][1] - start_xy[1]
            )

    for mask in range(1 << count):
        # Tasks already visited in this subset.
        visited = {i for i in range(count) if mask & (1 << i)}
        for last in visited:
            base_cost = dp[mask][last]
            if base_cost == infinity:
                continue
            last_x, last_y = points[last]
            for nxt in range(count):
                if mask & (1 << nxt):
                    continue
                if not dependencies[nxt].issubset(visited):
                    continue
                x, y = points[nxt]
                candidate = base_cost + math.hypot(x - last_x, y - last_y)
                new_mask = mask | (1 << nxt)
                # Strictly smaller only: deterministic and keeps the first
                # order found when two routes have exactly the same length.
                if candidate < dp[new_mask][nxt] - 1e-9:
                    dp[new_mask][nxt] = candidate
                    parent[new_mask][nxt] = last

    full_mask = (1 << count) - 1
    best_last = -1
    best_cost = infinity
    for last in range(count):
        if dp[full_mask][last] < best_cost:
            best_cost = dp[full_mask][last]
            best_last = last

    if best_last < 0 or not math.isfinite(best_cost):
        # A dependency cycle or malformed mission: fall back to mission order
        # so the evaluator receives a complete (if not optimal) plan.
        return ids, infinity

    order: List[str] = []
    mask = full_mask
    last = best_last
    while last != -1:
        order.append(ids[last])
        previous = parent[mask][last]
        mask ^= 1 << last
        last = previous
    order.reverse()
    return order, best_cost


def route_ratio(
    mission: dict,
    order: Sequence[str],
    start_xy: Tuple[float, float],
) -> float:
    """Predicted evaluator route ratio (optimal / submitted)."""
    if not order:
        return 1.0
    tasks = mission.get("tasks", [])
    actual = route_distance(order, tasks, mission["stations"], start_xy)
    if actual < 1e-9:
        return 1.0
    _, optimum = optimal_order(mission, start_xy)
    if not math.isfinite(optimum):
        return 1.0
    return max(0.0, min(1.0, optimum / actual))
