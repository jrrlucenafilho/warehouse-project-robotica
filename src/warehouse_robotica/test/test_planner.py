"""Unit tests for the pure planning layer (no ROS, no Gazebo)."""

import copy
import itertools
import math
import unittest

from warehouse_robotica.planner import (
    choose_order,
    nearest_order,
    nearest_then_optimal,
    optimal_order,
    pending_tasks,
    route_distance,
    route_ratio,
)


STATIONS = {
    "HOME": {"x": 0.0, "y": 0.0},
    "RACK_A": {"x": -3.9, "y": -0.96},
    "RACK_B": {"x": 3.25, "y": -1.24},
    "RACK_C": {"x": 3.25, "y": -6.75},
    "RACK_D": {"x": 3.25, "y": -8.665},
    "PACK_A": {"x": 0.0, "y": -3.0},
    "PACK_B": {"x": 1.5, "y": -7.6},
    "AUDIT": {"x": 0.8, "y": -0.8},
}

INITIAL_TASKS = [
    {"id": "T1", "type": "PICK", "item": "SKU-A", "station": "RACK_A", "depends_on": []},
    {"id": "T2", "type": "DELIVER", "item": "SKU-A", "station": "PACK_A", "depends_on": ["T1"]},
    {"id": "T3", "type": "PICK", "item": "SKU-B", "station": "RACK_B", "depends_on": []},
    {"id": "T4", "type": "DELIVER", "item": "SKU-B", "station": "PACK_A", "depends_on": ["T3"]},
    {"id": "T5", "type": "INSPECT", "item": None, "station": "AUDIT", "depends_on": []},
]

DYNAMIC_TASKS = [
    {"id": "T6", "type": "PICK", "item": "SKU-C", "station": "RACK_D", "depends_on": []},
    {"id": "T7", "type": "DELIVER", "item": "SKU-C", "station": "PACK_B", "depends_on": ["T6"]},
]


def make_mission(dynamic=False, completed=None):
    tasks = copy.deepcopy(INITIAL_TASKS)
    if dynamic:
        for task in tasks:
            if task["id"] in ("T2", "T4"):
                task["station"] = "PACK_B"
        tasks.extend(copy.deepcopy(DYNAMIC_TASKS))
    return {
        "phase": "DYNAMIC" if dynamic else "INITIAL",
        "stations": STATIONS,
        "tasks": tasks,
        "completed_tasks": list(completed or []),
    }


def brute_force_optimum(mission, start_xy):
    tasks = pending_tasks(mission)
    table = {t["id"]: t for t in tasks}
    best = None
    for order in itertools.permutations(table):
        position = {tid: i for i, tid in enumerate(order)}
        valid = all(
            position[dep] < position[tid]
            for tid in order
            for dep in table[tid]["depends_on"]
            if dep in position
        )
        if not valid:
            continue
        cost = route_distance(order, tasks, STATIONS, start_xy)
        if best is None or cost < best[1]:
            best = (list(order), cost)
    return best


class PlannerTest(unittest.TestCase):
    def assert_valid_order(self, mission, order, start_xy):
        pending = {t["id"] for t in pending_tasks(mission)}
        self.assertEqual(set(order), pending)
        self.assertEqual(len(order), len(set(order)))
        position = {tid: i for i, tid in enumerate(order)}
        table = {t["id"]: t for t in mission["tasks"]}
        for tid in order:
            for dep in table[tid]["depends_on"]:
                if dep in pending:
                    self.assertLess(position[dep], position[tid])
        optimum = brute_force_optimum(mission, start_xy)
        cost = route_distance(order, mission["tasks"], STATIONS, start_xy)
        self.assertAlmostEqual(cost, optimum[1], places=6)

    def test_initial_plan_is_optimal_and_respects_dependencies(self):
        mission = make_mission()
        order, cost = optimal_order(mission, (0.0, 0.0))
        self.assert_valid_order(mission, order, (0.0, 0.0))
        self.assertAlmostEqual(cost, route_distance(order, mission["tasks"], STATIONS, (0.0, 0.0)))

    def test_nearest_order_starts_at_closest_ready_task(self):
        mission = make_mission()
        order, cost = nearest_order(mission, (0.0, 0.0))
        # AUDIT is the closest station to HOME, so T5 must come first.
        self.assertEqual(order[0], "T5")
        pending = {t["id"] for t in pending_tasks(mission)}
        self.assertEqual(set(order), pending)
        position = {tid: i for i, tid in enumerate(order)}
        table = {t["id"]: t for t in mission["tasks"]}
        for tid in order:
            for dep in table[tid]["depends_on"]:
                if dep in pending:
                    self.assertLess(position[dep], position[tid])
        self.assertAlmostEqual(
            cost, route_distance(order, mission["tasks"], STATIONS, (0.0, 0.0))
        )
        # Greedy is never shorter than the optimal tour.
        _, optimum = optimal_order(mission, (0.0, 0.0))
        self.assertGreaterEqual(cost + 1e-9, optimum)

    def test_choose_order_switches_strategy(self):
        mission = make_mission()
        nearest, _ = choose_order(mission, (0.0, 0.0), "nearest")
        exact, _ = choose_order(mission, (0.0, 0.0), "optimal")
        self.assertEqual(nearest, nearest_then_optimal(mission, (0.0, 0.0))[0])
        self.assertEqual(exact, optimal_order(mission, (0.0, 0.0))[0])
        self.assertEqual(nearest[0], "T5")

    def test_nearest_then_optimal_beats_pure_greedy(self):
        mission = make_mission(dynamic=True, completed=["T1", "T2"])
        hybrid, hybrid_cost = nearest_then_optimal(mission, (3.25, -1.24))
        greedy, greedy_cost = nearest_order(mission, (3.25, -1.24))
        self.assertEqual(hybrid[0], greedy[0])
        self.assertLessEqual(hybrid_cost + 1e-9, greedy_cost)

    def test_dynamic_plan_reroutes_and_includes_new_tasks(self):
        # T1 and T2 were already completed in PACK_A before the event.
        mission = make_mission(dynamic=True, completed=["T1", "T2"])
        order, _ = optimal_order(mission, (0.0, -3.0))
        self.assert_valid_order(mission, order, (0.0, -3.0))
        self.assertNotIn("T2", order)
        self.assertIn("T6", order)
        self.assertIn("T7", order)
        self.assertLess(order.index("T6"), order.index("T7"))
        # T4 is pending and must now be delivered to PACK_B.
        table = {t["id"]: t for t in mission["tasks"]}
        self.assertEqual(table["T4"]["station"], "PACK_B")

    def test_route_ratio_of_optimal_plan_is_one(self):
        mission = make_mission()
        order, _ = optimal_order(mission, (0.0, 0.0))
        self.assertAlmostEqual(route_ratio(mission, order, (0.0, 0.0)), 1.0, places=6)

    def test_start_pose_changes_the_optimum(self):
        mission = make_mission()
        from_home, _ = optimal_order(mission, (0.0, 0.0))
        from_rack_b, _ = optimal_order(mission, (3.25, -1.24))
        self.assertTrue(from_home)
        self.assertTrue(from_rack_b)
        # Both remain valid even if the order changes with the start point.
        self.assert_valid_order(mission, from_home, (0.0, 0.0))
        self.assert_valid_order(mission, from_rack_b, (3.25, -1.24))

    def test_empty_pending_set(self):
        mission = make_mission()
        mission["completed_tasks"] = [t["id"] for t in mission["tasks"]]
        order, cost = optimal_order(mission, (0.0, 0.0))
        self.assertEqual(order, [])
        self.assertEqual(cost, 0.0)


if __name__ == "__main__":
    unittest.main()
