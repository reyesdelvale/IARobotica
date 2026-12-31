"""Pruebas unitarias e integración del planificador A*, sensor LiDAR y replanificación."""

from __future__ import annotations

import unittest

from src.maps import SCENARIOS, get_scenario
from src.planner import astar_plan, run_robot_navigation, simulate_by_id


class TestRoboticsNavigation(unittest.TestCase):
    def test_astar_finds_shortest_path_and_handles_blocked_grid(self) -> None:
        grid = [
            [0, 0, 0, 0],
            [1, 1, 0, 1],
            [0, 0, 0, 0],
        ]
        path, explored = astar_plan(grid, (0, 0), (2, 3))
        self.assertEqual(path[0], (0, 0))
        self.assertEqual(path[-1], (2, 3))
        self.assertEqual(len(path) - 1, 5)
        self.assertTrue(explored)

        blocked = [
            [0, 1, 0],
            [0, 1, 0],
            [0, 1, 0],
        ]
        no_path, _ = astar_plan(blocked, (0, 0), (2, 2))
        self.assertEqual(no_path, [])

    def test_all_three_scenarios_reach_goal_with_dynamic_replanning(self) -> None:
        for sid in SCENARIOS:
            sim = simulate_by_id(sid, sensor_range=4)
            self.assertEqual(sim["status"], "GOAL_REACHED", f"Falló escenario {sid}")
            self.assertGreaterEqual(sim["metrics"]["replan_count"], 1, f"Se esperaba replanificación en {sid}")
            self.assertGreaterEqual(sim["metrics"]["obstacles_discovered"], 1)
            # Verifica que el robot nunca pisó un obstáculo estático ni dinámico
            forbidden = {tuple(p) for p in sim["static_obstacles"] + sim["dynamic_obstacles"]}
            for frame in sim["frames"]:
                self.assertNotIn(tuple(frame["pos"]), forbidden)

    def test_completely_walled_goal_stops_safely_without_cheating(self) -> None:
        sc = get_scenario("corredor_bloqueado")
        # Cerramos las celdas adyacentes al destino (5, 16)
        wall = [(4, 16), (6, 16), (5, 15), (5, 17)]
        sim = run_robot_navigation(sc, extra_dynamic_obstacles=wall)
        self.assertEqual(sim["status"], "BLOCKED_NO_PATH")


if __name__ == "__main__":
    unittest.main()
