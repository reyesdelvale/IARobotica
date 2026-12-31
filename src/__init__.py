"""IARobotica — Agente de Navegación Autónoma 2D (A* + Sensor LiDAR + Replanificación Dinámica)."""

from .maps import SCENARIOS, WarehouseScenario, get_scenario
from .planner import astar_plan, render_ascii_map, run_robot_navigation, scan_lidar_2d, simulate_by_id

__all__ = [
    "SCENARIOS",
    "WarehouseScenario",
    "astar_plan",
    "get_scenario",
    "render_ascii_map",
    "run_robot_navigation",
    "scan_lidar_2d",
    "simulate_by_id",
]
