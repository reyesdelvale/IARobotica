"""Motor agéntico de robótica: Planificación óptima A*, sensor LiDAR 2D y replanificación dinámica."""

from __future__ import annotations

import heapq
import math
from typing import Any

from .maps import WarehouseScenario, get_scenario

Point = tuple[int, int]
MOVES_4: tuple[Point, ...] = ((-1, 0), (1, 0), (0, -1), (0, 1))


def manhattan(a: Point, b: Point) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def astar_plan(grid: list[list[int]], start: Point, goal: Point) -> tuple[list[Point], list[Point]]:
    """Planifica la ruta óptima en una grilla 2D usando A* (heurística Manhattan).

    Retorna (path, explored_cells). Si no existe camino, path es [].
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0

    def in_bounds(r: int, c: int) -> bool:
        return 0 <= r < rows and 0 <= c < cols

    if not in_bounds(*start) or not in_bounds(*goal):
        return [], []
    if grid[start[0]][start[1]] != 0 or grid[goal[0]][goal[1]] != 0:
        return [], []

    open_heap: list[tuple[int, int, Point]] = [(manhattan(start, goal), 0, start)]
    came_from: dict[Point, Point] = {}
    g_score: dict[Point, int] = {start: 0}
    closed: set[Point] = set()
    explored_order: list[Point] = []

    while open_heap:
        _, g_curr, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        closed.add(current)
        explored_order.append(current)

        if current == goal:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            path.reverse()
            return path, explored_order

        for dr, dc in MOVES_4:
            nr, nc = current[0] + dr, current[1] + dc
            nxt = (nr, nc)
            if not in_bounds(nr, nc) or grid[nr][nc] != 0 or nxt in closed:
                continue
            tentative_g = g_curr + 1
            if tentative_g < g_score.get(nxt, 10**9):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                f_val = tentative_g + manhattan(nxt, goal)
                heapq.heappush(open_heap, (f_val, tentative_g, nxt))

    return [], explored_order


def scan_lidar_2d(
    true_grid: list[list[int]],
    pos: Point,
    *,
    sensor_range: int = 4,
    num_rays: int = 16,
) -> dict[str, Any]:
    """Simula explícitamente un sensor LiDAR 2D por raycasting radial en la grilla."""
    rows = len(true_grid)
    cols = len(true_grid[0]) if rows else 0
    rays: list[dict[str, Any]] = []
    detected_obstacles: set[Point] = set()

    for i in range(num_rays):
        angle = (2.0 * math.pi * i) / num_rays
        dx = math.cos(angle)
        dy = math.sin(angle)
        hit = False
        end_r, end_c = float(pos[0]), float(pos[1])

        steps = sensor_range * 4
        for step in range(1, steps + 1):
            dist = step * 0.25
            rr = int(round(pos[0] + dy * dist))
            cc = int(round(pos[1] + dx * dist))
            if rr < 0 or rr >= rows or cc < 0 or cc >= cols:
                break
            end_r, end_c = pos[0] + dy * dist, pos[1] + dx * dist
            if true_grid[rr][cc] != 0:
                hit = True
                if true_grid[rr][cc] == 2:
                    detected_obstacles.add((rr, cc))
                break

        rays.append(
            {
                "end_r": round(end_r, 2),
                "end_c": round(end_c, 2),
                "hit": hit,
            }
        )

    # También aseguramos detección directa en vecindario inmediato (radio Chebyshev <= 2) con línea de vista
    for dr in range(-2, 3):
        for dc in range(-2, 3):
            nr, nc = pos[0] + dr, pos[1] + dc
            if 0 <= nr < rows and 0 <= nc < cols and true_grid[nr][nc] == 2:
                if abs(dr) + abs(dc) <= sensor_range:
                    detected_obstacles.add((nr, nc))

    return {
        "rays": rays,
        "detected_dynamic_obstacles": sorted(detected_obstacles),
    }


def run_robot_navigation(
    scenario: WarehouseScenario,
    *,
    extra_dynamic_obstacles: list[Point] | None = None,
    removed_dynamic_obstacles: list[Point] | None = None,
    sensor_range: int = 4,
    max_steps: int = 200,
) -> dict[str, Any]:
    """Ejecuta el bucle agéntico Percepción (LiDAR) -> Planificación A* -> Movimiento -> Replanificación."""
    known_grid, true_grid = scenario.to_grids()
    rows, cols = scenario.rows, scenario.cols

    if removed_dynamic_obstacles:
        for r, c in removed_dynamic_obstacles:
            if 0 <= r < rows and 0 <= c < cols and true_grid[r][c] == 2:
                true_grid[r][c] = 0

    if extra_dynamic_obstacles:
        for r, c in extra_dynamic_obstacles:
            if (
                0 <= r < rows
                and 0 <= c < cols
                and (r, c) not in {scenario.start, scenario.goal}
                and true_grid[r][c] == 0
            ):
                true_grid[r][c] = 2

    pos: Point = scenario.start
    goal: Point = scenario.goal
    discovered_dynamic: set[Point] = set()
    trajectory: list[Point] = [pos]
    frames: list[dict[str, Any]] = []
    telemetry_log: list[dict[str, Any]] = []
    replan_count = 0
    total_explored = 0

    # Escaneo inicial y plan A* inicial
    lidar = scan_lidar_2d(true_grid, pos, sensor_range=sensor_range)
    for obs in lidar["detected_dynamic_obstacles"]:
        known_grid[obs[0]][obs[1]] = 2
        discovered_dynamic.add(obs)

    current_path, explored = astar_plan(known_grid, pos, goal)
    total_explored += len(explored)

    telemetry_log.append(
        {
            "step": 0,
            "event": "PLAN_INICIAL",
            "detail": f"Ruta A* inicial calculada ({len(current_path) - 1} pasos estimados, {len(explored)} nodos explorados)."
            if current_path
            else "Sin ruta disponible desde el inicio.",
        }
    )

    frames.append(
        {
            "step": 0,
            "pos": list(pos),
            "battery_pct": 100.0,
            "lidar_rays": lidar["rays"],
            "discovered_dynamic": [list(p) for p in sorted(discovered_dynamic)],
            "planned_path": [list(p) for p in current_path],
            "explored": [list(p) for p in explored],
            "trajectory": [list(p) for p in trajectory],
            "event": "PLAN_INICIAL",
        }
    )

    status = "IN_PROGRESS"
    step_num = 0

    while pos != goal and step_num < max_steps:
        if len(current_path) < 2:
            status = "BLOCKED_NO_PATH"
            telemetry_log.append(
                {
                    "step": step_num,
                    "event": "SIN_RUTA",
                    "detail": "Todos los caminos hacia el destino están bloqueados; robot detenido de forma segura.",
                }
            )
            break

        next_cell = current_path[1]

        # Verificación de seguridad antes de moverse: si la siguiente celda tiene obstáculo no visto aún, detener y replanificar
        if true_grid[next_cell[0]][next_cell[1]] != 0:
            known_grid[next_cell[0]][next_cell[1]] = 2
            discovered_dynamic.add(next_cell)
            replan_count += 1
            current_path, explored = astar_plan(known_grid, pos, goal)
            total_explored += len(explored)
            event_label = f"REPLANIFICACION_#{replan_count}"
            telemetry_log.append(
                {
                    "step": step_num,
                    "event": event_label,
                    "detail": f"Obstáculo en {list(next_cell)} evitado; nueva ruta A* ({max(0, len(current_path)-1)} pasos).",
                }
            )
            frames.append(
                {
                    "step": step_num,
                    "pos": list(pos),
                    "battery_pct": round(max(5.0, 100.0 - step_num * 0.9), 1),
                    "lidar_rays": lidar["rays"],
                    "discovered_dynamic": [list(p) for p in sorted(discovered_dynamic)],
                    "planned_path": [list(p) for p in current_path],
                    "explored": [list(p) for p in explored],
                    "trajectory": [list(p) for p in trajectory],
                    "event": event_label,
                }
            )
            continue

        # Actuación: avanzar al siguiente waypoint
        step_num += 1
        pos = next_cell
        trajectory.append(pos)
        current_path = current_path[1:]

        # Percepción: escanear entorno con LiDAR 2D desde la nueva posición
        lidar = scan_lidar_2d(true_grid, pos, sensor_range=sensor_range)
        newly_seen: list[Point] = []
        for obs in lidar["detected_dynamic_obstacles"]:
            if obs not in discovered_dynamic:
                discovered_dynamic.add(obs)
                known_grid[obs[0]][obs[1]] = 2
                newly_seen.append(obs)

        event_label = "AVANCE"
        explored_now: list[Point] = []

        # ¿Alguno de los obstáculos recién detectados bloquea la ruta restante?
        path_blocked = any(known_grid[r][c] != 0 for r, c in current_path)
        if path_blocked and pos != goal:
            replan_count += 1
            current_path, explored_now = astar_plan(known_grid, pos, goal)
            total_explored += len(explored_now)
            event_label = f"REPLANIFICACION_#{replan_count}"
            telemetry_log.append(
                {
                    "step": step_num,
                    "event": event_label,
                    "detail": (
                        f"LiDAR detectó obstáculo(s) { [list(p) for p in newly_seen] } bloqueando ruta. "
                        + (f"Nueva ruta óptima A* de {len(current_path)-1} pasos." if current_path else "Sin ruta alternativa.")
                    ),
                }
            )
        elif newly_seen:
            event_label = "OBSTACULO_DETECTADO"
            telemetry_log.append(
                {
                    "step": step_num,
                    "event": event_label,
                    "detail": f"LiDAR mapeó obstáculo lateral { [list(p) for p in newly_seen] } (ruta actual sigue libre).",
                }
            )

        if pos == goal:
            status = "GOAL_REACHED"
            event_label = "DESTINO_ALCANZADO"
            telemetry_log.append(
                {
                    "step": step_num,
                    "event": event_label,
                    "detail": f"Robot arribó al destino {list(goal)} en {step_num} pasos con {replan_count} replanificación(es).",
                }
            )

        frames.append(
            {
                "step": step_num,
                "pos": list(pos),
                "battery_pct": round(max(5.0, 100.0 - step_num * 0.9), 1),
                "lidar_rays": lidar["rays"],
                "discovered_dynamic": [list(p) for p in sorted(discovered_dynamic)],
                "planned_path": [list(p) for p in current_path],
                "explored": [list(p) for p in explored_now],
                "trajectory": [list(p) for p in trajectory],
                "event": event_label,
            }
        )

    if status == "IN_PROGRESS":
        status = "MAX_STEPS_REACHED"

    all_dynamic = [
        [r, c]
        for r in range(rows)
        for c in range(cols)
        if true_grid[r][c] == 2
    ]

    return {
        "scenario_id": scenario.id,
        "scenario_name": scenario.name,
        "status": status,
        "rows": rows,
        "cols": cols,
        "start": list(scenario.start),
        "goal": list(scenario.goal),
        "sensor_range": sensor_range,
        "static_obstacles": [list(p) for p in scenario.static_obstacles],
        "dynamic_obstacles": all_dynamic,
        "metrics": {
            "steps_taken": step_num,
            "replan_count": replan_count,
            "obstacles_discovered": len(discovered_dynamic),
            "total_astar_nodes_explored": total_explored,
            "final_battery_pct": frames[-1]["battery_pct"] if frames else 100.0,
        },
        "telemetry": telemetry_log,
        "frames": frames,
    }


def render_ascii_map(simulation: dict[str, Any]) -> str:
    """Renderiza el mapa y trayectoria recorrida en ASCII para salida CLI."""
    rows, cols = simulation["rows"], simulation["cols"]
    grid = [["." for _ in range(cols)] for _ in range(rows)]
    for r, c in simulation["static_obstacles"]:
        grid[r][c] = "#"
    for r, c in simulation["dynamic_obstacles"]:
        grid[r][c] = "!"
    last_frame = simulation["frames"][-1]
    for r, c in last_frame["trajectory"]:
        grid[r][c] = "*"
    sr, sc = simulation["start"]
    gr, gc = simulation["goal"]
    grid[sr][sc] = "S"
    grid[gr][gc] = "G"
    return "\n".join(" ".join(row) for row in grid)


def simulate_by_id(scenario_id: str, **kwargs: Any) -> dict[str, Any]:
    return run_robot_navigation(get_scenario(scenario_id), **kwargs)
