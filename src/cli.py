"""CLI para simular navegación autónoma A* + LiDAR 2D en mapas de bodega."""

from __future__ import annotations

import argparse
import json
import sys

from .maps import SCENARIOS
from .planner import render_ascii_map, simulate_by_id


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python3 -m src.cli",
        description="IARobotica — Robot Autónomo 2D (A* + LiDAR + Replanificación Dinámica).",
    )
    parser.add_argument("--demo", action="store_true", help="Ejecuta los 3 mapas de bodega y muestra trayectoria ASCII.")
    parser.add_argument("--map", choices=sorted(SCENARIOS.keys()), default=None, help="Ejecuta un escenario específico.")
    parser.add_argument("--sensor-range", type=int, default=4, help="Alcance del sensor LiDAR en celdas (2-8).")
    parser.add_argument("--json", action="store_true", dest="as_json", help="Imprime salida JSON completa.")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    target_ids = list(SCENARIOS.keys()) if args.demo else ([args.map] if args.map else [])
    if not target_ids:
        parser.print_help()
        return 0

    results = [simulate_by_id(sid, sensor_range=args.sensor_range) for sid in target_ids]
    if args.as_json:
        print(json.dumps(results if len(results) > 1 else results[0], ensure_ascii=False, indent=2))
        return 0

    for sim in results:
        m = sim["metrics"]
        print(f"=== {sim['scenario_name']} ({sim['scenario_id']}) ===")
        print(
            f"Estado: {sim['status']} | Pasos: {m['steps_taken']} | Replanificaciones A*: {m['replan_count']} | "
            f"Obstáculos LiDAR: {m['obstacles_discovered']} | Batería: {m['final_battery_pct']}%"
        )
        print(render_ascii_map(sim))
        print("Leyenda: S=Inicio, G=Destino, *=Trayectoria, #=Estantería, !=Obstáculo dinámico\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
