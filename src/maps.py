"""Escenarios de mapas 2D de bodega y planta industrial para el robot autónomo."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

# Códigos de celda:
#   0 = libre
#   1 = obstáculo estructural fijo (estantería / muro conocido en mapa base)
#   2 = obstáculo dinámico imprevisto (pallet / montacargas desconocido hasta ser detectado por LiDAR)


@dataclass(frozen=True)
class WarehouseScenario:
    id: str
    name: str
    description: str
    rows: int
    cols: int
    start: tuple[int, int]
    goal: tuple[int, int]
    static_obstacles: tuple[tuple[int, int], ...]
    dynamic_obstacles: tuple[tuple[int, int], ...]

    def to_grids(self) -> tuple[list[list[int]], list[list[int]]]:
        """Retorna (known_base_grid, true_world_grid)."""
        known = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        truth = [[0 for _ in range(self.cols)] for _ in range(self.rows)]
        for r, c in self.static_obstacles:
            if 0 <= r < self.rows and 0 <= c < self.cols:
                known[r][c] = 1
                truth[r][c] = 1
        for r, c in self.dynamic_obstacles:
            if 0 <= r < self.rows and 0 <= c < self.cols and (r, c) not in {self.start, self.goal}:
                truth[r][c] = 2
        return known, truth

    def to_meta(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "description": self.description,
            "rows": self.rows,
            "cols": self.cols,
            "start": list(self.start),
            "goal": list(self.goal),
            "static_obstacles": [list(p) for p in self.static_obstacles],
            "dynamic_obstacles": [list(p) for p in self.dynamic_obstacles],
        }


def _rect_cells(r0: int, c0: int, r1: int, c1: int) -> list[tuple[int, int]]:
    return [(r, c) for r in range(r0, r1 + 1) for c in range(c0, c1 + 1)]


SCENARIOS: dict[str, WarehouseScenario] = {
    "bodega_estanterias": WarehouseScenario(
        id="bodega_estanterias",
        name="Bodega Logística con Pallets Imprevistos",
        description="Pasillos de estanterías con 2 bloqueos dinámicos que el LiDAR descubre al avanzar y obligan a replanificar con A*.",
        rows=12,
        cols=18,
        start=(1, 1),
        goal=(10, 16),
        static_obstacles=tuple(
            _rect_cells(2, 3, 8, 4)
            + _rect_cells(2, 8, 6, 9)
            + _rect_cells(8, 8, 10, 9)
            + _rect_cells(1, 13, 7, 14)
        ),
        dynamic_obstacles=((1, 11), (1, 12), (8, 12), (8, 13)),
    ),
    "corredor_bloqueado": WarehouseScenario(
        id="corredor_bloqueado",
        name="Corredor Directo con Barrera Oculta",
        description="La ruta más corta por el corredor central está bloqueada por obstáculos ocultos que disparan replanificación inmediata.",
        rows=12,
        cols=18,
        start=(5, 1),
        goal=(5, 16),
        static_obstacles=tuple(
            _rect_cells(2, 6, 3, 6)
            + _rect_cells(7, 6, 9, 6)
            + _rect_cells(2, 11, 4, 11)
            + _rect_cells(8, 11, 9, 11)
        ),
        dynamic_obstacles=((4, 6), (5, 6), (6, 6), (5, 11), (6, 11)),
    ),
    "laberinto_planta": WarehouseScenario(
        id="laberinto_planta",
        name="Planta Industrial Multi-Ruta",
        description="Múltiples pasillos interconectados con obstáculos dinámicos distribuidos para probar exploración A*.",
        rows=12,
        cols=18,
        start=(10, 1),
        goal=(1, 16),
        static_obstacles=tuple(
            _rect_cells(0, 4, 7, 4)
            + _rect_cells(4, 8, 11, 8)
            + _rect_cells(0, 12, 8, 12)
            + _rect_cells(2, 14, 2, 16)
        ),
        dynamic_obstacles=((8, 4), (9, 4), (3, 8), (9, 12)),
    ),
}


def get_scenario(scenario_id: str) -> WarehouseScenario:
    if scenario_id not in SCENARIOS:
        raise ValueError(f"Escenario desconocido: '{scenario_id}'. Opciones: {', '.join(SCENARIOS.keys())}.")
    return SCENARIOS[scenario_id]
