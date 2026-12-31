# Arquitectura Técnica — IARobotica (Navegación Autónoma 2D)

## 1. Separación Mundo Real vs Mapa de Creencias (`src/planner.py`)

El simulador separa estrictamente:
- **`true_grid`**: contiene estanterías estructurales (`1`) y obstáculos dinámicos imprevistos (`2`).
- **`known_grid`**: representa el conocimiento interno del robot. Inicialmente solo conoce las estanterías fijas (`1`); las celdas dinámicas (`2`) únicamente se incorporan a `known_grid` cuando el sensor `scan_lidar_2d` (raycasting radial en 16 direcciones) las percibe.

## 2. Planificación A* y Freno Seguro

- `astar_plan` garantiza la ruta más corta en movimientos ortogonales (`4-vecindad`) sobre `known_grid`.
- Cada vez que un obstáculo recién detectado intercepta la ruta restante, el agente incrementa `replan_count`, vuelve a invocar A* y registra el evento en `telemetry`.
- Si todos los caminos quedan físicamente cerrados, el robot se detiene de forma segura reportando `BLOCKED_NO_PATH` sin atravesar obstáculos.

## 3. Contratos HTTP (`src/server.py`)

- `GET /` — Simulador Canvas HTML5 (`web/index.html`) con cabeceras `CSP`, `nosniff`, `DENY`.
- `GET /api/scenarios` — Catálogo de los 3 mapas de bodega.
- `POST /api/simulate` — Recibe `{"scenario_id", "sensor_range", "extra_dynamic_obstacles", "removed_dynamic_obstacles"}` y retorna métricas, bitácora y todos los fotogramas (`frames`) para la animación paso a paso.
