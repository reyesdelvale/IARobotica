# IARobotica — Robot Autónomo de Bodega (A* + LiDAR 2D + Replanificación Dinámica)

Simulador agéntico de **Robótica Autónoma 2D** en Python puro (sin dependencias externas obligatorias) que implementa el bucle clásico **`Percepción (LiDAR 2D) → Mapa de Creencias → Planificación Óptima A* → Actuación → Replanificación Dinámica`**, junto con una **interfaz web Canvas HTML5 animada e interactiva**.

## Ciclo Agéntico del Robot

```mermaid
flowchart LR
    ENV["Entorno Real (Estanterías + Obstáculos Dinámicos Ocultos)"] --> LIDAR["Percepción: Sensor LiDAR 2D (Raycasting 16 rayos)"]
    LIDAR --> MAP["Actualización de Mapa de Creencias (known_grid)"]
    MAP --> CHK{"¿Obstáculo bloquea ruta actual?"}
    CHK -->|"Sí"| ASTAR["Replanificación Óptima A* (Heurística Manhattan)"]
    CHK -->|"No"| MOVE["Actuación: Avanzar al Siguiente Waypoint"]
    ASTAR --> MOVE
    MOVE --> GOAL{"¿Destino alcanzado?"}
    GOAL -->|"No"| LIDAR
    GOAL -->|"Sí"| DONE["GOAL_REACHED + Telemetría Completa"]
```

## Características Principales

- **Planificación óptima A\*** (`heapq` + heurística Manhattan) con registro de nodos explorados.
- **Sensor LiDAR 2D simulado explícitamente** (16 rayos radiales con rango configurable de `2` a `7` celdas): el robot **no hace trampa** — solo descubre obstáculos imprevistos (pallets/montacargas) cuando entran en su radio de percepción.
- **Simulador Canvas HTML5 interactivo (`http://127.0.0.1:8097`)**:
  - 3 escenarios de bodega/planta (`Bodega Logística`, `Corredor con Barrera Oculta`, `Planta Multi-Ruta`).
  - **Haz clic en cualquier celda del mapa** para agregar o quitar obstáculos dinámicos y ver al robot replanificar en vivo.
  - Controles `Play / Pausa`, `Siguiente Paso`, `Ver Ruta Final` y bitácora completa de telemetría.

## Inicio Rápido

Requiere únicamente **Python 3.9+** (cero paquetes externos).

```bash
# 1. Ejecutar los 3 mapas con trayectoria ASCII en terminal
python3 -m src.cli --demo

# 2. Levantar el Simulador Web Canvas animado (sin clave)
python3 -m src.server --port 8097
```

Abre `http://127.0.0.1:8097` en tu navegador.

### Pruebas Automatizadas

```bash
python3 -m unittest discover -s tests -v
```

> Consulta detalles técnicos de A*, raycasting LiDAR y contratos HTTP en [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).
