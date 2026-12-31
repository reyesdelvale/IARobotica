"""Micro-servicio HTTP e interfaz Canvas interactiva para IARobotica (A* + LiDAR 2D)."""

from __future__ import annotations

import argparse
import json
import os
import sys
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

from .maps import SCENARIOS, get_scenario
from .planner import run_robot_navigation

MAX_BODY_BYTES = 64 * 1024
WEB_INDEX_PATH = Path(__file__).resolve().parent.parent / "web" / "index.html"


def _parse_points(raw: Any) -> list[tuple[int, int]]:
    if raw is None:
        return []
    if not isinstance(raw, list) or len(raw) > 200:
        raise ValueError("Lista de obstáculos inválida.")
    pts: list[tuple[int, int]] = []
    for item in raw:
        if not isinstance(item, list) or len(item) != 2:
            raise ValueError("Cada obstáculo debe ser [fila, columna].")
        pts.append((int(item[0]), int(item[1])))
    return pts


def make_handler(*, index_path: Path = WEB_INDEX_PATH) -> type[BaseHTTPRequestHandler]:
    class RoboticsRequestHandler(BaseHTTPRequestHandler):
        server_version = "IARoboticaHTTP/1.0"

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            if os.environ.get("ROBOT_QUIET_LOGS") == "1":
                return
            super().log_message(format, *args)

        def _send_security_headers(self, *, is_html: bool = False) -> None:
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            if is_html:
                self.send_header(
                    "Content-Security-Policy",
                    "default-src 'self'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; img-src 'self' data:;",
                )

        def _send_json(self, status: HTTPStatus, payload: dict[str, Any]) -> None:
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self._send_security_headers()
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in {"/", "/index.html"}:
                if not index_path.is_file():
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": "Interfaz web no encontrada."})
                    return
                html = index_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self._send_security_headers(is_html=True)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
                return

            if path == "/api/scenarios":
                self._send_json(
                    HTTPStatus.OK,
                    {
                        "service": "iarobotica-astar-lidar",
                        "scenarios": [sc.to_meta() for sc in SCENARIOS.values()],
                    },
                )
                return

            self._send_json(HTTPStatus.NOT_FOUND, {"error": "Ruta no encontrada."})

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path != "/api/simulate":
                self._send_json(HTTPStatus.NOT_FOUND, {"error": "Ruta no encontrada."})
                return

            raw_length = self.headers.get("Content-Length")
            if raw_length is None:
                self._send_json(HTTPStatus.LENGTH_REQUIRED, {"error": "Falta Content-Length."})
                return
            try:
                content_length = int(raw_length)
            except ValueError:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Content-Length inválido."})
                return
            if content_length <= 0 or content_length > MAX_BODY_BYTES:
                status = HTTPStatus.REQUEST_ENTITY_TOO_LARGE if content_length > MAX_BODY_BYTES else HTTPStatus.BAD_REQUEST
                self._send_json(status, {"error": "Payload fuera de rango."})
                return

            try:
                payload = json.loads(self.rfile.read(content_length).decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "JSON UTF-8 inválido."})
                return

            if not isinstance(payload, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "El JSON raíz debe ser un objeto."})
                return

            scenario_id = str(payload.get("scenario_id") or "bodega_estanterias")
            try:
                scenario = get_scenario(scenario_id)
                sensor_range = int(payload.get("sensor_range", 4))
                if sensor_range < 2 or sensor_range > 8:
                    raise ValueError("sensor_range debe estar entre 2 y 8.")
                extra = _parse_points(payload.get("extra_dynamic_obstacles"))
                removed = _parse_points(payload.get("removed_dynamic_obstacles"))
            except ValueError as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return

            sim = run_robot_navigation(
                scenario,
                extra_dynamic_obstacles=extra,
                removed_dynamic_obstacles=removed,
                sensor_range=sensor_range,
            )
            self._send_json(HTTPStatus.OK, {"simulation": sim})

    return RoboticsRequestHandler


def create_server(host: str = "127.0.0.1", port: int = 8097) -> ThreadingHTTPServer:
    return ThreadingHTTPServer((host, port), make_handler())


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python3 -m src.server",
        description="Levanta el simulador web Canvas del Robot Autónomo A* + LiDAR 2D.",
    )
    parser.add_argument("--host", default=os.environ.get("HOST", "127.0.0.1"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORT", "8097")))
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    server = create_server(host=args.host, port=args.port)
    actual_port = server.server_address[1]
    print(f"IARobotica (Robot Autónomo A* + LiDAR) activo en http://{args.host}:{actual_port}")
    print("Presiona Ctrl+C para detener el servidor.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nServidor detenido.")
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
