"""Pruebas HTTP reales del simulador web de IARobotica."""

from __future__ import annotations

import json
import os
import threading
import unittest
import urllib.error
import urllib.request

from src.server import create_server


def _http(url: str, *, method: str = "GET", payload: dict | None = None) -> tuple[int, dict | str]:
    headers: dict[str, str] = {}
    body = None
    if payload is not None:
        body = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(url, data=body, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            raw = resp.read().decode("utf-8")
            ctype = resp.headers.get("Content-Type", "")
            return resp.status, json.loads(raw) if "application/json" in ctype else raw
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read().decode("utf-8"))


class TestRoboticsServer(unittest.TestCase):
    def setUp(self) -> None:
        os.environ["ROBOT_QUIET_LOGS"] = "1"
        self.server = create_server(host="127.0.0.1", port=0)
        self.base_url = f"http://127.0.0.1:{self.server.server_address[1]}"
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self) -> None:
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)

    def test_ui_scenarios_and_simulate_endpoint(self) -> None:
        st, html = _http(f"{self.base_url}/")
        self.assertEqual(st, 200)
        self.assertIn("IARobotica", html)

        sst, sc = _http(f"{self.base_url}/api/scenarios")
        self.assertEqual(sst, 200)
        self.assertEqual(len(sc["scenarios"]), 3)

        sim_st, data = _http(
            f"{self.base_url}/api/simulate",
            method="POST",
            payload={"scenario_id": "bodega_estanterias", "sensor_range": 4},
        )
        self.assertEqual(sim_st, 200)
        self.assertEqual(data["simulation"]["status"], "GOAL_REACHED")
        self.assertGreaterEqual(data["simulation"]["metrics"]["replan_count"], 1)

        bad_st, _ = _http(
            f"{self.base_url}/api/simulate",
            method="POST",
            payload={"scenario_id": "no_existe"},
        )
        self.assertEqual(bad_st, 400)


if __name__ == "__main__":
    unittest.main()
