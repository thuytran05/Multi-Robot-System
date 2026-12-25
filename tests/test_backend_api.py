"""FastAPI Backend REST & WebSocket automated tests."""

import os
from pathlib import Path
import sys

os.environ["AMR_DISABLE_ROS_BRIDGE"] = "true"
os.environ["AMR_CONFIG_DIR"] = str(Path(__file__).resolve().parent.parent / "config")
os.environ["AMR_DATA_DIR"] = "/tmp/warehouse_amr_test_logs"

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "backend"))

from fastapi.testclient import TestClient
from app.main import app


def test_rest_endpoints():
    with TestClient(app) as client:
        r = client.get("/api/health")
        assert r.status_code == 200
        data = r.json()
        assert data["status"] == "ok"
        assert "system_metrics" in data

        layout = client.get("/api/layout").json()
        assert layout["warehouse"]["width"] == 20.0
        assert layout["warehouse"]["height"] == 15.0
        assert len(layout["stations"]) >= 12

        for endpoint in ["/api/fleet", "/api/robots", "/api/tasks", "/api/traffic", "/api/charging", "/api/analytics", "/api/logs", "/api/settings"]:
            resp = client.get(endpoint)
            assert resp.status_code == 200, f"Failed {endpoint}"

        settings = client.get("/api/settings").json()
        assert "E-stop" in settings["safety_notice"]
        assert "standard_5" in settings["available_profiles"]

        # Control endpoints honestly report ROS offline rather than faking success
        stop_resp = client.post("/api/fleet/stop")
        assert stop_resp.status_code == 200
        assert stop_resp.json()["success"] is False


def test_websocket_stream():
    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            payload = ws.receive_json()
            assert "robots" in payload
            assert "traffic" in payload
            assert "task_metrics" in payload
            assert payload["simulation_live"] is False
