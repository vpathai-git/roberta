from fastapi.testclient import TestClient

from roberta_ui import devices
from roberta_ui.web import app

client = TestClient(app)


def test_image_and_status():
    assert client.get("/api/image.png").content.startswith(b"\x89PNG")
    assert client.get("/api/status").json()["edge"] is False


def test_drive_refused_at_edge_returns_409():
    devices.robot().edge_detected = True
    assert client.post("/api/drive", json={"left": 50, "right": 50}).status_code == 409
    assert client.post("/api/drive", json={"left": -50, "right": -50}).status_code == 200


def test_drive_validates_range():
    assert client.post("/api/drive", json={"left": 500, "right": 0}).status_code == 422
