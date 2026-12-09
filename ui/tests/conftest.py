import pytest

from roberta_ui import devices


@pytest.fixture(autouse=True)
def fakes(monkeypatch):
    monkeypatch.setenv("ROBERTA_FAKE", "1")
    devices.camera.cache_clear()
    devices.robot.cache_clear()
    yield
    devices.camera.cache_clear()
    devices.robot.cache_clear()
