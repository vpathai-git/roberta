"""Hardware-free robot for UI/MCP development. Mirrors the EV3 edge rule."""

from __future__ import annotations

from typing import Any

from roberta_control.client import CommandRefused


class FakeRobot:
    def __init__(self, edge_detected: bool = False) -> None:
        self.edge_detected = edge_detected
        self.log: list[dict[str, Any]] = []

    def drive(self, left: int, right: int, ms: int = 500) -> None:
        if self.edge_detected and (left > 0 or right > 0):
            raise CommandRefused("edge")
        self.log.append({"cmd": "drive", "left": left, "right": right, "ms": ms})

    def stop(self) -> None:
        self.log.append({"cmd": "stop"})

    def status(self) -> dict[str, Any]:
        return {"ok": True, "edge": self.edge_detected, "edge_lock": True}
