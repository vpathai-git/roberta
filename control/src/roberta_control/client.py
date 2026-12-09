"""Interface contract for steering the robot, plus the TCP client."""

from __future__ import annotations

import json
import socket
from typing import Any, Protocol


class CommandRefused(RuntimeError):
    """The EV3 refused the command (e.g. reason 'edge')."""


class Robot(Protocol):
    def drive(self, left: int, right: int, ms: int = 500) -> None:
        """Wheel speeds in percent, -100..100. Positive = forward."""

    def stop(self) -> None: ...

    def status(self) -> dict[str, Any]: ...


class TcpRobot:
    """Talks JSON lines to control/ev3/service.py."""

    def __init__(self, host: str = "ev3dev.local", port: int = 9000, timeout: float = 2.0) -> None:
        self._sock = socket.create_connection((host, port), timeout=timeout)
        self._file = self._sock.makefile("rw", encoding="utf-8", newline="\n")

    def _call(self, payload: dict[str, Any]) -> dict[str, Any]:
        self._file.write(json.dumps(payload) + "\n")
        self._file.flush()
        reply = json.loads(self._file.readline())
        if not reply.get("ok"):
            raise CommandRefused(reply.get("error", "unknown"))
        return reply

    def drive(self, left: int, right: int, ms: int = 500) -> None:
        self._call({"cmd": "drive", "left": left, "right": right, "ms": ms})

    def stop(self) -> None:
        self._call({"cmd": "stop"})

    def status(self) -> dict[str, Any]:
        return self._call({"cmd": "status"})

    def close(self) -> None:
        self._file.close()
        self._sock.close()
