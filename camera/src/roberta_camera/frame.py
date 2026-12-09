"""Interface contract between the camera and everything that consumes it."""

from __future__ import annotations

import io
import time
from dataclasses import dataclass, field
from typing import Protocol

import numpy as np
from PIL import Image


@dataclass(frozen=True)
class Frame:
    """One synchronised snapshot of the play area.

    color: HxWx3 uint8, RGB
    depth: HxW float32, distance in millimetres (0 = no measurement)
    """

    color: np.ndarray
    depth: np.ndarray
    timestamp: float = field(default_factory=time.time)

    def color_png(self) -> bytes:
        buf = io.BytesIO()
        Image.fromarray(self.color, mode="RGB").save(buf, format="PNG")
        return buf.getvalue()


class Camera(Protocol):
    def get_frame(self) -> Frame: ...

    def close(self) -> None: ...
