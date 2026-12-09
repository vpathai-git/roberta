"""Hardware-free camera so UI/MCP work can start before the Kinect runs."""

from __future__ import annotations

import numpy as np

from roberta_camera.frame import Frame


class FakeCamera:
    """Renders a grey table with a few coloured blocks, seen from 1 m above."""

    def __init__(self, width: int = 640, height: int = 480) -> None:
        self.width = width
        self.height = height

    def get_frame(self) -> Frame:
        color = np.full((self.height, self.width, 3), 180, dtype=np.uint8)
        depth = np.full((self.height, self.width), 1000.0, dtype=np.float32)
        blocks = [((100, 100), (255, 0, 0)), ((300, 200), (0, 200, 0)), ((450, 320), (0, 0, 255))]
        for (x, y), rgb in blocks:
            color[y : y + 40, x : x + 40] = rgb
            depth[y : y + 40, x : x + 40] = 960.0  # 4 cm tall
        return Frame(color=color, depth=depth)

    def close(self) -> None:
        pass
