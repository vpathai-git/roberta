"""Real Kinect v2 camera. TODO (Task 3).

Driver candidate: libfreenect2 (Apache-2.0 option of its dual licence) with a
Python binding. Check the binding's licence before adding it as a dependency
(permissive only: MIT / BSD / Apache-2.0).
"""

from __future__ import annotations

from roberta_camera.frame import Frame


class KinectCamera:
    def __init__(self) -> None:
        raise NotImplementedError("Kinect v2 driver not wired up yet - use FakeCamera")

    def get_frame(self) -> Frame:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError
