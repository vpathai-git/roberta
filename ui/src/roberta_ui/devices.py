"""Pick real hardware or fakes. ROBERTA_FAKE=1 runs without Kinect and EV3."""

from __future__ import annotations

import os
from functools import cache

from roberta_camera import Camera, FakeCamera
from roberta_control import FakeRobot, Robot, TcpRobot


def use_fakes() -> bool:
    return os.environ.get("ROBERTA_FAKE", "0") == "1"


@cache
def camera() -> Camera:
    if use_fakes():
        return FakeCamera()
    from roberta_camera.kinect import KinectCamera

    return KinectCamera()


@cache
def robot() -> Robot:
    if use_fakes():
        return FakeRobot()
    return TcpRobot(host=os.environ.get("ROBERTA_EV3_HOST", "ev3dev.local"))
