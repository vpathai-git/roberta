import pytest

from roberta_control import CommandRefused, FakeRobot


def test_fake_robot_refuses_forward_at_edge():
    robot = FakeRobot(edge_detected=True)
    with pytest.raises(CommandRefused):
        robot.drive(30, 30)
    robot.drive(-30, -30)
    assert robot.log == [{"cmd": "drive", "left": -30, "right": -30, "ms": 500}]
