"""Edge lock rules of the EV3 service (control/ev3/safety.py)."""

import importlib.util
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    "ev3_safety", Path(__file__).resolve().parents[1] / "ev3" / "safety.py"
)
safety = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(safety)


@pytest.mark.parametrize(
    ("left", "right", "allowed"),
    [
        (50, 50, False),  # straight ahead
        (50, -50, False),  # pivot, one wheel forward
        (0, 30, False),
        (-50, -50, True),  # reversing always works
        (0, 0, True),
    ],
)
def test_edge_blocks_any_forward_wheel(left, right, allowed):
    ok, _ = safety.is_allowed({"cmd": "drive", "left": left, "right": right}, edge_detected=True)
    assert ok is allowed


def test_no_edge_everything_allowed():
    assert safety.is_allowed({"cmd": "drive", "left": 100, "right": 100}, edge_detected=False)[0]


def test_edge_lock_off_lets_robot_fall():
    assert safety.is_allowed({"cmd": "drive", "left": 100, "right": 100}, True, edge_lock=False)[0]


def test_stop_always_allowed():
    assert safety.is_allowed({"cmd": "stop"}, edge_detected=True)[0]
