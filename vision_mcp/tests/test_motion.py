"""Checks motion tracking on a simulated robot drive with known answers.

    .venv/bin/python tests/test_motion.py [trail.jpg] [filmstrip.jpg]
"""

import json
import math
import sys
import tempfile
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import kinect_mcp as k
import motion
from test_fieldcal import make_scene


def test_summarize_logic():
    rng = np.random.default_rng(0)
    # Standing still with 3 mm jitter for 5 s: must not count as movement.
    still = [
        motion.Observation(i, 100 + i * 0.2, {0: motion.MarkerSample((900, 500), 0.3 + rng.normal(0, 0.003), 1.0 + rng.normal(0, 0.003), 0.1, 90 + rng.normal(0, 1))})
        for i in range(25)
    ]
    m = motion.summarize(still)["markers"][0]
    assert m["moved"] is False and m["turned"] is False and m["path_length_m"] == 0.0, m

    # Turn on the spot from 350 to 20 degrees (through 0): +30, not -330.
    spin = [motion.Observation(i, 100 + i * 0.2, {0: motion.MarkerSample((900, 500), 0.3, 1.0, 0.1, (350 + i * 3) % 360)}) for i in range(11)]
    m = motion.summarize(spin)["markers"][0]
    assert m["moved"] is False and m["turned"] is True and abs(m["heading_change_deg"] - 30) < 0.5, m

    # Out and back: no net displacement, but a real path.
    xs = list(np.linspace(0, 0.3, 10)) + list(np.linspace(0.3, 0, 10))
    loop = [motion.Observation(i, 100 + i * 0.2, {0: motion.MarkerSample((900, 500), x, 1.0, 0.1, 0.0)}) for i, x in enumerate(xs)]
    m = motion.summarize(loop)["markers"][0]
    assert m["moved"] is True and m["displacement_m"] < 0.01 and abs(m["path_length_m"] - 0.6) < 0.05, m

    # Marker hidden half the time; empty input.
    half = [motion.Observation(i, 100 + i * 0.2, {0: motion.MarkerSample((900, 500), 0.1 * i, 1.0, 0.1, 0.0)} if i % 2 == 0 else {}) for i in range(10)]
    assert motion.summarize(half)["markers"][0]["visible_share"] == 0.5
    assert motion.summarize([]) == {"samples": 0, "markers": []}
    print("summarize logic ok")


def test_end_to_end(trail_path=None, strip_path=None):
    """Simulated camera frames -> marker detection -> history -> motion_history tool output."""
    k.CAL_PATH = Path(tempfile.mkdtemp()) / "calibration.json"
    k.history = motion.History(max_seconds=60)
    color0, depth0 = make_scene(0.62, 35.0, (-0.20, 0.80), 90.0)
    cal, _ = k.fc.calibrate(depth0, k.intrinsics())
    cal.save(k.CAL_PATH)

    # Drive from (-0.20, 0.80) to (0.30, 1.10) over 6 s while turning from 90 to 30 degrees.
    n, t_start = 7, time.time() - 6.0
    last = None
    for i in range(n):
        a = i / (n - 1)
        xy = (-0.20 + 0.50 * a, 0.80 + 0.30 * a)
        color, depth = make_scene(0.62, 35.0, xy, 90.0 - 60.0 * a)
        last = (100 + i * 15, t_start + i, color, depth)
        k.observe(last)
    k.camera.latest = lambda wait_s=6.0: last

    out = k._motion_history(60.0, None, "trail")
    summary = json.loads(out[0])
    m = summary["markers"][0]
    print(json.dumps({key: m[key] for key in m if key != "path"}))
    print("path:", m["path"])
    assert summary["samples"] == n and m["id"] == 0 and m["moved"] and m["turned"]
    assert abs(m["start"]["x"] + 0.20) < 0.015 and abs(m["start"]["y"] - 0.80) < 0.015, m["start"]
    assert abs(m["end"]["x"] - 0.30) < 0.015 and abs(m["end"]["y"] - 1.10) < 0.015, m["end"]
    assert abs(m["displacement_m"] - math.hypot(0.5, 0.3)) < 0.02, m["displacement_m"]
    assert abs(m["displacement_direction_deg"] - math.degrees(math.atan2(0.3, 0.5))) < 3
    assert abs(m["heading_change_deg"] + 60) < 4, m["heading_change_deg"]
    assert abs(m["average_speed_m_s"] - math.hypot(0.5, 0.3) / 6) < 0.02, m["average_speed_m_s"]
    if trail_path:
        Path(trail_path).write_bytes(out[1].data)

    # since_frame_id keeps only the later part.
    later = json.loads(k._motion_history(10.0, 145, "none")[0])
    assert later["from_frame_id"] == 145 and later["samples"] == 4, later
    # Asking from before the start of the memory is flagged.
    k.history = motion.History(max_seconds=2.5)
    for i in range(n):
        k.history.add(motion.Observation(100 + i * 15, t_start + i, {}))
    assert "warning" in json.loads(k._motion_history(10.0, 100, "none")[0])

    k.history = motion.History(max_seconds=60)
    for i in range(n):
        k.history.add(motion.Observation(100 + i * 15, t_start + i, {}), last[2])
    strip = k._motion_history(60.0, None, "filmstrip")
    assert len(strip) == 2
    if strip_path:
        Path(strip_path).write_bytes(strip[1].data)
    print("end to end ok")


if __name__ == "__main__":
    test_summarize_logic()
    test_end_to_end(*sys.argv[1:3])
    print("ALL OK")
