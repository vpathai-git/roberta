"""Short rolling memory of where the ArUco markers (the robot) have been.

The server records a few observations per second; `summarize` turns a time window
into one compact description of the movement, so a client can ask "what happened
since frame N?" without comparing snapshots itself.
"""

from __future__ import annotations

import math
import threading
from collections import deque
from dataclasses import dataclass, field

import cv2
import numpy as np

MIN_MOVE_M = 0.02  # below this, depth and detection jitter cannot be told apart from movement
MIN_TURN_DEG = 5.0
PATH_STEP_M = 0.01  # path length only counts steps longer than this, so jitter does not add up
KEYFRAME_SIZE = (480, 270)


@dataclass
class MarkerSample:
    center_px: tuple[float, float]  # sensor pixels (1920x1080)
    x: float | None = None  # field metres; None without depth or calibration
    y: float | None = None
    height: float | None = None
    heading_deg: float | None = None


@dataclass
class Observation:
    frame_id: int
    t: float  # unix seconds
    markers: dict[int, MarkerSample] = field(default_factory=dict)


class History:
    """Thread-safe rolling window of observations plus about one small keyframe per second."""

    def __init__(self, max_seconds: float = 60.0, keyframe_every_s: float = 1.0) -> None:
        self.max_seconds = max_seconds
        self.keyframe_every_s = keyframe_every_s
        self._lock = threading.Lock()
        self._obs: deque[Observation] = deque()
        self._keyframes: deque[tuple[int, float, np.ndarray]] = deque()

    def add(self, obs: Observation, color_bgr: np.ndarray | None = None) -> None:
        with self._lock:
            if self._obs and obs.frame_id <= self._obs[-1].frame_id:
                return
            self._obs.append(obs)
            if color_bgr is not None and (not self._keyframes or obs.t - self._keyframes[-1][1] >= self.keyframe_every_s):
                small = cv2.resize(color_bgr, KEYFRAME_SIZE, interpolation=cv2.INTER_AREA)
                self._keyframes.append((obs.frame_id, obs.t, small))
            cutoff = obs.t - self.max_seconds
            while self._obs and self._obs[0].t < cutoff:
                self._obs.popleft()
            while self._keyframes and self._keyframes[0][1] < cutoff:
                self._keyframes.popleft()

    def window(self, seconds: float | None = None, since_frame_id: int | None = None):
        """Observations and keyframes after `since_frame_id`, or within the last `seconds`."""
        with self._lock:
            obs, keys = list(self._obs), list(self._keyframes)
        if not obs:
            return [], []
        if since_frame_id is not None:
            keep = lambda frame_id, t: frame_id >= since_frame_id  # noqa: E731
        else:
            start = obs[-1].t - (seconds if seconds is not None else self.max_seconds)
            keep = lambda frame_id, t: t >= start  # noqa: E731
        return [o for o in obs if keep(o.frame_id, o.t)], [k for k in keys if keep(k[0], k[1])]

    def span(self) -> tuple[int, int, float] | None:
        """(oldest frame_id, newest frame_id, seconds covered), or None when empty."""
        with self._lock:
            if not self._obs:
                return None
            return self._obs[0].frame_id, self._obs[-1].frame_id, self._obs[-1].t - self._obs[0].t


def _angle_diff(a: float, b: float) -> float:
    """Signed smallest rotation from a to b, in degrees (-180, 180]."""
    return (b - a + 180.0) % 360.0 - 180.0


def _median_pose(samples: list[tuple[float, MarkerSample]]) -> dict:
    """Robust pose from a few neighbouring samples (start or end of a window)."""
    xs = [s.x for _, s in samples if s.x is not None]
    ys = [s.y for _, s in samples if s.y is not None]
    heads = [s.heading_deg for _, s in samples if s.heading_deg is not None]
    heading = None
    if heads:  # circular mean
        heading = math.degrees(math.atan2(sum(math.sin(math.radians(h)) for h in heads), sum(math.cos(math.radians(h)) for h in heads))) % 360.0
    return {
        "x": round(float(np.median(xs)), 3) if xs else None,
        "y": round(float(np.median(ys)), 3) if ys else None,
        "heading_deg": round(heading, 1) if heading is not None else None,
    }


def summarize(observations: list[Observation], max_points: int = 20) -> dict:
    """Describe what each marker did over the given observations."""
    if not observations:
        return {"samples": 0, "markers": []}
    t0, t1 = observations[0].t, observations[-1].t
    ids = sorted({mid for o in observations for mid in o.markers})
    out = []
    for mid in ids:
        seen = [(o.t, o.markers[mid]) for o in observations if mid in o.markers]
        located = [(t, s) for t, s in seen if s.x is not None and s.y is not None]
        entry: dict = {
            "id": mid,
            "seen_in_samples": len(seen),
            "visible_share": round(len(seen) / len(observations), 2),
            "first_seen_s": round(seen[0][0] - t0, 2),
            "last_seen_s": round(seen[-1][0] - t0, 2),
        }
        if len(located) < 2:
            entry["note"] = "not enough located samples (no depth reading, or the field is not calibrated)"
            out.append(entry)
            continue

        # Start and end pose: average over neighbouring samples only while the marker has not
        # yet moved away, so jitter is smoothed without pulling a moving marker's endpoints inwards.
        def settled(anchor_t: float, anchor: MarkerSample) -> list[tuple[float, MarkerSample]]:
            return [
                (t, s)
                for t, s in located
                if abs(t - anchor_t) <= 0.5 and math.hypot(s.x - anchor.x, s.y - anchor.y) < MIN_MOVE_M / 2
            ]

        start, end = _median_pose(settled(*located[0])), _median_pose(settled(*located[-1]))
        dx, dy = end["x"] - start["x"], end["y"] - start["y"]
        displacement = math.hypot(dx, dy)

        # Path length and peak speed over steps that are clearly more than jitter.
        path, peak, anchor_t, anchor = 0.0, 0.0, located[0][0], located[0][1]
        for t, s in located[1:]:
            step = math.hypot(s.x - anchor.x, s.y - anchor.y)
            if step >= PATH_STEP_M:
                path += step
                if t > anchor_t:
                    peak = max(peak, step / (t - anchor_t))
                anchor_t, anchor = t, s
        path = max(path, displacement)

        # Net rotation, following the heading through every sample so turns past 180 degrees count.
        headed = [s.heading_deg for _, s in located if s.heading_deg is not None]
        turn = sum(_angle_diff(a, b) for a, b in zip(headed, headed[1:])) if len(headed) >= 2 else None

        duration = located[-1][0] - located[0][0]
        moved = displacement >= MIN_MOVE_M or path >= 2 * MIN_MOVE_M
        turned = turn is not None and abs(turn) >= MIN_TURN_DEG
        entry.update(
            {
                "moved": moved,
                "turned": turned,
                "start": start,
                "end": end,
                "displacement_m": round(displacement, 3),
                "displacement_direction_deg": round(math.degrees(math.atan2(dy, dx)) % 360.0, 1) if moved else None,
                "path_length_m": round(path, 3) if moved else 0.0,
                "average_speed_m_s": round(path / duration, 3) if moved and duration > 0 else 0.0,
                "peak_speed_m_s": round(peak, 3) if moved else 0.0,
                "heading_change_deg": round(turn, 1) if turn is not None else None,
            }
        )
        stride = max(1, math.ceil(len(located) / max_points))
        thinned = located[::stride]
        if thinned[-1] is not located[-1]:
            thinned.append(located[-1])
        entry["path"] = [
            [round(t - t0, 2), round(s.x, 3), round(s.y, 3), None if s.heading_deg is None else round(s.heading_deg)]
            for t, s in thinned
        ]
        out.append(entry)
    return {
        "from_frame_id": observations[0].frame_id,
        "to_frame_id": observations[-1].frame_id,
        "seconds": round(t1 - t0, 2),
        "samples": len(observations),
        "path_columns": ["seconds_from_start", "x", "y", "heading_deg"],
        "markers": out,
    }


_COLOURS = [(0, 220, 255), (255, 160, 0), (255, 0, 255), (0, 255, 0), (0, 128, 255)]


def draw_trail(image_bgr: np.ndarray, observations: list[Observation], sensor_to_image: float) -> np.ndarray:
    """Draw each marker's path on an image; `sensor_to_image` scales sensor pixels to image pixels.

    Hollow circle = where it started, filled circle = where it is now.
    """
    img = image_bgr.copy()
    ids = sorted({mid for o in observations for mid in o.markers})
    for i, mid in enumerate(ids):
        colour = _COLOURS[i % len(_COLOURS)]
        pts = [
            (int(o.markers[mid].center_px[0] * sensor_to_image), int(o.markers[mid].center_px[1] * sensor_to_image))
            for o in observations
            if mid in o.markers
        ]
        if not pts:
            continue
        for a, b in zip(pts, pts[1:]):
            cv2.line(img, a, b, (0, 0, 0), 6, cv2.LINE_AA)
        for a, b in zip(pts, pts[1:]):
            cv2.line(img, a, b, colour, 3, cv2.LINE_AA)
        cv2.circle(img, pts[0], 10, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.circle(img, pts[0], 10, colour, 2, cv2.LINE_AA)
        cv2.circle(img, pts[-1], 9, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(img, pts[-1], 7, colour, -1, cv2.LINE_AA)
        label = f"marker {mid}"
        org = (pts[-1][0] + 14, pts[-1][1] - 10)
        cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.putText(img, label, org, cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2, cv2.LINE_AA)
    return img


def filmstrip(keyframes: list[tuple[int, float, np.ndarray]], max_frames: int = 8, columns: int = 4) -> np.ndarray | None:
    """Grid of evenly spaced keyframes, oldest first, each labelled with seconds before the newest."""
    if not keyframes:
        return None
    if len(keyframes) > max_frames:
        picks = np.linspace(0, len(keyframes) - 1, max_frames).round().astype(int)
        keyframes = [keyframes[i] for i in picks]
    t_end = keyframes[-1][1]
    w, h = KEYFRAME_SIZE
    rows = math.ceil(len(keyframes) / columns)
    sheet = np.zeros((rows * h, min(columns, len(keyframes)) * w, 3), np.uint8)
    for i, (frame_id, t, small) in enumerate(keyframes):
        tile = small.copy()
        label = f"{t - t_end:+.1f}s  frame {frame_id}" if t != t_end else f"now  frame {frame_id}"
        cv2.rectangle(tile, (0, 0), (w, 26), (0, 0, 0), -1)
        cv2.putText(tile, label, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        r, c = divmod(i, columns)
        sheet[r * h : (r + 1) * h, c * w : (c + 1) * w] = tile
    return sheet
