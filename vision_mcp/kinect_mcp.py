"""MCP server giving an agent single snapshots and object detections from a Kinect v2.

No stream is exposed. The server keeps only the newest frame in memory and each
tool call works on that one frame.

Register with Claude Code:
    claude mcp add kinect -- <project>/.venv/bin/python <project>/kinect_mcp.py
"""

from __future__ import annotations

import json
import os
import sys
import threading
import time
from contextlib import asynccontextmanager
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# Keep every cache inside the project folder (same as env.sh) even when the
# server is launched by an MCP client that has not sourced it.
for _k, _v in {
    "YOLO_CONFIG_DIR": ROOT / ".cache" / "ultralytics",
    "TORCH_HOME": ROOT / ".cache" / "torch",
    "HF_HOME": ROOT / ".cache" / "huggingface",
    "MPLCONFIGDIR": ROOT / ".cache" / "matplotlib",
    "XDG_CACHE_HOME": ROOT / ".cache",
}.items():
    os.environ.setdefault(_k, str(_v))

import anyio
import cv2
import numpy as np
from mcp.server.mcpserver import Image, MCPServer
from mcp.server.mcpserver.exceptions import ToolError

import fieldcal as fc
import motion
from kinect2 import COLOR_H, COLOR_W, Kinect2

MODEL_PATH = Path(os.environ.get("KINECT_MCP_MODEL", ROOT / ".cache" / "models" / "yolo11n.pt"))
OUT_W, OUT_H = 1280, 720  # size of every image handed to the agent
SCALE = COLOR_W / OUT_W  # image pixel -> sensor pixel
JPEG_QUALITY = 80
STALE_AFTER_S = 1.0
DEPTH_MIN_MM, DEPTH_MAX_MM = 500.0, 4500.0
CAL_PATH = ROOT / "calibration.json"
CAL_FRAMES = 15
HISTORY_SECONDS = 60.0
HISTORY_RATE_HZ = 5.0


def log(msg: str) -> None:
    print(f"[kinect-mcp] {msg}", file=sys.stderr, flush=True)


class Camera:
    """Owns the Kinect on a background thread and keeps the newest frame."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._have_frame = threading.Event()
        self._stop = threading.Event()
        self._latest: tuple[int, float, np.ndarray, np.ndarray] | None = None
        self._thread = threading.Thread(target=self._run, name="kinect-capture", daemon=True)
        self.error: str | None = "starting"
        self.serial: str | None = None
        self.intrinsics: tuple[float, float, float, float] | None = None
        self.fps = 0.0

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5)

    def _run(self) -> None:
        frame_id = 0
        while not self._stop.is_set():
            kinect = Kinect2()
            try:
                kinect.open()
            except Exception as exc:  # not plugged in, or held by another program
                self.error = str(exc)
                self._stop.wait(2.0)
                continue
            try:
                self.serial = kinect.serial
                self.intrinsics = kinect.color_intrinsics
                self.error = None
                log(f"Kinect {self.serial} streaming")
                last = time.monotonic()
                while not self._stop.is_set():
                    frame = kinect.grab(timeout_ms=2000)
                    now = time.monotonic()
                    inst = 1.0 / max(now - last, 1e-6)
                    self.fps = inst if self.fps == 0 else self.fps * 0.9 + inst * 0.1
                    last = now
                    frame_id += 1
                    with self._lock:
                        self._latest = (frame_id, time.time(), frame.color, frame.depth_on_color)
                    self._have_frame.set()
            except Exception as exc:
                self.error = f"capture stopped: {exc}"
                log(self.error)
            finally:
                kinect.close()
                self.fps = 0.0
            self._stop.wait(1.0)

    def latest(self, wait_s: float = 6.0) -> tuple[int, float, np.ndarray, np.ndarray]:
        """Newest frame as (frame_id, unix_time, color_bgr, depth_on_color_mm)."""
        deadline = time.monotonic() + wait_s
        while True:
            with self._lock:
                latest = self._latest
            if latest is not None and time.time() - latest[1] <= STALE_AFTER_S:
                return latest
            if time.monotonic() >= deadline:
                raise ToolError(f"No fresh frame from the Kinect ({self.error or 'no frames arriving'}).")
            time.sleep(0.05)


    def burst(self, count: int, wait_s: float = 10.0) -> list[tuple[int, float, np.ndarray, np.ndarray]]:
        """`count` consecutive distinct frames, for averaging out depth noise."""
        frames, last_id, deadline = [], -1, time.monotonic() + wait_s
        while len(frames) < count:
            frame = self.latest()
            if frame[0] != last_id:
                frames.append(frame)
                last_id = frame[0]
            elif time.monotonic() >= deadline:
                raise ToolError("The Kinect stopped delivering frames during the capture.")
            else:
                time.sleep(0.01)
        return frames


class Detector:
    """YOLO model, loaded once in the background so the first call is not slow."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._model = None
        self.device = "cpu"
        self.error: str | None = None
        self.names: dict[int, str] = {}

    def start(self) -> None:
        threading.Thread(target=self._load, name="detector-load", daemon=True).start()

    def _load(self) -> None:
        try:
            import torch
            from ultralytics import YOLO

            self.device = "mps" if torch.backends.mps.is_available() else "cpu"
            MODEL_PATH.parent.mkdir(parents=True, exist_ok=True)
            model = YOLO(str(MODEL_PATH))
            # One throwaway run so the first real call does not pay the warm-up.
            model.predict(np.zeros((OUT_H, OUT_W, 3), np.uint8), device=self.device, verbose=False)
            self._model = model
            self.names = dict(model.names)
            log(f"detector {MODEL_PATH.name} ready on {self.device}")
        except Exception as exc:
            self.error = f"detector failed to load: {exc}"
            log(self.error)
        finally:
            self._ready.set()

    def wait_ready(self) -> None:
        """Block until the model is loaded, so callers can take their frame afterwards."""
        if not self._ready.wait(timeout=120) or self._model is None:
            raise ToolError(self.error or "detector is still loading")

    @property
    def state(self) -> str:
        if not self._ready.is_set():
            return "loading"
        return "error" if self._model is None else "ready"

    def detect(self, color: np.ndarray, min_confidence: float) -> list[tuple[str, float, np.ndarray]]:
        self.wait_ready()
        with self._lock:
            result = self._model.predict(color, device=self.device, imgsz=640, conf=min_confidence, verbose=False)[0]
        boxes = result.boxes
        return [
            (result.names[int(c)], float(p), b)
            for b, c, p in zip(boxes.xyxy.cpu().numpy(), boxes.cls.cpu().numpy(), boxes.conf.cpu().numpy())
        ]


camera = Camera()
detector = Detector()
history = motion.History(max_seconds=HISTORY_SECONDS)
_tracker_stop = threading.Event()


def observe(frame: tuple[int, float, np.ndarray, np.ndarray]) -> motion.Observation:
    """Record where the markers are in one frame."""
    frame_id, captured, color, depth = frame
    obs = motion.Observation(frame_id=frame_id, t=captured)
    for m in fc.find_markers(color, depth, intrinsics(), calibration()):
        f = m["field"]
        obs.markers[m["id"]] = motion.MarkerSample(
            center_px=(float(m["center_px"][0]), float(m["center_px"][1])),
            x=None if f is None else float(f[0]),
            y=None if f is None else float(f[1]),
            height=None if f is None else float(f[2]),
            heading_deg=m["heading_deg"],
        )
    history.add(obs, color)
    return obs


def _track_loop() -> None:
    """Background: note the marker positions a few times per second."""
    period, last_id = 1.0 / HISTORY_RATE_HZ, -1
    while not _tracker_stop.is_set():
        started = time.monotonic()
        with camera._lock:
            frame = camera._latest
        if frame is not None and frame[0] != last_id and time.time() - frame[1] <= STALE_AFTER_S:
            last_id = frame[0]
            try:
                observe(frame)
            except Exception as exc:  # never let tracking take the server down
                log(f"tracking skipped a frame: {exc}")
        _tracker_stop.wait(max(0.0, period - (time.monotonic() - started)))


# ---------- geometry ----------


def depth_in_region(depth: np.ndarray, x1: float, y1: float, x2: float, y2: float) -> float | None:
    """Median depth (mm) in a sensor-pixel rectangle, or None without enough readings."""
    xa, xb = int(max(x1, 0)), int(min(max(x2, x1 + 1), COLOR_W))
    ya, yb = int(max(y1, 0)), int(min(max(y2, y1 + 1), COLOR_H))
    patch = depth[ya:yb, xa:xb]
    if patch.size == 0:
        return None
    valid = patch[np.isfinite(patch)]
    if valid.size < max(5, patch.size * 0.05):
        return None
    return float(np.median(valid))


def intrinsics() -> fc.Intrinsics:
    fx, fy, cx, cy = camera.intrinsics or (1081.4, 1081.4, 959.5, 539.5)
    return fx, fy, (COLOR_W - 1) - cx, cy  # frames are un-mirrored, so the principal point flips too


_cal_cache: tuple[float, fc.Calibration] | None = None


def calibration() -> fc.Calibration | None:
    """The saved field calibration, re-read whenever the file changes."""
    global _cal_cache
    try:
        mtime = CAL_PATH.stat().st_mtime
    except FileNotFoundError:
        _cal_cache = None
        return None
    if _cal_cache is None or _cal_cache[0] != mtime:
        try:
            _cal_cache = (mtime, fc.Calibration.load(CAL_PATH))
        except Exception as exc:
            log(f"ignoring unreadable {CAL_PATH.name}: {exc}")
            return None
    return _cal_cache[1]


def describe_point(p_camera: np.ndarray) -> dict:
    """Distance, camera-relative position and (when calibrated) field position of a 3D point."""
    cal = calibration()
    field = None
    if cal is not None:
        f = cal.to_field(p_camera)
        field = {"x": round(float(f[0]), 3), "y": round(float(f[1]), 3), "height": round(float(f[2]), 3)}
    return {
        "distance_m": round(float(np.linalg.norm(p_camera)), 3),
        "position_m": {
            "x_right": round(float(p_camera[0]), 3),
            "y_up": round(float(p_camera[1]), 3),
            "z_forward": round(float(p_camera[2]), 3),
        },
        "field_m": field,
    }


def locate(depth: np.ndarray, x1: float, y1: float, x2: float, y2: float) -> dict:
    """Distance and position for a sensor-pixel rectangle."""
    z = depth_in_region(depth, x1, y1, x2, y2)
    if z is None:
        return {"distance_m": None, "position_m": None, "field_m": None}
    return describe_point(fc.pixel_to_camera((x1 + x2) / 2, (y1 + y2) / 2, z / 1000.0, intrinsics()))


# ---------- rendering ----------


def frame_meta(frame_id: int, captured: float) -> dict:
    return {
        "frame_id": frame_id,
        "captured_at": datetime.fromtimestamp(captured, timezone.utc).isoformat(timespec="milliseconds"),
        "age_ms": int((time.time() - captured) * 1000),
        "image_size": [OUT_W, OUT_H],
    }


def to_jpeg(image_bgr: np.ndarray) -> Image:
    ok, buf = cv2.imencode(".jpg", image_bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    return Image(data=buf.tobytes(), format="jpeg")


def render_color(color: np.ndarray) -> np.ndarray:
    return cv2.resize(color, (OUT_W, OUT_H), interpolation=cv2.INTER_AREA)


def render_depth(depth: np.ndarray) -> np.ndarray:
    small = cv2.resize(depth, (OUT_W, OUT_H), interpolation=cv2.INTER_NEAREST)
    valid = np.isfinite(small)
    norm = np.clip((np.nan_to_num(small, nan=DEPTH_MIN_MM) - DEPTH_MIN_MM) / (DEPTH_MAX_MM - DEPTH_MIN_MM), 0, 1)
    colored = cv2.applyColorMap((norm * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    colored[~valid] = 0
    return colored


def run_detection(color: np.ndarray, depth: np.ndarray, min_confidence: float, labels: list[str] | None) -> list[dict]:
    wanted = {name.lower() for name in labels} if labels else None
    objects = []
    for label, conf, box in detector.detect(color, min_confidence):
        if wanted is not None and label.lower() not in wanted:
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        w, h = x2 - x1, y2 - y1
        # Depth from the central half of the box, to avoid background at the edges.
        where = locate(depth, x1 + w * 0.25, y1 + h * 0.25, x2 - w * 0.25, y2 - h * 0.25)
        objects.append(
            {
                "label": label,
                "confidence": round(conf, 2),
                "box": [round(x1 / SCALE), round(y1 / SCALE), round(x2 / SCALE), round(y2 / SCALE)],
                "center": [round((x1 + x2) / 2 / SCALE), round((y1 + y2) / 2 / SCALE)],
                **where,
            }
        )
    objects.sort(key=lambda o: o["confidence"], reverse=True)
    return objects


def draw_objects(image: np.ndarray, objects: list[dict]) -> np.ndarray:
    for i, obj in enumerate(objects, start=1):
        x1, y1, x2, y2 = obj["box"]
        dist = f" {obj['distance_m']:.2f}m" if obj["distance_m"] is not None else ""
        text = f"{i} {obj['label']} {obj['confidence']:.2f}{dist}"
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 220, 0), 2)
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
        top = max(y1 - th - 8, 0)
        cv2.rectangle(image, (x1, top), (x1 + tw + 6, top + th + 8), (0, 220, 0), -1)
        cv2.putText(image, text, (x1 + 3, top + th + 3), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    return image


# ---------- MCP server ----------


@asynccontextmanager
async def lifespan(_server: MCPServer):
    camera.start()
    detector.start()
    threading.Thread(target=_track_loop, name="marker-tracking", daemon=True).start()
    try:
        yield
    finally:
        _tracker_stop.set()
        await anyio.to_thread.run_sync(camera.stop)


INSTRUCTIONS = f"""\
Gives single snapshots and object detections from one fixed Kinect v2 camera watching the field. \
There is no video stream: every call returns one moment in time. To judge movement, call again and \
compare results using frame_id and captured_at.

Conventions shared by all tools:
- Images are {OUT_W}x{OUT_H}. Pixel coordinates are [x, y] in that image, origin top-left, and are the \
same across all views of a frame.
- position_m is in metres relative to the camera: x_right, y_up, z_forward (along the viewing direction). \
distance_m is the straight-line distance from the camera.
- field_m is the position on the field, in metres: origin on the table directly below the camera, \
x to the camera's right, y away from the camera along the table, height above the table surface. \
Use field_m to plan and judge robot moves. It is null until calibrate_field has been run, and it is \
wrong if the camera has been moved since; sensor_status shows when it was calibrated.
- For an object, field_m is the point on its surface facing the camera (box centre), not its footprint.
- The robot carries ArUco marker id 0: locate_markers gives its position and heading.
- The server remembers where the markers were over the last {int(HISTORY_SECONDS)} seconds. To see what a robot \
command did: note the frame_id of any result before sending it, wait for the move to finish, then call \
motion_history(since_frame_id=...). Only markers are tracked over time, not detected objects.
- Depth works from about 0.5 m to 4.5 m. distance_m and position_m are null where the sensor has no \
reading (too near, too far, shiny or dark surfaces).
- The depth sensor sees a narrower area than the camera: roughly the outer 10% of the image on the left \
and right has no depth. Check the depth view when a distance looks wrong; for thin or see-through \
objects the reading can come from the background behind them.
- The detector knows everyday object classes only. It does not recognise the robot as such; look at a \
snapshot to find things it has no label for, then use measure() to get their distance.
- detect_objects is cheap; images cost far more context. Prefer detect_objects without an image for \
routine checks and request an image when you need to look.
"""

mcp = MCPServer("kinect", instructions=INSTRUCTIONS, lifespan=lifespan, log_level="WARNING")


def _snapshot(view: str) -> list:
    if view not in ("color", "depth", "annotated", "field"):
        raise ToolError("view must be 'color', 'depth', 'annotated' or 'field'")
    if view == "field" and calibration() is None:
        raise ToolError("The field is not calibrated yet. Run calibrate_field first.")
    if view == "annotated":
        detector.wait_ready()
    frame_id, captured, color, depth = camera.latest()
    meta = {**frame_meta(frame_id, captured), "view": view}
    if view == "color":
        image = render_color(color)
    elif view == "depth":
        image = render_depth(depth)
        meta["depth_scale"] = "blue = 0.5 m (near), through green and yellow, to red = 4.5 m (far); black = no reading"
    elif view == "field":
        image = render_color(fc.draw_field_overlay(color, calibration(), intrinsics()))
        meta["grid"] = "0.25 m squares on the table; labels are field x,y in metres; the red line is x = 0"
    else:
        objects = run_detection(color, depth, 0.35, None)
        image = draw_objects(render_color(color), objects)
        meta["objects"] = objects
    return [json.dumps(meta), to_jpeg(image)]


@mcp.tool(structured_output=False)
async def snapshot(view: str = "color") -> list:
    """Take one picture of the field as it is right now.

    view: "color" for the camera image, "depth" for a false-colour distance map of the same
    scene, "annotated" for the camera image with detected objects boxed and numbered
    (the object list is returned alongside it), or "field" for the camera image with the
    calibrated field grid drawn on the table.
    """
    return await anyio.to_thread.run_sync(_snapshot, view)


def _detect(min_confidence: float, labels: list[str] | None, include_image: bool) -> list:
    detector.wait_ready()
    frame_id, captured, color, depth = camera.latest()
    objects = run_detection(color, depth, min_confidence, labels)
    out: list = [json.dumps({**frame_meta(frame_id, captured), "count": len(objects), "objects": objects})]
    if include_image:
        out.append(to_jpeg(draw_objects(render_color(color), objects)))
    return out


@mcp.tool(structured_output=False)
async def detect_objects(
    min_confidence: float = 0.35, labels: list[str] | None = None, include_image: bool = False
) -> list:
    """Detect objects in the current frame and report where each one is.

    Returns, per object: label, confidence, box [x1, y1, x2, y2] and center [x, y] in image
    pixels, distance_m, position_m and field_m (see server instructions; null without a depth
    reading, field_m also null until the field is calibrated).

    min_confidence: 0-1; lower it to see uncertain detections.
    labels: only return these classes, e.g. ["person", "bottle"].
    include_image: also return the frame with the objects boxed and numbered in list order.
    """
    return await anyio.to_thread.run_sync(_detect, min_confidence, labels, include_image)


def _measure(x: int, y: int, radius: int) -> str:
    if not (0 <= x < OUT_W and 0 <= y < OUT_H):
        raise ToolError(f"x must be 0-{OUT_W - 1} and y 0-{OUT_H - 1}")
    radius = max(1, min(radius, 100))
    frame_id, captured, _color, depth = camera.latest()
    u, v, r = x * SCALE, y * SCALE, radius * SCALE
    where = locate(depth, u - r, v - r, u + r, v + r)
    return json.dumps({**frame_meta(frame_id, captured), "point": [x, y], "radius": radius, **where})


@mcp.tool(structured_output=False)
async def measure(x: int, y: int, radius: int = 8) -> str:
    """Distance and 3D position of whatever is at image pixel (x, y) in the current frame.

    Use it for things the detector has no label for, such as the robot: find the pixel in a
    snapshot, then measure it. The reading is the median over a square of +/- radius pixels.
    """
    return await anyio.to_thread.run_sync(_measure, x, y, radius)


def _locate_markers() -> str:
    frame_id, captured, color, depth = camera.latest()
    markers = []
    for m in fc.find_markers(color, depth, intrinsics(), calibration()):
        where = (
            describe_point(m["position_camera"])
            if m["position_camera"] is not None
            else {"distance_m": None, "position_m": None, "field_m": None}
        )
        markers.append(
            {
                "id": m["id"],
                "center": [round(m["center_px"][0] / SCALE), round(m["center_px"][1] / SCALE)],
                **where,
                "heading_deg": None if m["heading_deg"] is None else round(m["heading_deg"], 1),
            }
        )
    markers.sort(key=lambda m: m["id"])
    return json.dumps({**frame_meta(frame_id, captured), "count": len(markers), "markers": markers})


@mcp.tool(structured_output=False)
async def locate_markers() -> str:
    """Find the printed 4x4 ArUco markers in the current frame. The robot carries marker id 0.

    Returns, per marker: id, center [x, y] in image pixels, distance_m, position_m, field_m and
    heading_deg. heading_deg is the direction the marker's top edge points, in the field's x-y
    plane: 0 = towards +x, 90 = towards +y (away from the camera), counter-clockwise seen from
    above. field_m and heading_deg need a calibrated field; all positions need a depth reading.
    An empty list means no marker is visible (hidden, too small, blurred or out of view).
    """
    return await anyio.to_thread.run_sync(_locate_markers)


def _motion_history(seconds: float, since_frame_id: int | None, image: str) -> list:
    if image not in ("none", "trail", "filmstrip"):
        raise ToolError("image must be 'none', 'trail' or 'filmstrip'")
    if since_frame_id is None and not (0 < seconds <= HISTORY_SECONDS):
        raise ToolError(f"seconds must be between 0 and {int(HISTORY_SECONDS)}")
    span = history.span()
    observations, keyframes = history.window(seconds=seconds, since_frame_id=since_frame_id)
    summary = motion.summarize(observations)
    summary["history_available"] = (
        None if span is None else {"oldest_frame_id": span[0], "newest_frame_id": span[1], "seconds": round(span[2], 1)}
    )
    if since_frame_id is not None and span is not None and since_frame_id < span[0]:
        summary["warning"] = f"History only reaches back to frame {span[0]}; the start of the requested window is missing."
    if not observations:
        summary["note"] = "No observations in this window yet."
    if calibration() is None:
        summary["warning"] = "The field is not calibrated, so positions and speeds are unavailable. Run calibrate_field."
    out: list = [json.dumps(summary)]
    if image == "trail" and observations:
        _fid, _t, color, _depth = camera.latest()
        out.append(to_jpeg(motion.draw_trail(render_color(color), observations, 1.0 / SCALE)))
    elif image == "filmstrip":
        sheet = motion.filmstrip(keyframes)
        if sheet is not None:
            out.append(to_jpeg(sheet))
    return out


@mcp.tool(structured_output=False)
async def motion_history(seconds: float = 10.0, since_frame_id: int | None = None, image: str = "none") -> list:
    """What the markers (the robot) did over a recent stretch of time, already worked out.

    Returns, per marker: whether it moved or turned, start and end pose (field x, y, heading),
    displacement_m and its direction, path_length_m, average and peak speed, heading_change_deg
    (positive = counter-clockwise seen from above), how much of the time it was visible, and a
    thinned-out list of timestamped positions. Movements under 2 cm and turns under 5 degrees
    count as standing still, because they cannot be told apart from sensor jitter.

    seconds: how far back to look (up to the server's memory, see instructions).
    since_frame_id: look from this frame onwards instead; takes priority over seconds.
    image: "none", "trail" (current camera image with each path drawn on it; hollow circle =
    start, filled circle = now) or "filmstrip" (grid of small timestamped frames from the window).
    """
    return await anyio.to_thread.run_sync(_motion_history, seconds, since_frame_id, image)


def _calibrate() -> list:
    frames = camera.burst(CAL_FRAMES)
    stack = np.stack([f[3] for f in frames])
    readings = np.isfinite(stack).sum(axis=0)
    with np.errstate(all="ignore"):
        import warnings

        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            depth = np.nanmedian(stack, axis=0)
    depth[readings < CAL_FRAMES // 2] = np.nan
    try:
        cal, table = fc.calibrate(depth, intrinsics(), camera.serial)
    except fc.CalibrationError as exc:
        raise ToolError(str(exc)) from None
    cal.save(CAL_PATH)
    overlay = render_color(fc.draw_field_overlay(frames[-1][2], cal, intrinsics(), table))
    meta = {
        **frame_meta(frames[-1][0], frames[-1][1]),
        **cal.summary(),
        "check": "The green tint must cover the field surface and the grid must lie flat on it. "
        "If it sits on the floor, a wall or a box instead, clear the view and calibrate again.",
    }
    return [json.dumps(meta), to_jpeg(overlay)]


@mcp.tool(structured_output=False)
async def calibrate_field() -> list:
    """Work out where the table is, so positions can be reported as field coordinates (field_m).

    Only run this when the user asks for it or says the camera has been moved: it replaces the
    saved calibration. The camera must look down onto the field with the surface mostly clear.
    Returns the measured camera height and tilt plus an image with the detected table tinted
    green and the resulting grid drawn on it, to confirm it found the right surface.
    """
    return await anyio.to_thread.run_sync(_calibrate)


@mcp.tool(structured_output=False)
async def sensor_status() -> str:
    """Whether the camera is delivering frames and the detector is ready."""
    with camera._lock:
        latest = camera._latest
    age_ms = int((time.time() - latest[1]) * 1000) if latest else None
    streaming = age_ms is not None and age_ms <= STALE_AFTER_S * 1000
    return json.dumps(
        {
            "camera": "streaming" if streaming else "not streaming",
            "camera_error": None if streaming else camera.error,
            "serial": camera.serial,
            "frames_per_second": round(camera.fps, 1) if streaming else 0,
            "latest_frame_id": latest[0] if latest else None,
            "latest_frame_age_ms": age_ms,
            "field_calibration": calibration().summary() if calibration() else None,
            "motion_history_seconds": round(history.span()[2], 1) if history.span() else 0,
            "detector": detector.state,
            "detector_error": detector.error,
            "detector_model": MODEL_PATH.name,
            "detector_device": detector.device,
            "detector_classes": sorted(detector.names.values()),
        }
    )


if __name__ == "__main__":
    mcp.run("stdio")
