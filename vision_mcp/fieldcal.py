"""Field calibration: turn camera-relative measurements into coordinates on the table.

Camera frame (metres): x right, y up, z forward along the viewing direction.
Field frame (metres):  origin on the table directly below the camera,
                       x to the camera's right, y away from the camera along the table,
                       height above the table.

The calibration is found from depth alone: the table is the dominant flat surface
below the camera, so no markers or measuring are needed. It is only valid while the
camera stays where it was when calibrated.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np

Intrinsics = tuple[float, float, float, float]  # fx, fy, cx, cy for the un-mirrored 1920x1080 image

MAX_TILT_DEG = 80.0  # steeper than this and a wall facing the camera looks the same as a table
INLIER_TOL_M = 0.015
ARUCO_DICT = cv2.aruco.DICT_4X4_50


def pixel_to_camera(u, v, z_m, intr: Intrinsics) -> np.ndarray:
    """Camera-frame point(s) for sensor pixel(s) (u, v) at depth z (metres)."""
    fx, fy, cx, cy = intr
    u, v, z = np.asarray(u, float), np.asarray(v, float), np.asarray(z_m, float)
    return np.stack([(u - cx) * z / fx, -(v - cy) * z / fy, z], axis=-1)


def camera_to_pixel(points: np.ndarray, intr: Intrinsics) -> np.ndarray:
    """Sensor pixels (u, v) for camera-frame points. Points behind the camera give nan."""
    fx, fy, cx, cy = intr
    p = np.asarray(points, float)
    z = np.where(p[..., 2] > 1e-6, p[..., 2], np.nan)
    return np.stack([cx + p[..., 0] * fx / z, cy - p[..., 1] * fy / z], axis=-1)


@dataclass
class Calibration:
    normal: np.ndarray  # unit table normal in the camera frame, pointing up towards the camera
    camera_height_m: float
    rotation: np.ndarray  # rows are the field x, y, height axes expressed in the camera frame
    origin: np.ndarray  # field origin (point below the camera) in the camera frame
    tilt_down_deg: float
    rms_mm: float
    table_fraction: float  # share of depth readings that lie on the table
    created_at: str
    serial: str | None = None

    def to_field(self, points_camera: np.ndarray) -> np.ndarray:
        return (np.asarray(points_camera, float) - self.origin) @ self.rotation.T

    def to_camera(self, points_field: np.ndarray) -> np.ndarray:
        return np.asarray(points_field, float) @ self.rotation + self.origin

    def warnings(self) -> list[str]:
        out = []
        if self.tilt_down_deg < 15:
            out.append("The camera looks almost level across the table, so positions get imprecise with distance. Raise it and tilt it down.")
        if self.table_fraction < 0.15:
            out.append("Only a small part of the view is table. Check the overlay: the tinted area must be the field.")
        if self.rms_mm > 8:
            out.append("The table surface fits poorly; clear the field and calibrate again.")
        return out

    def summary(self) -> dict:
        return {
            "warnings": self.warnings(),
            "calibrated_at": self.created_at,
            "camera_height_m": round(self.camera_height_m, 3),
            "camera_tilt_down_deg": round(self.tilt_down_deg, 1),
            "table_fit_error_mm": round(self.rms_mm, 1),
            "table_share_of_depth_readings": round(self.table_fraction, 2),
        }

    def save(self, path: Path) -> None:
        path.write_text(
            json.dumps(
                {
                    "version": 1,
                    "created_at": self.created_at,
                    "serial": self.serial,
                    "normal": self.normal.tolist(),
                    "camera_height_m": self.camera_height_m,
                    "rotation": self.rotation.tolist(),
                    "origin": self.origin.tolist(),
                    "tilt_down_deg": self.tilt_down_deg,
                    "rms_mm": self.rms_mm,
                    "table_fraction": self.table_fraction,
                },
                indent=2,
            )
        )

    @classmethod
    def load(cls, path: Path) -> "Calibration":
        d = json.loads(path.read_text())
        return cls(
            normal=np.array(d["normal"]),
            camera_height_m=d["camera_height_m"],
            rotation=np.array(d["rotation"]),
            origin=np.array(d["origin"]),
            tilt_down_deg=d["tilt_down_deg"],
            rms_mm=d["rms_mm"],
            table_fraction=d["table_fraction"],
            created_at=d["created_at"],
            serial=d.get("serial"),
        )


class CalibrationError(RuntimeError):
    pass


def _oriented(normal: np.ndarray, d: float) -> tuple[np.ndarray, float]:
    """Flip the plane n.p + d = 0 so the camera (at the origin) is on its positive side."""
    return (normal, d) if d > 0 else (-normal, -d)


def _tilt_deg(normal: np.ndarray) -> float:
    """How far the camera looks down at the plane: 0 = level, 90 = straight down."""
    return math.degrees(math.atan2(-normal[2], normal[1]))


def _is_table_like(normal: np.ndarray) -> bool:
    tilt = _tilt_deg(normal)
    return normal[1] > 0 and -15.0 <= tilt <= MAX_TILT_DEG and abs(normal[0]) < 0.5


def calibrate(depth_mm: np.ndarray, intr: Intrinsics, serial: str | None = None, seed: int = 0) -> tuple[Calibration, np.ndarray]:
    """Find the table plane in a colour-aligned depth map (mm, nan = no reading).

    Returns the calibration and a boolean mask, the size of depth_mm, of table pixels.
    """
    h, w = depth_mm.shape
    step = 6
    vs, us = np.mgrid[0:h:step, 0:w:step]
    z = depth_mm[vs, us] / 1000.0
    ok = np.isfinite(z)
    if ok.sum() < 2000:
        raise CalibrationError("Too few depth readings to find the table (is the view blocked or too close?).")
    pts = pixel_to_camera(us[ok], vs[ok], z[ok], intr)

    rng = np.random.default_rng(seed)
    sample = pts if len(pts) <= 30000 else pts[rng.choice(len(pts), 30000, replace=False)]
    best_count, best = 0, None
    for _ in range(800):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n, d = _oriented(n / norm, float(-(n / norm) @ a))
        if not _is_table_like(n):
            continue
        count = int((np.abs(sample @ n + d) < INLIER_TOL_M).sum())
        if count > best_count:
            best_count, best = count, (n, d)
    if best is None or best_count < max(500, 0.03 * len(sample)):
        raise CalibrationError(
            "No table surface found. The camera needs to look down onto the field from above "
            "(roughly 20-70 degrees), with a good part of the empty table at least 0.5 m away."
        )

    # Least-squares refinement on the inliers, twice.
    n, d = best
    for _ in range(2):
        inl = pts[np.abs(pts @ n + d) < INLIER_TOL_M]
        centroid = inl.mean(axis=0)
        n = np.linalg.svd(inl - centroid, full_matrices=False)[2][-1]
        n, d = _oriented(n, float(-n @ centroid))
    residual = pts @ n + d
    inliers = np.abs(residual) < INLIER_TOL_M
    rms_mm = float(np.sqrt(np.mean(residual[inliers] ** 2)) * 1000)

    forward = np.array([0.0, 0.0, 1.0])
    y_axis = forward - (forward @ n) * n
    if np.linalg.norm(y_axis) < 0.2:  # looking almost straight down: fall back to the image's up direction
        up = np.array([0.0, 1.0, 0.0])
        y_axis = up - (up @ n) * n
    y_axis /= np.linalg.norm(y_axis)
    x_axis = np.cross(n, y_axis)  # camera frame is x right, y up, z forward, so this points right

    cal = Calibration(
        normal=n,
        camera_height_m=d,
        rotation=np.stack([x_axis, y_axis, n]),
        origin=-d * n,
        tilt_down_deg=_tilt_deg(n),
        rms_mm=rms_mm,
        table_fraction=float(inliers.mean()),
        created_at=datetime.now(timezone.utc).isoformat(timespec="seconds"),
        serial=serial,
    )

    full_v, full_u = np.mgrid[0:h, 0:w]
    zf = depth_mm / 1000.0
    full_pts = pixel_to_camera(full_u, full_v, np.nan_to_num(zf, nan=0.0), intr)
    mask = np.isfinite(zf) & (np.abs(full_pts @ n + d) < INLIER_TOL_M)
    return cal, mask


def draw_field_overlay(color_bgr: np.ndarray, cal: Calibration, intr: Intrinsics, table_mask: np.ndarray | None = None) -> np.ndarray:
    """Draw the field grid (0.25 m squares, labelled every 0.5 m) onto a full-size colour frame."""
    img = color_bgr.copy()
    if table_mask is not None:
        tint = img.copy()
        tint[table_mask] = (0.5 * tint[table_mask] + 0.5 * np.array([0, 200, 0])).astype(np.uint8)
        img = tint
    h, w = img.shape[:2]

    def line(p_field_a, p_field_b, colour, thickness):
        ts = np.linspace(0, 1, 60)[:, None]
        cam = cal.to_camera(np.asarray(p_field_a) * (1 - ts) + np.asarray(p_field_b) * ts)
        px = camera_to_pixel(cam, intr)
        good = np.isfinite(px).all(axis=1) & (cam[:, 2] > 0.3)
        for i in range(len(px) - 1):
            if good[i] and good[i + 1]:
                a, b = px[i], px[i + 1]
                if max(abs(a[0]), abs(a[1]), abs(b[0]), abs(b[1])) < 10000:
                    cv2.line(img, (int(a[0]), int(a[1])), (int(b[0]), int(b[1])), colour, thickness, cv2.LINE_AA)

    xs = np.arange(-2.0, 2.0001, 0.25)
    ys = np.arange(0.25, 4.5001, 0.25)
    for x in xs:
        main = abs(x) < 1e-6
        line((x, ys[0], 0), (x, ys[-1], 0), (0, 0, 255) if main else (255, 255, 255), 3 if main else 1)
    for y in ys:
        line((xs[0], y, 0), (xs[-1], y, 0), (255, 255, 255), 1)
    for y in np.arange(0.5, 4.5001, 0.5):
        for x in (-1.0, -0.5, 0.0, 0.5, 1.0):
            cam = cal.to_camera(np.array([x, y, 0.0]))
            px = camera_to_pixel(cam, intr)
            if cam[2] > 0.3 and np.isfinite(px).all() and 0 <= px[0] < w - 120 and 20 <= px[1] < h:
                cv2.putText(img, f"{x:g},{y:g}", (int(px[0]) + 6, int(px[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5, cv2.LINE_AA)
                cv2.putText(img, f"{x:g},{y:g}", (int(px[0]) + 6, int(px[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    return img


def _depth_at(depth_mm: np.ndarray, u: float, v: float, r: int = 6) -> float | None:
    h, w = depth_mm.shape
    patch = depth_mm[max(int(v) - r, 0) : min(int(v) + r + 1, h), max(int(u) - r, 0) : min(int(u) + r + 1, w)]
    valid = patch[np.isfinite(patch)]
    return float(np.median(valid)) / 1000.0 if valid.size >= 5 else None


def find_markers(color_bgr: np.ndarray, depth_mm: np.ndarray, intr: Intrinsics, cal: Calibration | None) -> list[dict]:
    """Locate 4x4 ArUco markers. Position needs depth; field position and heading need a calibration.

    heading_deg is the direction the marker's top edge faces, in the field's x-y plane:
    0 = towards +x (camera's right), 90 = towards +y (away from the camera), counter-clockwise from above.
    """
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT))
    corners, ids, _ = detector.detectMarkers(cv2.cvtColor(color_bgr, cv2.COLOR_BGR2GRAY))
    found = []
    if ids is None:
        return found
    for quad, marker_id in zip(corners, ids.ravel()):
        quad = quad.reshape(4, 2).astype(float)  # top-left, top-right, bottom-right, bottom-left
        center = quad.mean(axis=0)
        entry = {"id": int(marker_id), "center_px": center, "corners_px": quad, "position_camera": None, "field": None, "heading_deg": None}
        z = _depth_at(depth_mm, center[0], center[1])
        if z is not None:
            entry["position_camera"] = pixel_to_camera(center[0], center[1], z, intr)
            if cal is not None:
                entry["field"] = cal.to_field(entry["position_camera"])
                # Corner points pulled 25% towards the centre, so the depth comes from the marker itself.
                inset = center + 0.75 * (quad - center)
                zs = [_depth_at(depth_mm, u, v, r=3) for u, v in inset]
                if all(val is not None for val in zs):
                    f = cal.to_field(np.stack([pixel_to_camera(u, v, zc, intr) for (u, v), zc in zip(inset, zs)]))
                    direction = (f[0] + f[1]) / 2 - (f[3] + f[2]) / 2  # bottom edge -> top edge
                    if np.linalg.norm(direction[:2]) > 1e-4:
                        entry["heading_deg"] = math.degrees(math.atan2(direction[1], direction[0])) % 360.0
        found.append(entry)
    return found
