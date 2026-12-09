"""Checks the calibration maths on a simulated scene with known answers.

    .venv/bin/python tests/test_fieldcal.py
"""

import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import fieldcal as fc

W, H = 1920, 1080
INTR = (1081.4, 1081.4, 959.5, 539.5)


def make_scene(height=0.62, tilt_deg=35.0, marker_xy=(0.20, 0.90), marker_heading=30.0, marker_size=0.08, marker_top=0.10):
    """Camera `height` above a table, looking down by `tilt_deg`, a wall 2.5 m along the table,
    and an ArUco marker lying flat `marker_top` above the table."""
    t = math.radians(tilt_deg)
    n = np.array([0.0, math.cos(t), -math.sin(t)])  # table normal in the camera frame
    y_axis = np.array([0.0, math.sin(t), math.cos(t)])
    x_axis = np.cross(n, y_axis)  # camera frame is x right, y up, z forward, so this points right
    R, origin = np.stack([x_axis, y_axis, n]), -height * n

    v, u = np.mgrid[0:H, 0:W]
    rays = fc.pixel_to_camera(u, v, np.ones_like(u, float), INTR)  # z = 1
    with np.errstate(divide="ignore", invalid="ignore"):
        z_table = -height / (rays @ n)  # n.(z*ray) + height = 0
        wall_n, wall_d = -y_axis, 2.5 + y_axis @ origin  # wall plane y_field = 2.5
        z_wall = -wall_d / (rays @ wall_n)
    z_table[(z_table <= 0)] = np.inf
    z_wall[(z_wall <= 0)] = np.inf
    z = np.minimum(z_table, z_wall)

    # Flat marker: corners in field coords (top-left, top-right, bottom-right, bottom-left).
    a = math.radians(marker_heading)
    top, right = np.array([math.cos(a), math.sin(a), 0.0]), np.array([math.sin(a), -math.cos(a), 0.0])
    c, s = np.array([*marker_xy, marker_top]), marker_size / 2
    corners_field = np.stack([c + s * top - s * right, c + s * top + s * right, c - s * top + s * right, c - s * top - s * right])
    corners_cam = corners_field @ R + origin
    corners_px = fc.camera_to_pixel(corners_cam, INTR).astype(np.float32)

    color = np.full((H, W, 3), 150, np.uint8)
    side = 400
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(fc.ARUCO_DICT), 0, side)
    marker = cv2.copyMakeBorder(marker, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
    full = side + 120
    src = np.float32([[60, 60], [60 + side, 60], [60 + side, 60 + side], [60, 60 + side]])
    Hm = cv2.getPerspectiveTransform(src, corners_px)
    warped = cv2.warpPerspective(marker, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=0)
    region = cv2.warpPerspective(np.full((full, full), 255, np.uint8), Hm, (W, H)) > 0
    color[region] = warped[region][:, None]

    # The marker card (with margin) sits above the table: give it its own depth.
    card_n_d = height - marker_top
    with np.errstate(divide="ignore", invalid="ignore"):
        z_card = -card_n_d / (rays @ n)
    z[region] = z_card[region]

    rng = np.random.default_rng(1)
    depth = z * 1000.0 + rng.normal(0, 2.0, z.shape)  # 2 mm noise
    depth[(z < 0.5) | (z > 4.5)] = np.nan
    return color, depth.astype(np.float32)


def main():
    height, tilt, xy, heading, top = 0.62, 35.0, (0.20, 0.90), 30.0, 0.10
    color, depth = make_scene(height, tilt, xy, heading, marker_top=top)

    cal, mask = fc.calibrate(depth, INTR)
    print("calibration:", cal.summary())
    assert abs(cal.camera_height_m - height) < 0.005, cal.camera_height_m
    assert abs(cal.tilt_down_deg - tilt) < 0.5, cal.tilt_down_deg
    assert cal.rms_mm < 5

    # A table point straight ahead of the camera must come out at x=0, height=0, y>0.
    p = cal.to_field(fc.pixel_to_camera(959.5, 800, depth[800, 960] / 1000, INTR))
    print("table point ahead:", p.round(3))
    assert abs(p[0]) < 0.01 and abs(p[2]) < 0.01 and p[1] > 0
    # A point to the right in the image must have positive x.
    p_right = cal.to_field(fc.pixel_to_camera(1500, 800, depth[800, 1500] / 1000, INTR))
    assert p_right[0] > 0.1, p_right

    # Round trip.
    q = np.array([0.3, 1.2, 0.05])
    assert np.allclose(cal.to_field(cal.to_camera(q)), q, atol=1e-9)

    markers = fc.find_markers(color, depth, INTR, cal)
    assert len(markers) == 1 and markers[0]["id"] == 0, markers
    m = markers[0]
    print("marker field:", m["field"].round(3), "heading:", round(m["heading_deg"], 1))
    assert np.allclose(m["field"], [xy[0], xy[1], top], atol=0.01), m["field"]
    assert abs((m["heading_deg"] - heading + 180) % 360 - 180) < 2.0, m["heading_deg"]

    # Save / load round trip.
    tmp = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/tmp") / "cal_test.json"
    cal.save(tmp)
    assert np.allclose(fc.Calibration.load(tmp).rotation, cal.rotation)
    if len(sys.argv) > 2:
        cv2.imwrite(sys.argv[2], cv2.resize(fc.draw_field_overlay(color, cal, INTR, mask), (1280, 720)))

    # Only a wall in view (table out of range): must refuse, not mistake the wall for the table.
    _, wall_only = make_scene(height=10.0, tilt_deg=0.0)
    try:
        fc.calibrate(wall_only, INTR)
    except fc.CalibrationError as exc:
        print("wall-only view correctly rejected:", str(exc)[:50], "...")
    else:
        raise AssertionError("expected CalibrationError when no table is in view")
    print("ALL OK")


if __name__ == "__main__":
    main()
