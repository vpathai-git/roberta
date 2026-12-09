"""Real-time object detection on the Kinect v2 colour stream, with distance from the depth stream.

    source env.sh
    uv run detect.py                 # live window, press q to quit
    uv run detect.py --no-window --frames 100 --save out.jpg   # headless check
"""

from __future__ import annotations

import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import torch
from ultralytics import YOLO

from kinect2 import Kinect2

ROOT = Path(__file__).resolve().parent
MODEL_DIR = ROOT / ".cache" / "models"


def distance_mm(depth_on_color: np.ndarray, box: np.ndarray) -> float | None:
    """Median depth over the central half of a box; None when the sensor has no reading there."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    cx1, cx2 = int(x1 + w * 0.25), int(x2 - w * 0.25)
    cy1, cy2 = int(y1 + h * 0.25), int(y2 - h * 0.25)
    patch = depth_on_color[max(cy1, 0) : max(cy2, cy1 + 1), max(cx1, 0) : max(cx2, cx1 + 1)]
    valid = patch[np.isfinite(patch)]
    if valid.size < max(10, patch.size * 0.05):
        return None
    return float(np.median(valid))


def draw(image: np.ndarray, detections: list[dict], fps: float) -> None:
    for d in detections:
        x1, y1, x2, y2 = (int(v) for v in d["box"])
        dist = f" {d['distance_mm'] / 1000:.2f} m" if d["distance_mm"] is not None else ""
        label = f"{d['label']} {d['confidence']:.2f}{dist}"
        cv2.rectangle(image, (x1, y1), (x2, y2), (0, 220, 0), 3)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.9, 2)
        cv2.rectangle(image, (x1, max(y1 - th - 12, 0)), (x1 + tw + 8, max(y1, th + 12)), (0, 220, 0), -1)
        cv2.putText(image, label, (x1 + 4, max(y1 - 6, th + 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 2)
    cv2.putText(image, f"{fps:.1f} fps", (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 220, 0), 3)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", default="yolo11n.pt", help="Ultralytics model name or path")
    ap.add_argument("--conf", type=float, default=0.35, help="minimum confidence")
    ap.add_argument("--imgsz", type=int, default=640, help="inference image size")
    ap.add_argument("--device", default=None, help="mps or cpu (default: mps when available)")
    ap.add_argument("--frames", type=int, default=0, help="stop after N frames (0 = run until q)")
    ap.add_argument("--no-window", action="store_true", help="do not open a preview window")
    ap.add_argument("--save", default=None, help="write the last annotated frame to this file")
    ap.add_argument("--print-every", type=int, default=30, help="print detections every N frames")
    args = ap.parse_args()

    device = args.device or ("mps" if torch.backends.mps.is_available() else "cpu")
    model_path = Path(args.model)
    if not model_path.exists() and model_path.parent == Path("."):
        MODEL_DIR.mkdir(parents=True, exist_ok=True)
        model_path = MODEL_DIR / args.model  # downloaded here on first use
    model = YOLO(str(model_path))
    print(f"model {model_path.name} on {device}")

    annotated = None
    with Kinect2() as kinect:
        print(f"Kinect {kinect.serial} streaming")
        n, fps, last = 0, 0.0, time.perf_counter()
        infer_ms = 0.0
        while True:
            frame = kinect.grab()
            t0 = time.perf_counter()
            result = model.predict(frame.color, device=device, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
            infer_ms = (time.perf_counter() - t0) * 1000

            detections = []
            for box, cls, conf in zip(
                result.boxes.xyxy.cpu().numpy(), result.boxes.cls.cpu().numpy(), result.boxes.conf.cpu().numpy()
            ):
                detections.append(
                    {
                        "label": result.names[int(cls)],
                        "confidence": float(conf),
                        "box": box,
                        "distance_mm": distance_mm(frame.depth_on_color, box),
                    }
                )

            now = time.perf_counter()
            inst = 1.0 / max(now - last, 1e-6)
            fps = inst if n == 0 else fps * 0.9 + inst * 0.1
            last = now
            n += 1

            if n % args.print_every == 0:
                summary = ", ".join(
                    f"{d['label']} {d['confidence']:.2f}"
                    + (f" @ {d['distance_mm'] / 1000:.2f} m" if d["distance_mm"] is not None else " @ ?")
                    for d in detections
                )
                print(f"frame {n}: {fps:.1f} fps, inference {infer_ms:.0f} ms | {summary or 'nothing detected'}")

            if not args.no_window or args.save:
                annotated = frame.color
                draw(annotated, detections, fps)
            if not args.no_window:
                cv2.imshow("Kinect detection (q to quit)", cv2.resize(annotated, (1280, 720)))
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            if args.frames and n >= args.frames:
                break

    if args.save and annotated is not None:
        cv2.imwrite(args.save, annotated)
        print(f"saved {args.save}")
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
