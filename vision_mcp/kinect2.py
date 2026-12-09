"""Kinect v2 frame access for Python, via the k2shim library (see native/k2shim.cpp)."""

from __future__ import annotations

import ctypes
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

COLOR_W, COLOR_H = 1920, 1080
DEPTH_W, DEPTH_H = 512, 424
_BIG_H = 1082

_ROOT = Path(__file__).resolve().parent
_DEFAULT_LIB = _ROOT / ".deps" / "build" / "libk2shim.dylib"

_OPEN_ERRORS = {
    -1: "device already open in this process",
    -2: "no Kinect v2 found on USB",
    -3: "unknown depth pipeline (use 'cpu' or 'cl')",
    -4: "could not open the device (is another program using it?)",
    -5: "device opened but streaming failed to start",
}


@dataclass
class Frame:
    color: np.ndarray  # (1080, 1920, 3) uint8, BGR
    depth: np.ndarray  # (424, 512) float32, millimetres, 0 = no reading
    depth_on_color: np.ndarray | None  # (1080, 1920) float32, millimetres, nan = no reading


class Kinect2:
    """Usage:

    with Kinect2() as k:
        frame = k.grab()
    """

    def __init__(self, pipeline: str = "cpu", mirror: bool = True, lib_path: str | None = None):
        # The sensor delivers a mirrored image; mirror=True flips it back so that
        # left in the image is left in the room.
        self.mirror = mirror
        if pipeline != "cpu":
            # The OpenCL pipeline ("cl") crashes when loaded into Python on this
            # machine, and gave no clear speed-up in the stock test tool.
            raise ValueError("only the 'cpu' depth pipeline is supported")
        self._pipeline = pipeline
        path = lib_path or os.environ.get("K2SHIM_LIB") or str(_DEFAULT_LIB)
        self._lib = ctypes.CDLL(path)
        self._lib.k2_open.argtypes = [ctypes.c_char_p]
        self._lib.k2_grab.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int]
        self._lib.k2_serial.restype = ctypes.c_char_p
        self._lib.k2_color_intrinsics.argtypes = [ctypes.POINTER(ctypes.c_float)] * 4
        self._color = np.empty((COLOR_H, COLOR_W, 4), dtype=np.uint8)
        self._depth = np.empty((DEPTH_H, DEPTH_W), dtype=np.float32)
        self._big = np.empty((_BIG_H, COLOR_W), dtype=np.float32)
        self._open = False

    def open(self) -> "Kinect2":
        rc = self._lib.k2_open(self._pipeline.encode())
        if rc != 0:
            raise RuntimeError(f"Kinect open failed: {_OPEN_ERRORS.get(rc, rc)}")
        self._open = True
        return self

    def close(self) -> None:
        if self._open:
            self._lib.k2_close()
            self._open = False

    __enter__ = open

    def __exit__(self, *exc) -> None:
        self.close()

    @property
    def serial(self) -> str:
        return self._lib.k2_serial().decode()

    @property
    def color_intrinsics(self) -> tuple[float, float, float, float]:
        """(fx, fy, cx, cy) of the colour camera in pixels, for the unmirrored image."""
        vals = [ctypes.c_float() for _ in range(4)]
        self._lib.k2_color_intrinsics(*[ctypes.byref(v) for v in vals])
        return tuple(v.value for v in vals)

    def grab(self, with_depth_on_color: bool = True, timeout_ms: int = 5000) -> Frame:
        big_ptr = self._big.ctypes.data if with_depth_on_color else None
        rc = self._lib.k2_grab(self._color.ctypes.data, self._depth.ctypes.data, big_ptr, timeout_ms)
        if rc == 1:
            raise TimeoutError(f"no frame from the Kinect within {timeout_ms} ms")
        if rc != 0:
            raise RuntimeError("Kinect is not open")

        color = self._color[:, :, :3]
        if self._lib.k2_color_format() == 5:  # RGBX -> BGR
            color = color[:, :, ::-1]
        depth = self._depth
        big = None
        if with_depth_on_color:
            big = self._big[1:-1]
            big = np.where(np.isfinite(big) & (big > 0), big, np.nan)
        if self.mirror:
            color = color[:, ::-1]
            depth = depth[:, ::-1]
            big = big[:, ::-1] if big is not None else None
        return Frame(
            color=np.ascontiguousarray(color),
            depth=np.ascontiguousarray(depth),
            depth_on_color=np.ascontiguousarray(big) if big is not None else None,
        )
