"""The scene camera's frames for builder: images in builder's units, and the camera's calibrated pose.

The pose is the color optical frame (x right, y down, z forward) in the robot base frame lbr_link_0, from a
calibration file of this cell's (config/camera_calibration.yaml):

    parent: lbr_link_0
    child: color_optical            # the optical frame, not the camera's body frame
    position: [x, y, z]             # m
    orientation_xyzw: [x, y, z, w]

Without that file the node gives no frames: a wrong camera pose would put every log in the wrong place.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import numpy as np
import yaml


class CalibrationError(ValueError):
    pass


def pose_matrix(position: Sequence[float], quat_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = np.asarray(quat_xyzw, dtype=float) / np.linalg.norm(quat_xyzw)
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = position
    return out


def load_calibration(path: Path) -> np.ndarray:
    """base_from_camera (4x4) from a calibration file. Raises CalibrationError saying what's wrong."""
    if not path.is_file():
        raise CalibrationError(f"no camera calibration at {path}; calibrate the scene camera for this cell first")
    data = yaml.safe_load(path.read_text()) or {}
    if data.get("parent") != "lbr_link_0" or data.get("child") != "color_optical":
        raise CalibrationError(f"{path} must give the color_optical frame in lbr_link_0 (parent: lbr_link_0, "
                               f"child: color_optical); it has {data.get('parent')!r} -> {data.get('child')!r}")
    position, quat = data.get("position"), data.get("orientation_xyzw")
    if position is None or len(position) != 3 or quat is None or len(quat) != 4 or np.linalg.norm(quat) < 0.5:
        raise CalibrationError(f"{path} needs position: [x, y, z] and a unit orientation_xyzw: [x, y, z, w]")
    return pose_matrix(position, quat)


def _rows(height: int, width: int, step: int, data: bytes, dtype: np.dtype, channels: int) -> np.ndarray:
    item = np.dtype(dtype).itemsize * channels
    buffer = np.frombuffer(bytes(data), dtype=np.uint8).reshape(height, step)[:, : width * item]
    return np.ascontiguousarray(buffer).view(dtype).reshape(height, width, channels) if channels > 1 else \
        np.ascontiguousarray(buffer).view(dtype).reshape(height, width)


def color_array(encoding: str, height: int, width: int, step: int, data: bytes) -> np.ndarray:
    """(H, W, 3) uint8 RGB from an rgb8 or bgr8 image."""
    if encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"color images must be rgb8 or bgr8, not {encoding}")
    image = _rows(height, width, step, data, np.uint8, 3)
    return image[:, :, ::-1].copy() if encoding == "bgr8" else image.copy()


def depth_array(encoding: str, height: int, width: int, step: int, data: bytes, scale: float = 0.001) -> np.ndarray:
    """(H, W) float32 meters from a 16UC1 image in units of `scale` m (the RealSense's millimeters) or a 32FC1 one
    in meters. 0 stays 0: no depth there."""
    if encoding in ("16UC1", "mono16"):
        return _rows(height, width, step, data, np.uint16, 1).astype(np.float32) * np.float32(scale)
    if encoding == "32FC1":
        depth = _rows(height, width, step, data, np.float32, 1).copy()
        depth[~np.isfinite(depth)] = 0.0
        return depth
    raise ValueError(f"depth images must be 16UC1 or 32FC1, not {encoding}")
