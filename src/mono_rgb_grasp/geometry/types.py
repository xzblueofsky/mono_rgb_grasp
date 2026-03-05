from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass(slots=True)
class CameraIntrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(slots=True)
class PlaneModel:
    """Plane in camera frame: n dot p + d = 0."""

    n: np.ndarray
    d: float
    origin_cam: np.ndarray
    x_hat: np.ndarray
    y_hat: np.ndarray


@dataclass(slots=True)
class SegmentationResult:
    mask: np.ndarray
    centroid_uv: tuple[float, float]
    axis_uv: Optional[tuple[float, float]]


@dataclass(slots=True)
class BaseTarget:
    pixel_uv: tuple[float, float]
    camera_xyz_m: np.ndarray
    tag_xy_m: tuple[float, float]
    base_xyz_m: np.ndarray
    yaw_base_rad: Optional[float]
