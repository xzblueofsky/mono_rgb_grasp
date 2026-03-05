from __future__ import annotations

import numpy as np

from .types import PlaneModel


def fit_plane_svd(points_xyz: np.ndarray) -> tuple[np.ndarray, float]:
    points = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    if points.shape[0] < 3:
        raise ValueError("Need at least 3 points to fit a plane")

    centroid = points.mean(axis=0)
    centered = points - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    n = vh[-1, :]
    n = n / (np.linalg.norm(n) + 1e-12)
    d = -float(n @ centroid)
    return n, d


def project_point_to_plane(p_xyz: np.ndarray, n: np.ndarray, d: float) -> np.ndarray:
    p = np.asarray(p_xyz, dtype=np.float64).reshape(3,)
    n = np.asarray(n, dtype=np.float64).reshape(3,)
    dist = float(n @ p + d)
    return p - dist * n


def build_plane_model(n: np.ndarray, d: float, origin_hint: np.ndarray, x_hint: np.ndarray) -> PlaneModel:
    n = np.asarray(n, dtype=np.float64).reshape(3,)
    n = n / (np.linalg.norm(n) + 1e-12)
    origin = project_point_to_plane(origin_hint, n, d)

    x_hint = np.asarray(x_hint, dtype=np.float64).reshape(3,)
    x_proj = x_hint - float(x_hint @ n) * n
    x_hat = x_proj / (np.linalg.norm(x_proj) + 1e-12)
    y_hat = np.cross(n, x_hat)
    y_hat = y_hat / (np.linalg.norm(y_hat) + 1e-12)
    return PlaneModel(n=n, d=float(d), origin_cam=origin, x_hat=x_hat, y_hat=y_hat)


def pixel_to_plane_via_ray(u: float, v: float, intrinsics, plane: PlaneModel) -> tuple[np.ndarray, tuple[float, float]]:
    d_ray = np.array(
        [
            (u - intrinsics.cx) / intrinsics.fx,
            (v - intrinsics.cy) / intrinsics.fy,
            1.0,
        ],
        dtype=np.float64,
    )
    d_ray = d_ray / (np.linalg.norm(d_ray) + 1e-12)
    denom = float(plane.n @ d_ray)
    if abs(denom) < 1e-9:
        raise RuntimeError("Ray is parallel to plane")

    scale = -plane.d / denom
    p_cam = scale * d_ray
    p_rel = p_cam - plane.origin_cam
    x = float(p_rel @ plane.x_hat)
    y = float(p_rel @ plane.y_hat)
    return p_cam, (x, y)
