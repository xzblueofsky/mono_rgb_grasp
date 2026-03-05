from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from mono_rgb_grasp.geometry.plane import build_plane_model, fit_plane_svd
from mono_rgb_grasp.geometry.types import PlaneModel


def calibrate_plane_from_points(points_cam_xyz: np.ndarray, origin_hint: np.ndarray, x_hint: np.ndarray) -> PlaneModel:
    n, d = fit_plane_svd(points_cam_xyz)
    return build_plane_model(n=n, d=d, origin_hint=origin_hint, x_hint=x_hint)


def save_plane_json(path: str | Path, plane: PlaneModel) -> None:
    payload = {
        "n": plane.n.tolist(),
        "d": float(plane.d),
        "origin_cam": plane.origin_cam.tolist(),
        "x_hat": plane.x_hat.tolist(),
        "y_hat": plane.y_hat.tolist(),
    }
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
