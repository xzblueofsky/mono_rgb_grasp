from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from mono_rgb_grasp.calibration.se2 import SE2Transform
from mono_rgb_grasp.geometry.plane import pixel_to_plane_via_ray
from mono_rgb_grasp.geometry.types import BaseTarget, CameraIntrinsics, PlaneModel


@dataclass(slots=True)
class PixelToBaseConfig:
    intrinsics: CameraIntrinsics
    plane: PlaneModel
    tag_to_base_se2: SE2Transform
    table_z_m: float


class PixelToBaseMapper:
    def __init__(self, cfg: PixelToBaseConfig):
        self.cfg = cfg

    def map_pixel(self, pixel_uv: tuple[float, float], axis_uv: tuple[float, float] | None = None) -> BaseTarget:
        u, v = pixel_uv
        p_cam, tag_xy = pixel_to_plane_via_ray(u, v, self.cfg.intrinsics, self.cfg.plane)
        base_xy = self.cfg.tag_to_base_se2.apply(np.array(tag_xy, dtype=np.float64))

        yaw_base = None
        if axis_uv is not None:
            du, dv = axis_uv
            _, tag_xy_2 = pixel_to_plane_via_ray(
                u + du * 30.0,
                v + dv * 30.0,
                self.cfg.intrinsics,
                self.cfg.plane,
            )
            vec = np.array([tag_xy_2[0] - tag_xy[0], tag_xy_2[1] - tag_xy[1]], dtype=np.float64)
            if np.linalg.norm(vec) > 1e-9:
                yaw_tag = float(np.arctan2(vec[1], vec[0]))
                yaw_r = float(np.arctan2(self.cfg.tag_to_base_se2.R[1, 0], self.cfg.tag_to_base_se2.R[0, 0]))
                yaw_base = yaw_tag + yaw_r

        base_xyz = np.array([base_xy[0], base_xy[1], float(self.cfg.table_z_m)], dtype=np.float64)
        return BaseTarget(
            pixel_uv=(float(u), float(v)),
            camera_xyz_m=p_cam,
            tag_xy_m=(float(tag_xy[0]), float(tag_xy[1])),
            base_xyz_m=base_xyz,
            yaw_base_rad=yaw_base,
        )
