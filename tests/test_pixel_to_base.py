import numpy as np

from mono_rgb_grasp.calibration.se2 import SE2Transform
from mono_rgb_grasp.geometry.types import CameraIntrinsics, PlaneModel
from mono_rgb_grasp.runtime.mapper import PixelToBaseConfig, PixelToBaseMapper


def test_pixel_to_base_simple_plane():
    intr = CameraIntrinsics(width=640, height=480, fx=600.0, fy=600.0, cx=320.0, cy=240.0)
    # z=1 plane in camera frame -> n=[0,0,1], d=-1
    plane = PlaneModel(
        n=np.array([0.0, 0.0, 1.0]),
        d=-1.0,
        origin_cam=np.array([0.0, 0.0, 1.0]),
        x_hat=np.array([1.0, 0.0, 0.0]),
        y_hat=np.array([0.0, 1.0, 0.0]),
    )
    se2 = SE2Transform(R=np.eye(2), t=np.array([0.1, -0.2]))
    mapper = PixelToBaseMapper(PixelToBaseConfig(intrinsics=intr, plane=plane, tag_to_base_se2=se2, table_z_m=0.03))

    target = mapper.map_pixel((320.0, 240.0))
    # principal point projects to (0,0,1), tag_xy=(0,0), base_xy=t
    assert np.allclose(target.camera_xyz_m, np.array([0.0, 0.0, 1.0]), atol=1e-8)
    assert np.allclose(target.base_xyz_m, np.array([0.1, -0.2, 0.03]), atol=1e-8)
