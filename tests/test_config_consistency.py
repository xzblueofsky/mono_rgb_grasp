import numpy as np

from mono_rgb_grasp.config.consistency import AxisDirectionExpectation, validate_config_consistency
from mono_rgb_grasp.geometry.types import CameraIntrinsics, PlaneModel


def test_validate_config_consistency_ok_case():
    intr = CameraIntrinsics(width=1280, height=720, fx=600.0, fy=600.0, cx=640.0, cy=360.0)
    plane = PlaneModel(
        n=np.array([0.0, 0.0, 1.0]),
        d=-0.5,
        origin_cam=np.array([0.0, 0.0, 0.5]),
        x_hat=np.array([1.0, 0.0, 0.0]),
        y_hat=np.array([0.0, 1.0, 0.0]),
    )
    report = validate_config_consistency(
        intrinsics=intr,
        plane=plane,
        se2_R=np.eye(2),
        se2_t=np.array([0.2, 0.1]),
        table_z_m=0.03,
        image_shape_hw=(720, 1280),
        expected_axis_direction=AxisDirectionExpectation(1, 1),
    )
    assert report.ok


def test_validate_config_consistency_resolution_error():
    intr = CameraIntrinsics(width=1280, height=720, fx=600.0, fy=600.0, cx=640.0, cy=360.0)
    plane = PlaneModel(
        n=np.array([0.0, 0.0, 1.0]),
        d=-0.5,
        origin_cam=np.array([0.0, 0.0, 0.5]),
        x_hat=np.array([1.0, 0.0, 0.0]),
        y_hat=np.array([0.0, 1.0, 0.0]),
    )
    report = validate_config_consistency(
        intrinsics=intr,
        plane=plane,
        se2_R=np.eye(2),
        se2_t=np.array([0.2, 0.1]),
        table_z_m=0.03,
        image_shape_hw=(1080, 1920),
    )
    assert not report.ok
    assert any(i.code == "RESOLUTION_MISMATCH" for i in report.issues)
