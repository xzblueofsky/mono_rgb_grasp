from __future__ import annotations

from pathlib import Path

import numpy as np

from mono_rgb_grasp.api.interfaces import GraspInterfaces
from mono_rgb_grasp.calibration.se2 import load_se2_json
from mono_rgb_grasp.config.consistency import AxisDirectionExpectation
from mono_rgb_grasp.geometry.types import CameraIntrinsics, PlaneModel
from mono_rgb_grasp.perception.segmentation import HSVRangeSegmenter
from mono_rgb_grasp.robot.kinematics import PinocchioKinematics
from mono_rgb_grasp.runtime.mapper import PixelToBaseConfig, PixelToBaseMapper
from mono_rgb_grasp.runtime.pipeline import RuntimePipeline


ROOT = Path(__file__).resolve().parents[1]

kin = PinocchioKinematics(
    urdf_path=str(ROOT / "models" / "so101_new_calib.urdf"),
    ee_frame="gripper_frame_link",
    joint_names=["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
)

intr = CameraIntrinsics(width=1280, height=720, fx=645.66, fy=644.83, cx=642.49, cy=362.65)
plane = PlaneModel(
    n=np.array([0.0, 0.0, 1.0]),
    d=-0.5,
    origin_cam=np.array([0.0, 0.0, 0.5]),
    x_hat=np.array([1.0, 0.0, 0.0]),
    y_hat=np.array([0.0, 1.0, 0.0]),
)
se2 = load_se2_json(ROOT / "configs" / "tag_to_base_se2.json")

segmenter = HSVRangeSegmenter(lower_hsv=(35, 60, 60), upper_hsv=(90, 255, 255))
mapper = PixelToBaseMapper(PixelToBaseConfig(intrinsics=intr, plane=plane, tag_to_base_se2=se2, table_z_m=0.03))
runtime = RuntimePipeline(segmenter, mapper)

api = GraspInterfaces(kinematics=kin, runtime_pipeline=runtime)

pose = api.joints_to_end_pose([0, 0, 0, 0, 0])
print("fk xyz:", pose.xyz)

q = api.end_pose_to_joints(target_xyz=[0.20, 0.10, 0.25], seed_joints_deg=[0, 0, 0, 0, 0])
print("ik q:", q)

traj = api.plan_joint_sequence(start_xyz=[0.20, 0.10, 0.25], end_xyz=[0.22, 0.12, 0.25], seed_joints_deg=[0, 0, 0, 0, 0], steps=5)
print("traj shape:", traj.shape)

report = api.validate_runtime_config(
    image_shape_hw=(720, 1280),
    expected_axis_direction=AxisDirectionExpectation(tag_x_to_base_x_sign=1, tag_y_to_base_y_sign=1),
)
print("config ok:", report.ok)
print("issues:", [x.code for x in report.issues])
