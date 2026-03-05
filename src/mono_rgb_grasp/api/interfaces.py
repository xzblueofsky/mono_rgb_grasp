from __future__ import annotations

import numpy as np

from mono_rgb_grasp.robot.kinematics import PinocchioKinematics, Pose6D
from mono_rgb_grasp.robot.planning import cartesian_to_joint_trajectory
from mono_rgb_grasp.runtime.pipeline import RuntimePipeline


class GraspInterfaces:
    """Project-level stable APIs for downstream integration."""

    def __init__(self, kinematics: PinocchioKinematics, runtime_pipeline: RuntimePipeline):
        self.kinematics = kinematics
        self.runtime = runtime_pipeline

    def joints_to_end_pose(self, joints_deg: list[float] | np.ndarray) -> Pose6D:
        """(1) 输入关节角 -> 输出末端位姿。"""
        return self.kinematics.forward_kinematics(np.asarray(joints_deg, dtype=np.float64))

    def end_pose_to_joints(self, target_xyz: list[float] | np.ndarray, seed_joints_deg: list[float] | np.ndarray) -> np.ndarray:
        """(2) 输入末端位置 -> 输出关键角（此处返回一组IK解）。"""
        return self.kinematics.inverse_kinematics(
            np.asarray(target_xyz, dtype=np.float64),
            np.asarray(seed_joints_deg, dtype=np.float64),
        )

    def plan_joint_sequence(self, start_xyz: list[float], end_xyz: list[float], seed_joints_deg: list[float], steps: int = 20) -> np.ndarray:
        """(3) 输入起点/终点坐标 -> 输出关节角动作序列。"""
        return cartesian_to_joint_trajectory(
            self.kinematics,
            np.asarray(start_xyz, dtype=np.float64),
            np.asarray(end_xyz, dtype=np.float64),
            np.asarray(seed_joints_deg, dtype=np.float64),
            steps=steps,
        )

    def segment_image(self, image_path: str) -> tuple:
        """(4) 输入图片 -> 输出分割结果（mask + 几何信息）。"""
        target, meta = self.runtime.infer_from_image(image_path)
        return target, meta

    def pixel_to_base(self, image_path: str):
        """(5) 输入图片（内部取目标像素） -> 输出机械臂base坐标。"""
        target, _ = self.runtime.infer_from_image(image_path)
        return target.base_xyz_m
