from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(slots=True)
class Pose6D:
    xyz: np.ndarray
    rpy: np.ndarray


class PinocchioKinematics:
    """URDF-based FK/IK wrapper, used by API functions 1 and 2."""

    def __init__(self, urdf_path: str, ee_frame: str, joint_names: list[str]):
        try:
            import pinocchio as pin  # type: ignore
            from scipy.optimize import least_squares  # type: ignore
        except Exception as exc:
            raise RuntimeError("pinocchio+scipy required: pip install 'mono-rgb-grasp[kinematics]'") from exc

        self.pin = pin
        self.least_squares = least_squares
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        self.ee_frame_id = self.model.getFrameId(ee_frame)
        if self.ee_frame_id == len(self.model.frames):
            raise ValueError(f"Frame not found: {ee_frame}")
        self.joint_names = joint_names

    def _joint_vector(self, joints_deg: np.ndarray) -> np.ndarray:
        q = self.pin.neutral(self.model)
        for name, deg in zip(self.joint_names, joints_deg):
            jid = self.model.getJointId(name)
            idx = self.model.joints[jid].idx_q
            q[idx] = np.deg2rad(float(deg))
        return q

    def forward_kinematics(self, joints_deg: np.ndarray) -> Pose6D:
        q = self._joint_vector(joints_deg)
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        t = self.data.oMf[self.ee_frame_id].translation.copy()
        rpy = np.array(self.pin.rpy.matrixToRpy(self.data.oMf[self.ee_frame_id].rotation), dtype=np.float64)
        return Pose6D(xyz=t, rpy=rpy)

    def inverse_kinematics(self, target_xyz: np.ndarray, initial_joints_deg: np.ndarray) -> np.ndarray:
        target_xyz = np.asarray(target_xyz, dtype=np.float64).reshape(3,)

        def residual(jdeg: np.ndarray) -> np.ndarray:
            pose = self.forward_kinematics(jdeg)
            return pose.xyz - target_xyz

        sol = self.least_squares(residual, np.asarray(initial_joints_deg, dtype=np.float64), max_nfev=200)
        if not sol.success:
            raise RuntimeError(f"IK failed: {sol.message}")
        return sol.x
