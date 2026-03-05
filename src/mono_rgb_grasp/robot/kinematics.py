from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(slots=True)
class Pose6D:
    xyz: np.ndarray
    rpy: np.ndarray


def _damped_least_squares_step(jacobian: np.ndarray, error_xyz: np.ndarray, damping: float) -> np.ndarray:
    jj_t = jacobian @ jacobian.T
    a = jj_t + (damping * damping) * np.eye(3)
    return jacobian.T @ np.linalg.solve(a, error_xyz)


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
        self.joint_ids = [self.model.getJointId(name) for name in joint_names]
        self.q_idx = [self.model.joints[jid].idx_q for jid in self.joint_ids]
        self.v_idx = [self.model.joints[jid].idx_v for jid in self.joint_ids]

    def joints_deg_to_q(self, joints_deg: np.ndarray) -> np.ndarray:
        q = self.pin.neutral(self.model)
        for idx_q, deg in zip(self.q_idx, joints_deg):
            q[idx_q] = np.deg2rad(float(deg))
        return q

    def q_to_joints_deg(self, q: np.ndarray) -> np.ndarray:
        return np.asarray([float(np.rad2deg(q[idx])) for idx in self.q_idx], dtype=np.float64)

    def forward_kinematics(self, joints_deg: np.ndarray) -> Pose6D:
        q = self.joints_deg_to_q(np.asarray(joints_deg, dtype=np.float64))
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        t = self.data.oMf[self.ee_frame_id].translation.copy()
        rpy = np.array(self.pin.rpy.matrixToRpy(self.data.oMf[self.ee_frame_id].rotation), dtype=np.float64)
        return Pose6D(xyz=t, rpy=rpy)

    def jacobian_pos(self, joints_deg: np.ndarray) -> np.ndarray:
        q = self.joints_deg_to_q(np.asarray(joints_deg, dtype=np.float64))
        self.pin.forwardKinematics(self.model, self.data, q)
        self.pin.updateFramePlacements(self.model, self.data)
        j6 = self.pin.computeFrameJacobian(
            self.model,
            self.data,
            q,
            self.ee_frame_id,
            self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        return np.asarray(j6[:3, :][:, self.v_idx], dtype=np.float64)

    def step_towards_position(
        self,
        joints_deg: np.ndarray,
        target_xyz: np.ndarray,
        *,
        step_scale: float = 0.6,
        damping: float = 0.03,
        max_delta_rad: float = 0.12,
    ) -> tuple[np.ndarray, float, np.ndarray]:
        joints = np.asarray(joints_deg, dtype=np.float64)
        target = np.asarray(target_xyz, dtype=np.float64).reshape(3,)

        pose = self.forward_kinematics(joints)
        err_vec = target - pose.xyz
        err = float(np.linalg.norm(err_vec))
        j = self.jacobian_pos(joints)

        dq = _damped_least_squares_step(j, err_vec, damping=damping)
        dq = np.clip(dq, -max_delta_rad, max_delta_rad)

        q = self.joints_deg_to_q(joints)
        for idx, dqi in zip(self.q_idx, dq):
            q[idx] += step_scale * float(dqi)
        return self.q_to_joints_deg(q), err, pose.xyz

    def inverse_kinematics(self, target_xyz: np.ndarray, initial_joints_deg: np.ndarray) -> np.ndarray:
        target_xyz = np.asarray(target_xyz, dtype=np.float64).reshape(3,)

        def residual(jdeg: np.ndarray) -> np.ndarray:
            pose = self.forward_kinematics(jdeg)
            return pose.xyz - target_xyz

        sol = self.least_squares(residual, np.asarray(initial_joints_deg, dtype=np.float64), max_nfev=200)
        if not sol.success:
            raise RuntimeError(f"IK failed: {sol.message}")
        return sol.x
