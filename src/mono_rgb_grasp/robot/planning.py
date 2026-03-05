from __future__ import annotations

import numpy as np


def linear_cartesian_waypoints(start_xyz: np.ndarray, end_xyz: np.ndarray, steps: int) -> np.ndarray:
    start = np.asarray(start_xyz, dtype=np.float64).reshape(3,)
    end = np.asarray(end_xyz, dtype=np.float64).reshape(3,)
    if steps < 2:
        raise ValueError("steps must be >= 2")
    alphas = np.linspace(0.0, 1.0, steps)
    return np.array([(1.0 - a) * start + a * end for a in alphas], dtype=np.float64)


def cartesian_to_joint_trajectory(kinematics, start_xyz: np.ndarray, end_xyz: np.ndarray, seed_joints_deg: np.ndarray, steps: int = 20) -> np.ndarray:
    waypoints = linear_cartesian_waypoints(start_xyz, end_xyz, steps)
    q_all = []
    seed = np.asarray(seed_joints_deg, dtype=np.float64)
    for pt in waypoints:
        q = kinematics.inverse_kinematics(pt, seed)
        q_all.append(q)
        seed = q
    return np.asarray(q_all, dtype=np.float64)
