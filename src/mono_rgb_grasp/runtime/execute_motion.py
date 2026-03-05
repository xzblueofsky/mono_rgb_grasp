from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from mono_rgb_grasp.robot.controller import LeKiwiMotionController
from mono_rgb_grasp.robot.kinematics import PinocchioKinematics
from mono_rgb_grasp.runtime.pipeline import RuntimePipeline


@dataclass(slots=True)
class MotionResult:
    target_base_xyz_m: list[float]
    pregrasp_base_xyz_m: list[float]
    final_joints_deg: list[float]
    reached_pregrasp: bool
    reached_target: bool


@dataclass(slots=True)
class MoveToTargetConfig:
    pregrasp_offset_m: float = 0.08
    tol_m: float = 0.008
    max_iters: int = 220
    step_scale: float = 0.6
    damping: float = 0.03
    dry_run: bool = False


def _servo_to_xyz(
    *,
    controller: LeKiwiMotionController,
    kinematics: PinocchioKinematics,
    q_seed_deg: np.ndarray,
    target_xyz_m: np.ndarray,
    cfg: MoveToTargetConfig,
) -> tuple[np.ndarray, bool]:
    q_cmd = np.asarray(q_seed_deg, dtype=np.float64)
    reached = False

    for _ in range(cfg.max_iters):
        q_cmd, err, _ = kinematics.step_towards_position(
            q_cmd,
            target_xyz_m,
            step_scale=cfg.step_scale,
            damping=cfg.damping,
        )
        obs = controller.get_observation()
        controller.send_left_joint_action(obs, kinematics.joint_names, q_cmd)
        if err < cfg.tol_m:
            reached = True
            break
        controller.sleep_step()

    return q_cmd, reached


def move_robot_to_detected_target(
    *,
    runtime_pipeline: RuntimePipeline,
    image_path: str,
    kinematics: PinocchioKinematics,
    controller: LeKiwiMotionController | None,
    config: MoveToTargetConfig,
) -> MotionResult:
    target, _ = runtime_pipeline.infer_from_image(image_path)
    target_xyz = np.asarray(target.base_xyz_m, dtype=np.float64)
    pregrasp_xyz = target_xyz.copy()
    pregrasp_xyz[2] += float(config.pregrasp_offset_m)

    if config.dry_run:
        return MotionResult(
            target_base_xyz_m=target_xyz.tolist(),
            pregrasp_base_xyz_m=pregrasp_xyz.tolist(),
            final_joints_deg=[],
            reached_pregrasp=False,
            reached_target=False,
        )

    if controller is None:
        raise ValueError("controller is required when dry_run is False")

    controller.connect()
    obs = controller.get_observation()
    q_seed = controller.read_left_joint_obs(obs, kinematics.joint_names)

    q_after_pre, ok_pre = _servo_to_xyz(
        controller=controller,
        kinematics=kinematics,
        q_seed_deg=q_seed,
        target_xyz_m=pregrasp_xyz,
        cfg=config,
    )

    q_after_grasp, ok_target = _servo_to_xyz(
        controller=controller,
        kinematics=kinematics,
        q_seed_deg=q_after_pre,
        target_xyz_m=target_xyz,
        cfg=config,
    )

    return MotionResult(
        target_base_xyz_m=target_xyz.tolist(),
        pregrasp_base_xyz_m=pregrasp_xyz.tolist(),
        final_joints_deg=q_after_grasp.tolist(),
        reached_pregrasp=ok_pre,
        reached_target=ok_target,
    )
