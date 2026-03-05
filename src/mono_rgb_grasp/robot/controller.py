from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(slots=True)
class MotionControlConfig:
    remote_ip: str
    fps: int = 30
    lift_mm: float = 500.0
    robot_id: str = "mono_rgb_grasp"


class LeKiwiMotionController:
    """Thin wrapper around LeKiwiClient for left-arm joint streaming."""

    def __init__(self, cfg: MotionControlConfig):
        try:
            from lerobot.robots.alohamini import LeKiwiClient, LeKiwiClientConfig  # type: ignore
            from lerobot.utils.robot_utils import precise_sleep  # type: ignore
        except Exception as exc:
            raise RuntimeError("lerobot is required for hardware motion control") from exc

        self._LeKiwiClient = LeKiwiClient
        self._LeKiwiClientConfig = LeKiwiClientConfig
        self._precise_sleep = precise_sleep
        self.cfg = cfg
        self.client = None

    def connect(self) -> None:
        self.client = self._LeKiwiClient(
            self._LeKiwiClientConfig(remote_ip=self.cfg.remote_ip, id=self.cfg.robot_id)
        )
        self.client.connect()

    def get_observation(self) -> dict:
        if self.client is None:
            raise RuntimeError("Controller is not connected")
        return self.client.get_observation()

    @staticmethod
    def read_left_joint_obs(obs: dict, joint_names: list[str]) -> np.ndarray:
        vals = []
        for j in joint_names:
            vals.append(float(obs[f"arm_left_{j}.pos"]))
        return np.asarray(vals, dtype=np.float64)

    def send_left_joint_action(
        self,
        obs: dict,
        joint_names: list[str],
        q_deg: np.ndarray,
        gripper_pos: float | None = None,
    ) -> None:
        if self.client is None:
            raise RuntimeError("Controller is not connected")

        action = {}
        for name, q in zip(joint_names, q_deg):
            action[f"arm_left_{name}.pos"] = float(q)

        action["arm_left_gripper.pos"] = (
            float(gripper_pos) if gripper_pos is not None else float(obs.get("arm_left_gripper.pos", 50.0))
        )

        # Keep right arm static and base not moving.
        action["arm_right_shoulder_pan.pos"] = float(obs.get("arm_right_shoulder_pan.pos", 0.0))
        action["arm_right_shoulder_lift.pos"] = float(obs.get("arm_right_shoulder_lift.pos", 0.0))
        action["arm_right_elbow_flex.pos"] = float(obs.get("arm_right_elbow_flex.pos", 0.0))
        action["arm_right_wrist_flex.pos"] = float(obs.get("arm_right_wrist_flex.pos", 0.0))
        action["arm_right_wrist_roll.pos"] = float(obs.get("arm_right_wrist_roll.pos", 0.0))
        action["arm_right_gripper.pos"] = float(obs.get("arm_right_gripper.pos", 50.0))

        action["x.vel"] = 0.0
        action["y.vel"] = 0.0
        action["theta.vel"] = 0.0
        action["lift_axis.height_mm"] = float(self.cfg.lift_mm)

        self.client.send_action(action)

    def sleep_step(self) -> None:
        self._precise_sleep(1.0 / max(self.cfg.fps, 1))
