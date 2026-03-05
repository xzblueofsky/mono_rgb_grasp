from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from mono_rgb_grasp.calibration.intrinsics import load_intrinsics_json
from mono_rgb_grasp.calibration.se2 import load_se2_json
from mono_rgb_grasp.geometry.types import PlaneModel
from mono_rgb_grasp.perception.segmentation import FastSAMTextSegmenter, HSVRangeSegmenter, MaskPathSegmenter
from mono_rgb_grasp.robot.controller import LeKiwiMotionController, MotionControlConfig
from mono_rgb_grasp.robot.kinematics import PinocchioKinematics
from mono_rgb_grasp.runtime.execute_motion import MoveToTargetConfig, move_robot_to_detected_target
from mono_rgb_grasp.runtime.mapper import PixelToBaseConfig, PixelToBaseMapper
from mono_rgb_grasp.runtime.pipeline import RuntimePipeline


def _load_plane(path: str) -> PlaneModel:
    obj = json.loads(Path(path).read_text(encoding="utf-8"))
    return PlaneModel(
        n=np.array(obj["n"], dtype=np.float64),
        d=float(obj["d"]),
        origin_cam=np.array(obj["origin_cam"], dtype=np.float64),
        x_hat=np.array(obj["x_hat"], dtype=np.float64),
        y_hat=np.array(obj["y_hat"], dtype=np.float64),
    )


def _build_runtime_pipeline(runtime_cfg_path: str) -> RuntimePipeline:
    cfg = yaml.safe_load(Path(runtime_cfg_path).read_text(encoding="utf-8"))

    intr = load_intrinsics_json(cfg["intrinsics_json"])
    se2 = load_se2_json(cfg["tag_to_base_se2_json"])
    plane = _load_plane(cfg["plane_model_json"])

    seg_cfg = cfg["segmentation"]
    backend = seg_cfg["backend"]
    if backend == "mask_file":
        segmenter = MaskPathSegmenter(mask_path=seg_cfg["mask_path"])
    elif backend == "hsv_range":
        segmenter = HSVRangeSegmenter(tuple(seg_cfg["lower_hsv"]), tuple(seg_cfg["upper_hsv"]))
    elif backend == "fastsam":
        segmenter = FastSAMTextSegmenter(
            weights=seg_cfg["weights"],
            text_prompt=seg_cfg["text_prompt"],
            device=seg_cfg.get("device", "cpu"),
        )
    else:
        raise ValueError(f"Unsupported segmentation backend: {backend}")

    mapper = PixelToBaseMapper(
        PixelToBaseConfig(
            intrinsics=intr,
            plane=plane,
            tag_to_base_se2=se2,
            table_z_m=float(cfg["table_z_m"]),
        )
    )
    return RuntimePipeline(segmenter=segmenter, mapper=mapper)


def main() -> None:
    parser = argparse.ArgumentParser(description="Complete move-to-target control: image -> target -> robot motion")
    parser.add_argument("--image", required=True)
    parser.add_argument("--runtime-config", default="configs/runtime.yaml")
    parser.add_argument("--control-config", default="configs/control.example.yaml")
    parser.add_argument("--out", default="data/motion_result.json")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    runtime = _build_runtime_pipeline(args.runtime_config)
    ccfg = yaml.safe_load(Path(args.control_config).read_text(encoding="utf-8"))

    kin = PinocchioKinematics(
        urdf_path=ccfg["urdf_path"],
        ee_frame=ccfg.get("ee_frame", "gripper_frame_link"),
        joint_names=ccfg.get(
            "joint_names",
            ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"],
        ),
    )

    controller = None
    if not args.dry_run:
        controller = LeKiwiMotionController(
            MotionControlConfig(
                remote_ip=ccfg["remote_ip"],
                fps=int(ccfg.get("fps", 30)),
                lift_mm=float(ccfg.get("lift_mm", 500.0)),
                robot_id=ccfg.get("robot_id", "mono_rgb_grasp"),
            )
        )

    result = move_robot_to_detected_target(
        runtime_pipeline=runtime,
        image_path=args.image,
        kinematics=kin,
        controller=controller,
        config=MoveToTargetConfig(
            pregrasp_offset_m=float(ccfg.get("pregrasp_offset_m", 0.08)),
            tol_m=float(ccfg.get("tol_m", 0.008)),
            max_iters=int(ccfg.get("max_iters", 220)),
            step_scale=float(ccfg.get("step_scale", 0.6)),
            damping=float(ccfg.get("damping", 0.03)),
            dry_run=bool(args.dry_run),
        ),
    )

    out = {
        "target_base_xyz_m": result.target_base_xyz_m,
        "pregrasp_base_xyz_m": result.pregrasp_base_xyz_m,
        "final_joints_deg": result.final_joints_deg,
        "reached_pregrasp": result.reached_pregrasp,
        "reached_target": result.reached_target,
    }
    txt = json.dumps(out, ensure_ascii=False, indent=2)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    Path(args.out).write_text(txt, encoding="utf-8")
    print(txt)
    print(f"[OK] motion result: {args.out}")


if __name__ == "__main__":
    main()
