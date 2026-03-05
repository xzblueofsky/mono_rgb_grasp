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


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage 3: Runtime inference (image -> base target)")
    parser.add_argument("--image", required=True)
    parser.add_argument("--config", default="configs/runtime.yaml")
    parser.add_argument("--out", default="data/runtime_result.json")
    args = parser.parse_args()

    cfg = yaml.safe_load(Path(args.config).read_text(encoding="utf-8"))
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
    pipeline = RuntimePipeline(segmenter=segmenter, mapper=mapper)

    target, meta = pipeline.infer_from_image(args.image)
    out = {
        "pixel_uv": [target.pixel_uv[0], target.pixel_uv[1]],
        "camera_xyz_m": target.camera_xyz_m.tolist(),
        "tag_xy_m": [target.tag_xy_m[0], target.tag_xy_m[1]],
        "base_xyz_m": target.base_xyz_m.tolist(),
        "yaw_base_rad": target.yaw_base_rad,
        "meta": meta,
    }

    p = Path(args.out)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(out, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(out, ensure_ascii=False, indent=2))
    print(f"[OK] runtime result: {p}")


if __name__ == "__main__":
    main()
