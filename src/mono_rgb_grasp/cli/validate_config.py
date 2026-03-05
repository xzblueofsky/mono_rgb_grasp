from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
import yaml

from mono_rgb_grasp.calibration.intrinsics import load_intrinsics_json
from mono_rgb_grasp.calibration.se2 import load_se2_json
from mono_rgb_grasp.config.consistency import AxisDirectionExpectation, validate_config_consistency
from mono_rgb_grasp.geometry.types import PlaneModel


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
    parser = argparse.ArgumentParser(description="Validate runtime config consistency")
    parser.add_argument("--runtime-config", default="configs/runtime.yaml")
    parser.add_argument("--image", default=None, help="optional image to check resolution consistency")
    parser.add_argument("--expect-tag-x-to-base-x", type=int, choices=[-1, 1], default=1)
    parser.add_argument("--expect-tag-y-to-base-y", type=int, choices=[-1, 1], default=1)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()

    cfg = yaml.safe_load(Path(args.runtime_config).read_text(encoding="utf-8"))
    intr = load_intrinsics_json(cfg["intrinsics_json"])
    plane = _load_plane(cfg["plane_model_json"])
    se2 = load_se2_json(cfg["tag_to_base_se2_json"])

    image_shape = None
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise FileNotFoundError(args.image)
        image_shape = (img.shape[0], img.shape[1])

    report = validate_config_consistency(
        intrinsics=intr,
        plane=plane,
        se2_R=se2.R,
        se2_t=se2.t,
        table_z_m=float(cfg["table_z_m"]),
        image_shape_hw=image_shape,
        expected_axis_direction=AxisDirectionExpectation(
            tag_x_to_base_x_sign=args.expect_tag_x_to_base_x,
            tag_y_to_base_y_sign=args.expect_tag_y_to_base_y,
        ),
    )

    txt = json.dumps(report.to_dict(), ensure_ascii=False, indent=2)
    print(txt)
    if args.out:
        Path(args.out).write_text(txt, encoding="utf-8")

    if not report.ok:
        raise SystemExit(2)


if __name__ == "__main__":
    main()
