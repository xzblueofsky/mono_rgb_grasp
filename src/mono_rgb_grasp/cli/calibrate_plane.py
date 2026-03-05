from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from mono_rgb_grasp.calibration.plane import calibrate_plane_from_points, save_plane_json


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage 2: Calibrate camera-table plane from sampled 3D points")
    parser.add_argument("--input", required=True, help="JSON: points_cam_xyz, origin_hint, x_hint")
    parser.add_argument("--out", default="configs/plane_model.json")
    args = parser.parse_args()

    obj = json.loads(Path(args.input).read_text(encoding="utf-8"))
    points = np.array(obj["points_cam_xyz"], dtype=np.float64)
    origin_hint = np.array(obj["origin_hint"], dtype=np.float64)
    x_hint = np.array(obj["x_hint"], dtype=np.float64)

    plane = calibrate_plane_from_points(points, origin_hint, x_hint)
    save_plane_json(args.out, plane)
    print(f"[OK] plane model saved: {args.out}")


if __name__ == "__main__":
    main()
