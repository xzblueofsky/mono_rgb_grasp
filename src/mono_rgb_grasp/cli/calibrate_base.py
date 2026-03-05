from __future__ import annotations

import argparse

from mono_rgb_grasp.calibration.se2 import estimate_se2_from_points, load_pairs_json, save_se2_json


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage 2: Calibrate tag-plane to robot-base SE2")
    parser.add_argument("--pairs", required=True, help="JSON containing src_tag_xy and dst_base_xy")
    parser.add_argument("--out", default="configs/tag_to_base_se2.json")
    args = parser.parse_args()

    src, dst = load_pairs_json(args.pairs)
    t = estimate_se2_from_points(src, dst)
    save_se2_json(args.out, t)
    print(f"[OK] SE2 saved: {args.out}")


if __name__ == "__main__":
    main()
