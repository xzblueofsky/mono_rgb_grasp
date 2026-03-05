from __future__ import annotations

import argparse

from mono_rgb_grasp.calibration.intrinsics import dump_realsense_intrinsics


def main() -> None:
    parser = argparse.ArgumentParser(description="Stage 1: Dump RGB camera intrinsics from D455")
    parser.add_argument("--out", default="configs/camera_intrinsics.json")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    dump_realsense_intrinsics(output=args.out, width=args.width, height=args.height, fps=args.fps)
    print(f"[OK] intrinsics saved: {args.out}")


if __name__ == "__main__":
    main()
