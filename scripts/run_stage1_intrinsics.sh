#!/usr/bin/env bash
set -euo pipefail
python -m mono_rgb_grasp.cli.intrinsics_dump --out configs/camera_intrinsics.json --width 1280 --height 720 --fps 30
