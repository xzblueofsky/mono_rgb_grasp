#!/usr/bin/env bash
set -euo pipefail
IMAGE_PATH="${1:-/tmp/input.jpg}"
python -m mono_rgb_grasp.cli.move_to_target --image "$IMAGE_PATH" --runtime-config configs/runtime.yaml --control-config configs/control.example.yaml --out data/motion_result.json
