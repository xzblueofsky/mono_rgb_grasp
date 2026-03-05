#!/usr/bin/env bash
set -euo pipefail
IMAGE_PATH="${1:-/tmp/input.jpg}"
python -m mono_rgb_grasp.cli.validate_config --runtime-config configs/runtime.yaml --image "$IMAGE_PATH" --out data/config_report.json
