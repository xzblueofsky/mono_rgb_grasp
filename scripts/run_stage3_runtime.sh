#!/usr/bin/env bash
set -euo pipefail
IMAGE_PATH="${1:-/tmp/input.jpg}"
python -m mono_rgb_grasp.cli.run_runtime --image "$IMAGE_PATH" --config configs/runtime.yaml --out data/runtime_result.json
