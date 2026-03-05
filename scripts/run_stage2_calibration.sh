#!/usr/bin/env bash
set -euo pipefail
python -m mono_rgb_grasp.cli.calibrate_plane --input configs/plane_points.example.json --out configs/plane_model.json
python -m mono_rgb_grasp.cli.calibrate_base --pairs configs/point_pairs.example.json --out configs/tag_to_base_se2.json
