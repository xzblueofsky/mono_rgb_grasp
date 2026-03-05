from __future__ import annotations

import json
from pathlib import Path

from mono_rgb_grasp.geometry.types import CameraIntrinsics


def save_intrinsics_json(path: str | Path, intrinsics: CameraIntrinsics) -> None:
    payload = {
        "camera": {
            "width": intrinsics.width,
            "height": intrinsics.height,
            "fx": intrinsics.fx,
            "fy": intrinsics.fy,
            "cx": intrinsics.cx,
            "cy": intrinsics.cy,
        }
    }
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def load_intrinsics_json(path: str | Path) -> CameraIntrinsics:
    obj = json.loads(Path(path).read_text(encoding="utf-8"))
    cam = obj["camera"] if "camera" in obj else obj
    return CameraIntrinsics(
        width=int(cam["width"]),
        height=int(cam["height"]),
        fx=float(cam["fx"]),
        fy=float(cam["fy"]),
        cx=float(cam["cx"]),
        cy=float(cam["cy"]),
    )


def dump_realsense_intrinsics(output: str | Path, width: int = 1280, height: int = 720, fps: int = 30) -> None:
    try:
        import pyrealsense2 as rs  # type: ignore
    except Exception as exc:
        raise RuntimeError("pyrealsense2 is required: pip install 'mono-rgb-grasp[realsense]'") from exc

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    profile = pipeline.start(config)
    try:
        color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = color_stream.get_intrinsics()
    finally:
        pipeline.stop()

    save_intrinsics_json(
        output,
        CameraIntrinsics(
            width=intr.width,
            height=intr.height,
            fx=intr.fx,
            fy=intr.fy,
            cx=intr.ppx,
            cy=intr.ppy,
        ),
    )
