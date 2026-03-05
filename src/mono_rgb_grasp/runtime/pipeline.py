from __future__ import annotations

import cv2

from mono_rgb_grasp.geometry.types import BaseTarget
from mono_rgb_grasp.perception.segmentation import Segmenter
from mono_rgb_grasp.runtime.mapper import PixelToBaseMapper


class RuntimePipeline:
    """Online runtime: image -> segmentation -> pixel2base."""

    def __init__(self, segmenter: Segmenter, mapper: PixelToBaseMapper):
        self.segmenter = segmenter
        self.mapper = mapper

    def infer_from_image(self, image_path: str) -> tuple[BaseTarget, dict]:
        img = cv2.imread(image_path)
        if img is None:
            raise FileNotFoundError(image_path)

        seg = self.segmenter.segment(img)
        target = self.mapper.map_pixel(seg.centroid_uv, seg.axis_uv)
        meta = {
            "centroid_uv": [seg.centroid_uv[0], seg.centroid_uv[1]],
            "axis_uv": None if seg.axis_uv is None else [seg.axis_uv[0], seg.axis_uv[1]],
            "mask_shape": list(seg.mask.shape),
        }
        return target, meta
