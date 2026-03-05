from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

import cv2
import numpy as np

from mono_rgb_grasp.geometry.types import SegmentationResult


class Segmenter(Protocol):
    def segment(self, image_bgr: np.ndarray) -> SegmentationResult: ...


@dataclass(slots=True)
class HSVRangeSegmenter:
    """Simple baseline segmenter for quick bring-up without DL model."""

    lower_hsv: tuple[int, int, int]
    upper_hsv: tuple[int, int, int]

    def segment(self, image_bgr: np.ndarray) -> SegmentationResult:
        hsv = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(self.lower_hsv), np.array(self.upper_hsv))
        return _postprocess_mask(mask)


@dataclass(slots=True)
class FastSAMTextSegmenter:
    weights: str
    text_prompt: str
    device: str = "cpu"
    imgsz: int = 640
    conf: float = 0.25
    iou: float = 0.9

    def segment(self, image_bgr: np.ndarray) -> SegmentationResult:
        try:
            from ultralytics.models.fastsam import FastSAMPredictor  # type: ignore
        except Exception as exc:
            raise RuntimeError("ultralytics is required: pip install 'mono-rgb-grasp[sam]'") from exc

        predictor = FastSAMPredictor(
            overrides={
                "conf": float(self.conf),
                "iou": float(self.iou),
                "task": "segment",
                "mode": "predict",
                "model": self.weights,
                "save": False,
                "imgsz": int(self.imgsz),
                "device": self.device,
            }
        )
        results = predictor(image_bgr)
        prompted = predictor.prompt(results, texts=self.text_prompt)
        r0 = prompted[0]
        if r0.masks is None or len(r0.masks.data) == 0:
            raise RuntimeError("FastSAM produced no mask")

        idx = 0
        if getattr(r0, "boxes", None) is not None and len(r0.boxes) == len(r0.masks.data):
            idx = int(np.argmax(r0.boxes.conf.cpu().numpy()))

        mask = (r0.masks.data[idx].cpu().numpy() > 0.5).astype(np.uint8) * 255
        mask = cv2.resize(mask, (image_bgr.shape[1], image_bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        return _postprocess_mask(mask)


@dataclass(slots=True)
class MaskPathSegmenter:
    mask_path: str

    def segment(self, image_bgr: np.ndarray) -> SegmentationResult:
        mask = cv2.imread(self.mask_path, cv2.IMREAD_GRAYSCALE)
        if mask is None:
            raise FileNotFoundError(self.mask_path)
        if mask.shape[:2] != image_bgr.shape[:2]:
            mask = cv2.resize(mask, (image_bgr.shape[1], image_bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
        _, mask = cv2.threshold(mask, 127, 255, cv2.THRESH_BINARY)
        return _postprocess_mask(mask)


def _postprocess_mask(mask: np.ndarray) -> SegmentationResult:
    n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n_labels <= 1:
        raise RuntimeError("No foreground found in mask")

    largest_label = int(np.argmax(stats[1:, cv2.CC_STAT_AREA]) + 1)
    clean = np.where(labels == largest_label, 255, 0).astype(np.uint8)

    ys, xs = np.where(clean > 0)
    cu = float(xs.mean())
    cv = float(ys.mean())

    pts = np.column_stack((xs, ys)).astype(np.float64)
    axis = None
    if pts.shape[0] >= 3:
        cov = np.cov(pts, rowvar=False)
        eigvals, eigvecs = np.linalg.eigh(cov)
        principal = eigvecs[:, np.argmax(eigvals)]
        axis = (float(principal[0]), float(principal[1]))

    return SegmentationResult(mask=clean, centroid_uv=(cu, cv), axis_uv=axis)
