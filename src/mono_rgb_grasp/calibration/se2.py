from __future__ import annotations

import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np


@dataclass(slots=True)
class SE2Transform:
    R: np.ndarray
    t: np.ndarray

    def apply(self, xy: np.ndarray) -> np.ndarray:
        p = np.asarray(xy, dtype=np.float64).reshape(2,)
        return self.R @ p + self.t

    def to_dict(self) -> dict:
        return {"R": self.R.tolist(), "t": self.t.tolist()}



def estimate_se2_from_points(src_xy: np.ndarray, dst_xy: np.ndarray) -> SE2Transform:
    src = np.asarray(src_xy, dtype=np.float64)
    dst = np.asarray(dst_xy, dtype=np.float64)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 2 or src.shape[0] < 2:
        raise ValueError("src_xy and dst_xy must be (N, 2), N>=2")

    src_mean = src.mean(axis=0)
    dst_mean = dst.mean(axis=0)
    x = src - src_mean
    y = dst - dst_mean
    h = x.T @ y
    u, _, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1, :] *= -1
        r = vt.T @ u.T
    t = dst_mean - r @ src_mean
    return SE2Transform(R=r, t=t)


def load_pairs_json(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    obj = json.loads(Path(path).read_text(encoding="utf-8"))
    src = np.array(obj["src_tag_xy"], dtype=np.float64)
    dst = np.array(obj["dst_base_xy"], dtype=np.float64)
    return src, dst


def save_se2_json(path: str | Path, transform: SE2Transform) -> None:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(transform.to_dict(), ensure_ascii=False, indent=2), encoding="utf-8")


def load_se2_json(path: str | Path) -> SE2Transform:
    obj = json.loads(Path(path).read_text(encoding="utf-8"))
    return SE2Transform(R=np.array(obj["R"], dtype=np.float64), t=np.array(obj["t"], dtype=np.float64))
