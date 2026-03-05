from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np

from mono_rgb_grasp.geometry.types import CameraIntrinsics, PlaneModel


Severity = Literal["error", "warning"]


@dataclass(slots=True)
class AxisDirectionExpectation:
    """Expected direction sign from tag-plane axes to base-plane axes."""

    tag_x_to_base_x_sign: Literal[-1, 1] = 1
    tag_y_to_base_y_sign: Literal[-1, 1] = 1


@dataclass(slots=True)
class ConsistencyIssue:
    severity: Severity
    code: str
    message: str


@dataclass(slots=True)
class ConsistencyReport:
    issues: list[ConsistencyIssue]

    @property
    def ok(self) -> bool:
        return all(i.severity != "error" for i in self.issues)

    def to_dict(self) -> dict:
        return {
            "ok": self.ok,
            "issues": [
                {"severity": i.severity, "code": i.code, "message": i.message}
                for i in self.issues
            ],
        }


def _add(issues: list[ConsistencyIssue], severity: Severity, code: str, message: str) -> None:
    issues.append(ConsistencyIssue(severity=severity, code=code, message=message))


def validate_config_consistency(
    *,
    intrinsics: CameraIntrinsics,
    plane: PlaneModel,
    se2_R: np.ndarray,
    se2_t: np.ndarray,
    table_z_m: float,
    image_shape_hw: tuple[int, int] | None = None,
    expected_axis_direction: AxisDirectionExpectation | None = None,
) -> ConsistencyReport:
    """Validate resolution, unit plausibility and axis-direction conventions."""

    issues: list[ConsistencyIssue] = []

    # 1) Resolution consistency
    if image_shape_hw is not None:
        h, w = int(image_shape_hw[0]), int(image_shape_hw[1])
        if w != intrinsics.width or h != intrinsics.height:
            _add(
                issues,
                "error",
                "RESOLUTION_MISMATCH",
                f"Image is {w}x{h}, but intrinsics are {intrinsics.width}x{intrinsics.height}.",
            )

    if intrinsics.fx <= 0 or intrinsics.fy <= 0:
        _add(issues, "error", "INVALID_FOCAL", "fx/fy must be positive.")

    if not (0 <= intrinsics.cx <= intrinsics.width and 0 <= intrinsics.cy <= intrinsics.height):
        _add(issues, "warning", "PRINCIPAL_POINT_RANGE", "cx/cy are outside image bounds.")

    # 2) Unit plausibility checks
    if abs(float(table_z_m)) > 2.0:
        _add(
            issues,
            "warning",
            "TABLE_Z_RANGE",
            f"table_z_m={table_z_m:.4f} is unusual for meters. Check m/mm mismatch.",
        )

    se2_R = np.asarray(se2_R, dtype=np.float64).reshape(2, 2)
    se2_t = np.asarray(se2_t, dtype=np.float64).reshape(2,)

    det_r = float(np.linalg.det(se2_R))
    if abs(det_r - 1.0) > 1e-2:
        _add(
            issues,
            "error",
            "SE2_ROTATION_INVALID",
            f"SE2 rotation determinant is {det_r:.5f}, expected near +1.",
        )

    if float(np.linalg.norm(se2_t)) > 5.0:
        _add(
            issues,
            "warning",
            "SE2_TRANSLATION_RANGE",
            f"SE2 translation norm={np.linalg.norm(se2_t):.3f}m seems large; check m/mm mismatch.",
        )

    # 3) Coordinate direction checks
    n = np.asarray(plane.n, dtype=np.float64).reshape(3,)
    x_hat = np.asarray(plane.x_hat, dtype=np.float64).reshape(3,)
    y_hat = np.asarray(plane.y_hat, dtype=np.float64).reshape(3,)

    handed = float(np.dot(np.cross(x_hat, y_hat), n))
    if handed < 0.0:
        _add(
            issues,
            "error",
            "PLANE_HANDEDNESS",
            "Plane axes are left-handed (cross(x_hat, y_hat) dot n < 0).",
        )

    if abs(np.linalg.norm(n) - 1.0) > 1e-2:
        _add(issues, "warning", "PLANE_NORMAL_NORM", "Plane normal is not unit length.")

    if expected_axis_direction is not None:
        bx = se2_R @ np.array([1.0, 0.0], dtype=np.float64)
        by = se2_R @ np.array([0.0, 1.0], dtype=np.float64)
        sx = 1 if bx[0] >= 0 else -1
        sy = 1 if by[1] >= 0 else -1

        if sx != expected_axis_direction.tag_x_to_base_x_sign:
            _add(
                issues,
                "warning",
                "AXIS_X_DIRECTION",
                "tag +X to base +X direction differs from expectation.",
            )
        if sy != expected_axis_direction.tag_y_to_base_y_sign:
            _add(
                issues,
                "warning",
                "AXIS_Y_DIRECTION",
                "tag +Y to base +Y direction differs from expectation.",
            )

    return ConsistencyReport(issues=issues)
