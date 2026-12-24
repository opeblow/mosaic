"""2D coordinate transformations and geometry helpers (world_enu, ego_body, sensor)."""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

import numpy as np

from mosaic_common.types import Pose2D, SensorMountPose


def _pose_coords(mount: Pose2D | SensorMountPose | Mapping[str, Any]) -> tuple[float, float, float]:
    if isinstance(mount, Mapping):
        return float(mount["x_m"]), float(mount["y_m"]), float(mount["yaw_rad"])
    return float(mount.x_m), float(mount.y_m), float(mount.yaw_rad)


def wrap_angle(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def rotation_matrix(yaw_rad: float) -> np.ndarray:
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    return np.array([[c, -s], [s, c]], dtype=float)


def world_to_local(
    x_m: float, y_m: float, mount: Pose2D | SensorMountPose | Mapping[str, Any]
) -> tuple[float, float]:
    mx, my, yaw = _pose_coords(mount)
    dx, dy = x_m - mx, y_m - my
    c, s = math.cos(yaw), math.sin(yaw)
    return (c * dx + s * dy, -s * dx + c * dy)


def local_to_world(
    x_local: float, y_local: float, mount: Pose2D | SensorMountPose | Mapping[str, Any]
) -> tuple[float, float]:
    mx, my, yaw = _pose_coords(mount)
    c, s = math.cos(yaw), math.sin(yaw)
    return (mx + c * x_local - s * y_local, my + s * x_local + c * y_local)


def cartesian_to_polar(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


def polar_to_cartesian(range_m: float, bearing_rad: float) -> tuple[float, float]:
    return range_m * math.cos(bearing_rad), range_m * math.sin(bearing_rad)


def rotate_covariance_2d(
    cov_xy: tuple[float, float, float], yaw_rad: float
) -> tuple[float, float, float]:
    cxx, cxy, cyy = cov_xy
    R = rotation_matrix(yaw_rad)
    C = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
    Cw = R @ C @ R.T
    return float(Cw[0, 0]), float(Cw[0, 1]), float(Cw[1, 1])


def transform_covariance_polar_to_world_xy(
    range_m: float,
    bearing_rad: float,
    range_std_m: float,
    bearing_std_rad: float,
    mount_yaw_rad: float,
) -> tuple[float, float, float]:
    """First-order covariance propagation from polar sensor measurement to world XY."""
    c, s = math.cos(bearing_rad), math.sin(bearing_rad)
    J = np.array([[c, -range_m * s], [s, range_m * c]], dtype=float)
    R = np.diag([range_std_m**2, bearing_std_rad**2])
    C_sensor = J @ R @ J.T
    R_w = rotation_matrix(mount_yaw_rad)
    C_world = R_w @ C_sensor @ R_w.T
    return float(C_world[0, 0]), float(C_world[0, 1]), float(C_world[1, 1])


def point_to_segment_distance(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def obb_corners(
    x: float, y: float, yaw_rad: float, length_m: float, width_m: float
) -> list[tuple[float, float]]:
    """World_enu corners of a yaw-oriented rectangle centered at (x, y)."""
    hl, hw = length_m / 2.0, width_m / 2.0
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    local = [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]
    return [(x + c * lx - s * ly, y + s * lx + c * ly) for lx, ly in local]


def _obb_axes(yaw_a: float, yaw_b: float) -> list[tuple[float, float]]:
    return [
        (math.cos(yaw_a), math.sin(yaw_a)),
        (-math.sin(yaw_a), math.cos(yaw_a)),
        (math.cos(yaw_b), math.sin(yaw_b)),
        (-math.sin(yaw_b), math.cos(yaw_b)),
    ]


def obb_clearance(
    ax: float,
    ay: float,
    ayaw: float,
    al: float,
    aw: float,
    bx: float,
    by: float,
    byaw: float,
    bl: float,
    bw: float,
) -> float:
    """Conservative SAT-based clearance (0.0 when overlapping).

    Returns the largest positive separating-axis gap, a lower bound on the true
    Euclidean distance between the two oriented boxes, so risk checks are never
    optimistic about collision.
    """
    ca = obb_corners(ax, ay, ayaw, al, aw)
    cb = obb_corners(bx, by, byaw, bl, bw)
    max_gap = -float("inf")
    for axis_x, axis_y in _obb_axes(ayaw, byaw):
        pa = [p[0] * axis_x + p[1] * axis_y for p in ca]
        pb = [p[0] * axis_x + p[1] * axis_y for p in cb]
        gap = max(min(pa) - max(pb), min(pb) - max(pa))
        max_gap = max(max_gap, gap)
    return max(0.0, max_gap)


def obb_overlap(
    ax: float,
    ay: float,
    ayaw: float,
    al: float,
    aw: float,
    bx: float,
    by: float,
    byaw: float,
    bl: float,
    bw: float,
    tol: float = 1e-9,
) -> bool:
    return (
        obb_clearance(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw) <= tol
    )


def obb_projected_clearance(
    ax: float,
    ay: float,
    ayaw: float,
    al: float,
    aw: float,
    bx: float,
    by: float,
    byaw: float,
    bl: float,
    bw: float,
) -> float:
    """Axis-aligned projected clearance (yaw-aware) for reporting."""
    ahx = abs(math.cos(ayaw)) * al / 2 + abs(math.sin(ayaw)) * aw / 2
    ahy = abs(math.sin(ayaw)) * al / 2 + abs(math.cos(ayaw)) * aw / 2
    bhx = abs(math.cos(byaw)) * bl / 2 + abs(math.sin(byaw)) * bw / 2
    bhy = abs(math.sin(byaw)) * bl / 2 + abs(math.cos(byaw)) * bw / 2
    dx = abs(ax - bx) - (ahx + bhx)
    dy = abs(ay - by) - (ahy + bhy)
    if dx <= 0 and dy <= 0:
        return 0.0
    return math.hypot(max(dx, 0.0), max(dy, 0.0))


def swept_obb_overlap(
    prev_a: tuple[float, float, float],
    curr_a: tuple[float, float, float],
    dims_a: tuple[float, float],
    prev_b: tuple[float, float, float],
    curr_b: tuple[float, float, float],
    dims_b: tuple[float, float],
    samples: int = 12,
) -> bool:
    """Interpolated OBB overlap test between two consecutive poses of each body."""
    al, aw = dims_a
    bl, bw = dims_b
    for i in range(samples + 1):
        t = i / samples
        ax = prev_a[0] + (curr_a[0] - prev_a[0]) * t
        ay = prev_a[1] + (curr_a[1] - prev_a[1]) * t
        ayaw = prev_a[2] + (curr_a[2] - prev_a[2]) * t
        bx = prev_b[0] + (curr_b[0] - prev_b[0]) * t
        by = prev_b[1] + (curr_b[1] - prev_b[1]) * t
        byaw = prev_b[2] + (curr_b[2] - prev_b[2]) * t
        if obb_overlap(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw):
            return True
    return False
