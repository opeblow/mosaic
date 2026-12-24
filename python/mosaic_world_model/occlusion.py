"""Geometric line-of-sight occlusion reasoning using known map and tracked occluders."""

from __future__ import annotations

import math

from mosaic_common import WorldObject
from mosaic_sim.environment import StaticObstacle


def segment_intersects_aabb(
    ax: float, ay: float, bx: float, by: float,
    ox: float, oy: float, half_x: float, half_y: float,
) -> bool:
    """Liang-Barsky segment vs axis-aligned box intersection."""
    dx, dy = bx - ax, by - ay
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, ax - (ox - half_x)),
        (dx, (ox + half_x) - ax),
        (-dy, ay - (oy - half_y)),
        (dy, (oy + half_y) - ay),
    ):
        if abs(p) < 1e-12:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


def is_geometrically_occluded(
    target_xy: tuple[float, float],
    target_id: str,
    sensor_origins: list[tuple[float, float]],
    static_obstacles: list[StaticObstacle],
    world_objects: list[WorldObject],
    min_occluder_length_m: float = 3.0,
) -> float:
    """Return occlusion probability in [0, 1] from geometric line-of-sight.

    1.0 means every available sensor's ray to the target is blocked by a known
    static obstacle or a sufficiently large tracked object (e.g. a bus).
    0.0 means at least one sensor has an unobstructed line of sight.
    """
    tx, ty = target_xy
    if not sensor_origins:
        return 0.0
    boxes: list[tuple[float, float, float, float]] = [
        (o.center_x_m, o.center_y_m, o.length_m / 2, o.width_m / 2)
        for o in static_obstacles
    ]
    boxes.extend(
        (
            float(o.state_mean[0]),
            float(o.state_mean[1]),
            o.length_m / 2,
            o.width_m / 2,
        )
        for o in world_objects
        if o.stable_id != target_id and o.length_m >= min_occluder_length_m
    )
    for ox, oy in sensor_origins:
        if math.hypot(tx - ox, ty - oy) <= 1e-6:
            return 0.0
        blocked = any(
            segment_intersects_aabb(ox, oy, tx, ty, cx, cy, hx, hy)
            for cx, cy, hx, hy in boxes
        )
        if not blocked:
            return 0.0
    return 1.0
