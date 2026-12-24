"""Pure-pursuit lateral steering controller."""

from __future__ import annotations

import math

from mosaic_common.geometry import wrap_angle


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def pure_pursuit_steer(
    *,
    ego_x_m: float,
    ego_y_m: float,
    ego_yaw_rad: float,
    wheelbase_m: float,
    path_xy_m: list[tuple[float, float]],
    lookahead_m: float = 6.0,
    max_steer_rad: float = 0.5,
) -> float:
    if not path_xy_m:
        return 0.0
    target = path_xy_m[-1]
    for x, y in path_xy_m:
        if math.hypot(x - ego_x_m, y - ego_y_m) >= lookahead_m:
            target = (x, y)
            break
    dx = target[0] - ego_x_m
    dy = target[1] - ego_y_m
    alpha = wrap_angle(math.atan2(dy, dx) - ego_yaw_rad)
    ld = max(lookahead_m, math.hypot(dx, dy), 1e-3)
    steer = math.atan2(2.0 * wheelbase_m * math.sin(alpha), ld)
    return clamp(steer, -max_steer_rad, max_steer_rad)
