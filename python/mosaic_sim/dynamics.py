"""Deterministic kinematic bicycle model and agent motion (Euler integration)."""

from __future__ import annotations

import math

from mosaic_common.geometry import wrap_angle
from mosaic_common.types import Pose2D, VehicleState


def bicycle_step(
    state: VehicleState,
    accel_m_s2: float,
    steer_rad: float,
    dt_s: float,
    wheelbase_m: float = 2.8,
    max_accel_m_s2: float = 3.0,
    max_decel_m_s2: float = -6.0,
    max_speed_m_s: float = 30.0,
    max_steer_rad: float = 0.5,
) -> VehicleState:
    a = max(max_decel_m_s2, min(max_accel_m_s2, accel_m_s2))
    delta = max(-max_steer_rad, min(max_steer_rad, steer_rad))
    speed = max(0.0, min(max_speed_m_s, state.speed_m_s + a * dt_s))
    yaw_prev = state.pose.yaw_rad
    yaw_rate = (speed / wheelbase_m) * math.tan(delta)
    yaw = wrap_angle(yaw_prev + yaw_rate * dt_s)
    x = state.pose.x_m + speed * math.cos(yaw_prev) * dt_s
    y_next = state.pose.y_m + speed * math.sin(yaw_prev) * dt_s
    return VehicleState(
        pose=Pose2D(x_m=x, y_m=y_next, yaw_rad=yaw),
        speed_m_s=speed,
        accel_m_s2=a,
        steer_rad=delta,
    )


def scripted_speed_update(
    speed_m_s: float,
    at_s: float,
    now_s: float,
    dt_s: float,
    action: str,
    target_speed_m_s: float,
    accel_m_s2: float,
) -> float:
    """Advance an agent speed according to a deterministic timed script step."""
    del at_s
    del now_s
    if action == "set_speed":
        return max(0.0, target_speed_m_s)
    rate = accel_m_s2 if action == "accelerate_to" else -abs(accel_m_s2)
    if action == "decelerate_to":
        return max(target_speed_m_s, speed_m_s + rate * dt_s)
    if action == "accelerate_to":
        return min(target_speed_m_s, speed_m_s + rate * dt_s)
    return speed_m_s
