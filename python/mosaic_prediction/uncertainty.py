"""Covariance propagation for CV, CTRV and lane-following prediction models."""

from __future__ import annotations

import math

import numpy as np
from mosaic_world_model.object_state import process_noise as cv_process_noise
from mosaic_world_model.object_state import transition_matrix as cv_transition_matrix


def cv_step(p: np.ndarray, q_m2_s3: float, dt_s: float) -> np.ndarray:
    f = cv_transition_matrix(dt_s)
    q = cv_process_noise(dt_s, q_m2_s3)
    return f @ p @ f.T + q


def ctrv_state_from_world(
    state_mean: tuple[float, float, float, float],
    covariance: tuple[tuple[float, float, float, float], ...],
    heading_rad: float,
    yaw_rate_rad_s: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Map 4D world [x,y,vx,vy] state into 5D CTRV [x,y,v,yaw,omega]."""
    x, y, vx, vy = state_mean
    v = math.hypot(vx, vy)
    yaw = math.atan2(vy, vx) if v > 0.2 else heading_rad
    c, s = math.cos(yaw), math.sin(yaw)
    j = np.array(
        [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, c, s],
            [0.0, 0.0, -s / max(v, 0.5), c / max(v, 0.5)],
        ],
        dtype=float,
    )
    p4 = np.array(covariance, dtype=float)
    p5 = np.zeros((5, 5), dtype=float)
    p5[:4, :4] = j @ p4 @ j.T
    p5[4, 4] = 0.05
    state5 = np.array([x, y, max(v, 0.0), yaw, yaw_rate_rad_s], dtype=float)
    return state5, p5


def ctrv_step(
    state5: np.ndarray,
    p5: np.ndarray,
    dt_s: float,
    accel_m_s2: float = 0.0,
    q_accel_m2_s3: float = 1.0,
    q_yaw_rate_rad2_s3: float = 0.01,
) -> tuple[np.ndarray, np.ndarray]:
    """Propagate CTRV state and covariance with first-order Jacobian linearization."""
    x, y, v, yaw, omega = (float(a) for a in state5)
    c, s = math.cos(yaw), math.sin(yaw)
    x_next = x + v * c * dt_s
    y_next = y + v * s * dt_s
    v_next = max(0.0, v + accel_m_s2 * dt_s)
    yaw_next = yaw + omega * dt_s
    state_next = np.array([x_next, y_next, v_next, yaw_next, omega], dtype=float)

    f = np.array(
        [
            [1.0, 0.0, c * dt_s, -v * s * dt_s, 0.0],
            [0.0, 1.0, s * dt_s, v * c * dt_s, 0.0],
            [0.0, 0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0, dt_s],
            [0.0, 0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    dt = dt_s
    q = np.zeros((5, 5), dtype=float)
    q[0, 0] = q_accel_m2_s3 * dt**4 / 4.0
    q[0, 2] = q_accel_m2_s3 * dt**3 / 2.0
    q[2, 0] = q[0, 2]
    q[1, 1] = q_accel_m2_s3 * dt**4 / 4.0
    q[1, 2] = q_accel_m2_s3 * dt**3 / 2.0
    q[2, 1] = q[1, 2]
    q[2, 2] = q_accel_m2_s3 * dt**2
    q[4, 4] = q_yaw_rate_rad2_s3 * dt**2
    p_next = f @ p5 @ f.T + q
    p_next = 0.5 * (p_next + p_next.T)
    return state_next, p_next


def lane_step(
    p: np.ndarray,
    lane_center_y_m: float | None,
    dt_s: float,
    q_m2_s3: float = 1.5,
    lane_rate: float = 0.5,
) -> np.ndarray:
    """Propagate 4D covariance under lane-keeping lateral attraction."""
    f = cv_transition_matrix(dt_s)
    if lane_center_y_m is not None:
        f[1, 1] = max(0.0, 1.0 - lane_rate * dt_s)
        f[3, 3] = max(0.0, 1.0 - lane_rate * dt_s)
    q = cv_process_noise(dt_s, q_m2_s3)
    return f @ p @ f.T + q
