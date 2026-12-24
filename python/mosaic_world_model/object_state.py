"""Constant-velocity state propagation and covariance uncertainty growth."""

from __future__ import annotations

import numpy as np

Cov4 = np.ndarray


def transition_matrix(dt_s: float) -> np.ndarray:
    return np.array(
        [[1.0, 0.0, dt_s, 0.0], [0.0, 1.0, 0.0, dt_s], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=float,
    )


def process_noise(dt_s: float, q_m2_s3: float) -> np.ndarray:
    dt = dt_s
    a = dt**4 / 4.0
    b = dt**3 / 2.0
    c = dt**2
    return q_m2_s3 * np.array(
        [[a, 0.0, b, 0.0], [0.0, a, 0.0, b], [b, 0.0, c, 0.0], [0.0, b, 0.0, c]],
        dtype=float,
    )


def propagate_cv(
    mean: tuple[float, float, float, float],
    covariance: tuple[tuple[float, float, float, float], ...],
    dt_s: float,
    q_m2_s3: float = 2.0,
) -> tuple[tuple[float, float, float, float], tuple[tuple[float, float, float, float], ...]]:
    """Propagate [x, y, vx, vy] under constant velocity with additive white acceleration noise."""
    x = np.array(mean, dtype=float)
    p = np.array(covariance, dtype=float)
    f = transition_matrix(dt_s)
    q = process_noise(dt_s, q_m2_s3)
    x_new = f @ x
    p_new = f @ p @ f.T + q
    p_new = 0.5 * (p_new + p_new.T)
    mean_out = (float(x_new[0]), float(x_new[1]), float(x_new[2]), float(x_new[3]))
    cov_out = tuple(tuple(float(v) for v in row) for row in p_new)
    return mean_out, cov_out  # type: ignore[return-value]


def covariance_from_tuples(
    covariance: tuple[tuple[float, float, float, float], ...]
) -> np.ndarray:
    return np.array(covariance, dtype=float)


def covariance_to_tuples(covariance: np.ndarray) -> tuple[tuple[float, float, float, float], ...]:
    sym = 0.5 * (covariance + covariance.T)
    return tuple(tuple(float(v) for v in row) for row in sym)  # type: ignore[return-value]


def mahalanobis_sq_4d(
    mean_a: tuple[float, float, float, float],
    cov_a: tuple[tuple[float, float, float, float], ...],
    mean_b: tuple[float, float, float, float],
    cov_b: tuple[tuple[float, float, float, float], ...],
) -> float:
    diff = np.array(mean_a, dtype=float) - np.array(mean_b, dtype=float)
    s = covariance_from_tuples(cov_a) + covariance_from_tuples(cov_b)
    try:
        return float(diff @ np.linalg.inv(s) @ diff)
    except np.linalg.LinAlgError:
        return float("inf")
