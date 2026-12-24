"""Constant-velocity Kalman filter with explicit covariance and NIS diagnostics."""

from __future__ import annotations

import numpy as np


def state_transition(dt_s: float) -> np.ndarray:
    F = np.eye(4, dtype=float)
    F[0, 2] = dt_s
    F[1, 3] = dt_s
    return F


def process_noise(dt_s: float, q_m2_s3: float = 1.0) -> np.ndarray:
    dt2, dt3, dt4 = dt_s**2, dt_s**3, dt_s**4
    Q = np.zeros((4, 4), dtype=float)
    Q[0, 0] = dt4 / 4
    Q[0, 2] = dt3 / 2
    Q[2, 0] = dt3 / 2
    Q[2, 2] = dt2
    Q[1, 1] = dt4 / 4
    Q[1, 3] = dt3 / 2
    Q[3, 1] = dt3 / 2
    Q[3, 3] = dt2
    return q_m2_s3 * Q


class ConstantVelocityKalmanFilter:
    def __init__(
        self,
        x: float,
        y: float,
        vx: float = 0.0,
        vy: float = 0.0,
        covariance: np.ndarray | None = None,
        q_m2_s3: float = 1.0,
    ) -> None:
        self.mean = np.array([x, y, vx, vy], dtype=float)
        self.cov = (
            np.eye(4, dtype=float) * 10.0
            if covariance is None
            else np.array(covariance, dtype=float)
        )
        self.q_m2_s3 = float(q_m2_s3)
        self.prior_mean: np.ndarray | None = None
        self.prior_cov: np.ndarray | None = None
        self.last_nis: float | None = None

    @property
    def H(self) -> np.ndarray:
        return np.array(
            [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]],
            dtype=float,
        )

    def predict(self, dt_s: float) -> None:
        F = state_transition(dt_s)
        self.prior_mean = F @ self.mean
        self.prior_cov = F @ self.cov @ F.T + process_noise(dt_s, self.q_m2_s3)
        self.prior_cov = 0.5 * (self.prior_cov + self.prior_cov.T)

    def update(
        self,
        z_xy: tuple[float, float],
        r_xy_m2: tuple[float, float, float],
    ) -> float:
        if self.prior_mean is None or self.prior_cov is None:
            raise RuntimeError("predict() must be called before update()")
        z = np.array(z_xy, dtype=float)
        cxx, cxy, cyy = r_xy_m2
        R = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
        H = self.H
        S = H @ self.prior_cov @ H.T + R
        innovation = z - H @ self.prior_mean
        try:
            K = self.prior_cov @ H.T @ np.linalg.inv(S)
        except np.linalg.LinAlgError as exc:
            raise ValueError("singular innovation covariance") from exc
        self.mean = self.prior_mean + K @ innovation
        IKH = np.eye(4) - K @ H
        self.cov = IKH @ self.prior_cov @ IKH.T + K @ R @ K.T
        self.cov = 0.5 * (self.cov + self.cov.T)
        self.last_nis = float(innovation.T @ np.linalg.inv(S) @ innovation)
        return self.last_nis

    def as_tuples(self) -> tuple[tuple[float, float, float, float], tuple[tuple[float, ...], ...]]:
        mean = tuple(float(v) for v in self.mean)
        cov = tuple(tuple(float(v) for v in row) for row in self.cov)
        return mean, cov
