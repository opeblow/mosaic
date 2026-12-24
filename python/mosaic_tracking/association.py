"""Mahalanobis-gated global nearest-neighbour measurement association."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from mosaic_common import Detection
from scipy.optimize import linear_sum_assignment

from mosaic_tracking.kalman import ConstantVelocityKalmanFilter

CHI2_2D_95 = 5.991464547107982  # 2-DOF chi-square 95% gate


@dataclass(frozen=True)
class AssociationResult:
    matches: list[tuple[str, int, float]]
    unmatched_track_ids: list[str]
    unmatched_detection_indices: list[int]


def mahalanobis_distance_sq(
    innovation: np.ndarray, innovation_cov: np.ndarray
) -> float:
    try:
        return float(innovation.T @ np.linalg.inv(innovation_cov) @ innovation)
    except np.linalg.LinAlgError:
        return float("inf")


def association_cost(
    kf: ConstantVelocityKalmanFilter, detection: Detection
) -> float:
    if kf.prior_mean is None or kf.prior_cov is None:
        raise RuntimeError("Kalman filter must be predicted before association")
    H = kf.H
    cxx, cxy, cyy = detection.covariance_xy_m2
    R = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
    S = H @ kf.prior_cov @ H.T + R
    z = np.array(detection.position_xy_m, dtype=float)
    return mahalanobis_distance_sq(z - H @ kf.prior_mean, S)


def associate_measurements(
    filters: dict[str, ConstantVelocityKalmanFilter],
    detections: list[Detection],
    gate: float = CHI2_2D_95,
) -> AssociationResult:
    track_ids = sorted(filters)
    n_t, n_d = len(track_ids), len(detections)
    if n_t == 0 or n_d == 0:
        return AssociationResult(
            matches=[],
            unmatched_track_ids=track_ids,
            unmatched_detection_indices=list(range(n_d)),
        )
    big = gate * 1000.0 + 1e6
    cost = np.full((n_t, n_d), big, dtype=float)
    for i, tid in enumerate(track_ids):
        for j, det in enumerate(detections):
            d2 = association_cost(filters[tid], det)
            if d2 <= gate:
                cost[i, j] = d2
    rows, cols = linear_sum_assignment(cost)
    matches: list[tuple[str, int, float]] = []
    matched_t, matched_d = set(), set()
    for i, j in zip(rows, cols, strict=False):
        if cost[i, j] <= gate:
            matches.append((track_ids[i], int(j), float(cost[i, j])))
            matched_t.add(int(i))
            matched_d.add(int(j))
    return AssociationResult(
        matches=matches,
        unmatched_track_ids=[track_ids[i] for i in range(n_t) if i not in matched_t],
        unmatched_detection_indices=[j for j in range(n_d) if j not in matched_d],
    )
