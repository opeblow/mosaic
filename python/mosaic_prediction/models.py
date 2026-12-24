"""Interpretable multi-step behaviour prediction: CV, CTRV and lane-following."""

from __future__ import annotations

import math
from typing import Protocol

import numpy as np
from mosaic_common import (
    AutonomyConfig,
    Diagnostics,
    ObjectClass,
    PredictedTrajectory,
    PredictionModelType,
    PredictionSet,
    WorldObject,
    WorldObjectStatus,
    WorldState,
)
from mosaic_common.logging import Timer

from mosaic_prediction.uncertainty import ctrv_state_from_world, ctrv_step, cv_step, lane_step


class TrajectoryPredictor(Protocol):
    def predict(self, state: WorldState, config: AutonomyConfig) -> PredictionSet: ...


def _xy_cov(p: np.ndarray) -> tuple[float, float, float]:
    return float(p[0, 0]), float(p[0, 1]), float(p[1, 1])


def _initial_covariance(obj: WorldObject, q_stale_m2_s3: float) -> np.ndarray:
    p = np.array(obj.covariance, dtype=float)
    extra = q_stale_m2_s3 * max(0.0, obj.freshness_s)
    p[0, 0] += extra
    p[1, 1] += extra
    return p


def _default_q(model: PredictionModelType) -> float:
    if model == PredictionModelType.LANE_FOLLOWING:
        return 1.5
    return 1.0


def generate_trajectory(
    obj: WorldObject,
    model: PredictionModelType,
    horizon_s: float,
    dt_s: float,
    prediction_timestamp_s: float,
    hypothesis_id: str = "nominal",
    hypothesis_probability: float = 1.0,
    accel_m_s2: float = 0.0,
    yaw_rate_rad_s: float = 0.0,
    q_stale_m2_s3: float = 2.0,
    lane_centers_y_m: tuple[float, ...] = (),
) -> PredictedTrajectory:
    """Generate one deterministic trajectory hypothesis with covariance propagation."""
    steps = max(1, int(round(horizon_s / dt_s)))
    q = _default_q(model) + q_stale_m2_s3 * max(0.0, obj.freshness_s)
    positions: list[tuple[float, float]] = []
    velocities: list[tuple[float, float]] = []
    covariances: list[tuple[float, float, float]] = []

    if model == PredictionModelType.CTRV:
        state5, p5 = ctrv_state_from_world(
            obj.state_mean, obj.covariance, obj.heading_rad, yaw_rate_rad_s
        )
        p5[0, 0] += q_stale_m2_s3 * obj.freshness_s
        p5[1, 1] += q_stale_m2_s3 * obj.freshness_s
        for _ in range(steps):
            state5, p5 = ctrv_step(
                state5,
                p5,
                dt_s,
                accel_m_s2=accel_m_s2,
                q_accel_m2_s3=q,
                q_yaw_rate_rad2_s3=0.01 + 0.01 * obj.freshness_s,
            )
            v, yaw = float(state5[2]), float(state5[3])
            positions.append((float(state5[0]), float(state5[1])))
            velocities.append((v * math.cos(yaw), v * math.sin(yaw)))
            covariances.append(_xy_cov(p5[:2, :2]))
    else:
        p = _initial_covariance(obj, q_stale_m2_s3)
        mean = np.array(obj.state_mean, dtype=float)
        lane_center: float | None = None
        if model == PredictionModelType.LANE_FOLLOWING and lane_centers_y_m:
            lane_center = min(lane_centers_y_m, key=lambda y: abs(y - float(mean[1])))
        for _ in range(steps):
            if model == PredictionModelType.LANE_FOLLOWING:
                p = lane_step(p, lane_center, dt_s, q_m2_s3=q)
                speed = max(0.0, float(mean[2]))
                next_speed = max(0.0, speed + accel_m_s2 * dt_s)
                mean[0] += 0.5 * (speed + next_speed) * dt_s
                mean[2] = next_speed
                if lane_center is not None:
                    mean[1] += (lane_center - mean[1]) * 0.5 * dt_s
                    mean[3] *= max(0.0, 1.0 - 0.5 * dt_s)
                else:
                    mean[1] += mean[3] * dt_s
            else:
                p = cv_step(p, q, dt_s)
                speed = max(0.0, float(mean[2]))
                next_speed = max(0.0, speed + accel_m_s2 * dt_s)
                mean[0] += 0.5 * (speed + next_speed) * dt_s
                mean[1] += mean[3] * dt_s + 0.5 * yaw_rate_rad_s * speed * dt_s**2
                mean[2] = next_speed
                mean[3] += yaw_rate_rad_s * speed * dt_s
            positions.append((float(mean[0]), float(mean[1])))
            velocities.append((float(mean[2]), float(mean[3])))
            covariances.append(_xy_cov(p))

    return PredictedTrajectory(
        object_id=obj.stable_id,
        model=model,
        hypothesis_id=hypothesis_id,
        hypothesis_probability=hypothesis_probability,
        prediction_timestamp_s=prediction_timestamp_s,
        horizon_s=horizon_s,
        dt_s=dt_s,
        positions_xy_m=positions,
        velocities_xy_m=velocities,
        covariances_xy_m2=covariances,
    )


class PredictionEngine:
    """Multi-hypothesis predictor using interpretable kinematic models."""

    def __init__(self, lane_centers_y_m: tuple[float, ...] = ()) -> None:
        self.lane_centers_y_m = lane_centers_y_m

    def predict(self, state: WorldState, config: AutonomyConfig) -> PredictionSet:
        with Timer() as timer:
            model = PredictionModelType(config.prediction_model)
            diag = Diagnostics(module_name="prediction")
            predictions: list[PredictedTrajectory] = []
            for obj in sorted(state.objects, key=lambda o: o.stable_id):
                if obj.status == WorldObjectStatus.EXPIRED:
                    continue
                q_stale = 2.0 + 4.0 * max(0.0, obj.freshness_s)
                if not config.multi_hypothesis:
                    predictions.append(
                        generate_trajectory(
                            obj=obj,
                            model=model,
                            horizon_s=config.prediction_horizon_s,
                            dt_s=config.prediction_dt_s,
                            prediction_timestamp_s=state.timestamp_s,
                            q_stale_m2_s3=q_stale,
                            lane_centers_y_m=self.lane_centers_y_m,
                        )
                    )
                    continue
                if obj.class_label == ObjectClass.PEDESTRIAN:
                    specs = [
                        ("nominal", 0.8, 0.0, 0.0),
                        ("stop", 0.2, -1.2, 0.0),
                    ]
                else:
                    lateral = 0.12 if len(self.lane_centers_y_m) > 1 else 0.0
                    specs = [
                        ("nominal", 0.7, 0.0, 0.0),
                        ("brake", 0.2, -3.0, 0.0),
                        ("lateral_shift", 0.1, 0.0, lateral),
                    ]
                for hyp_id, prob, accel, yaw_rate in specs:
                    predictions.append(
                        generate_trajectory(
                            obj=obj,
                            model=model,
                            horizon_s=config.prediction_horizon_s,
                            dt_s=config.prediction_dt_s,
                            prediction_timestamp_s=state.timestamp_s,
                            hypothesis_id=hyp_id,
                            hypothesis_probability=prob,
                            accel_m_s2=accel,
                            yaw_rate_rad_s=yaw_rate,
                            q_stale_m2_s3=q_stale,
                            lane_centers_y_m=self.lane_centers_y_m,
                        )
                    )
            diag.latency_ms = timer.elapsed_ms
            diag.counts["objects"] = len({p.object_id for p in predictions})
            diag.counts["trajectories"] = len(predictions)
            diag.numeric_metrics["mean_horizon_s"] = config.prediction_horizon_s
            return PredictionSet(
                run_id=state.run_id,
                frame_id=state.frame_id,
                timestamp_s=state.timestamp_s,
                predictions=predictions,
                diagnostics=diag,
            )
