"""Transparent risk assessment from world state, predictions and uncertainty."""

from __future__ import annotations

import math

import numpy as np
from mosaic_common import (
    Diagnostics,
    HealthStatus,
    ObjectClass,
    PredictedTrajectory,
    PredictionSet,
    RiskAssessment,
    RiskConfig,
    WorldObjectStatus,
    WorldState,
)
from mosaic_common.geometry import obb_clearance
from mosaic_common.logging import Timer


def _ego_future_positions(
    ego_x: float, ego_y: float, ego_yaw: float, speed_m_s: float, dt_s: float, steps: int
) -> list[tuple[float, float, float]]:
    positions: list[tuple[float, float, float]] = []
    x, y = ego_x, ego_y
    for _ in range(steps):
        x += speed_m_s * math.cos(ego_yaw) * dt_s
        y += speed_m_s * math.sin(ego_yaw) * dt_s
        positions.append((x, y, ego_yaw))
    return positions


def _ttc(distance_m: float, closing_speed_m_s: float) -> float:
    if closing_speed_m_s <= 1e-3:
        return float("inf")
    return distance_m / closing_speed_m_s


def _uncertainty_radius(cov_xy: tuple[float, float, float], k: float) -> float:
    cxx, cxy, cyy = cov_xy
    cov = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
    eig = np.linalg.eigvalsh(cov)
    max_var = max(float(eig[-1]), 0.0)
    return k * math.sqrt(max_var)


class RiskAssessor:
    def __init__(self, ego_dims: tuple[float, float] = (4.5, 2.0)) -> None:
        self.ego_dims = ego_dims

    def assess(
        self,
        world: WorldState,
        predictions: PredictionSet,
        config: RiskConfig,
        sensor_health: HealthStatus = HealthStatus.OK,
    ) -> RiskAssessment:
        with Timer() as timer:
            diag = Diagnostics(module_name="risk_assessment")
            ego = world.ego
            preds_by_obj: dict[str, list[PredictedTrajectory]] = {}
            for pred in predictions.predictions:
                preds_by_obj.setdefault(pred.object_id, []).append(pred)

            per_object: dict[str, dict[str, float]] = {}
            factors: list[str] = []
            min_ttc_s = float("inf")
            min_sep = float("inf")
            max_risk = 0.0
            near_misses = 0

            for obj in sorted(world.objects, key=lambda o: o.stable_id):
                if obj.status == WorldObjectStatus.EXPIRED:
                    continue
                dx = float(obj.state_mean[0]) - ego.pose.x_m
                dy = float(obj.state_mean[1]) - ego.pose.y_m
                dist = math.hypot(dx, dy)
                rel_vx = float(obj.state_mean[2]) - ego.speed_m_s * math.cos(ego.pose.yaw_rad)
                rel_vy = float(obj.state_mean[3]) - ego.speed_m_s * math.sin(ego.pose.yaw_rad)
                # closing speed positive when distance shrinking along line of sight
                closing = -(rel_vx * dx + rel_vy * dy) / max(dist, 1e-6)
                ttc = _ttc(dist, closing)
                uncertainty = _uncertainty_radius(
                    (
                        float(obj.covariance[0][0]),
                        float(obj.covariance[0][1]),
                        float(obj.covariance[1][1]),
                    ),
                    config.uncertainty_inflation_k,
                )
                effective_sep = max(0.0, dist - uncertainty)

                pred_min_sep = dist
                pred_min_ttc = ttc
                traj_intersection = False
                hyps = preds_by_obj.get(obj.stable_id, [])
                for hyp in hyps:
                    if not hyp.positions_xy_m:
                        continue
                    steps = len(hyp.positions_xy_m)
                    ego_path = _ego_future_positions(
                        ego.pose.x_m,
                        ego.pose.y_m,
                        ego.pose.yaw_rad,
                        ego.speed_m_s,
                        hyp.dt_s,
                        steps,
                    )
                    for i, (ex, ey, eyaw) in enumerate(ego_path):
                        ox, oy = hyp.positions_xy_m[i]
                        ohead = (
                            math.atan2(
                                hyp.velocities_xy_m[i][1], hyp.velocities_xy_m[i][0]
                            )
                            if i < len(hyp.velocities_xy_m)
                            and math.hypot(*hyp.velocities_xy_m[i]) > 0.3
                            else obj.heading_rad
                        )
                        clearance = obb_clearance(
                            ex, ey, eyaw, self.ego_dims[0], self.ego_dims[1],
                            ox, oy, ohead, obj.length_m, obj.width_m,
                        )
                        sep = math.hypot(ex - ox, ey - oy)
                        u = _uncertainty_radius(
                            hyp.covariances_xy_m2[i], config.uncertainty_inflation_k
                        )
                        sep_eff = max(0.0, min(clearance, sep) - u)
                        pred_min_sep = min(pred_min_sep, sep_eff)
                        if clearance <= config.hard_min_separation_m:
                            traj_intersection = True
                        # simple step-based TTC when converging
                        if i == 0:
                            prev_sep = dist
                        else:
                            pex, pey, _ = ego_path[i - 1]
                            pox, poy = hyp.positions_xy_m[i - 1]
                            prev_sep = math.hypot(pex - pox, pey - poy)
                        if prev_sep > sep and prev_sep > 1e-6:
                            step_ttc = (i + 1) * hyp.dt_s * sep / max(prev_sep - sep, 1e-6)
                            pred_min_ttc = min(pred_min_ttc, step_ttc)

                min_ttc_s = min(min_ttc_s, pred_min_ttc)
                min_sep = min(min_sep, pred_min_sep)
                if pred_min_sep < config.near_miss_separation_m:
                    near_misses += 1

                sep_risk = max(0.0, 1.0 - pred_min_sep / max(config.separation_threshold_m, 1e-6))
                ttc_risk = max(0.0, 1.0 - pred_min_ttc / max(config.ttc_threshold_s, 1e-6))
                stale_risk = min(1.0, obj.freshness_s / max(config.ttc_threshold_s, 1e-6))
                uncertainty_risk = min(1.0, uncertainty / 5.0)
                ped_risk = 0.0
                if (
                    obj.class_label == ObjectClass.PEDESTRIAN
                    and dist < config.pedestrian_proximity_m
                ):
                    ped_risk = 0.2 * (1.0 - dist / config.pedestrian_proximity_m)
                motion_risk = 0.0
                speed = math.hypot(float(obj.state_mean[2]), float(obj.state_mean[3]))
                if obj.class_label == ObjectClass.VEHICLE and speed > 8.0:
                    motion_risk = min(0.1, speed / 200.0)
                obj_risk = min(
                    1.0,
                    0.35 * sep_risk
                    + 0.35 * ttc_risk
                    + 0.1 * stale_risk
                    + 0.1 * uncertainty_risk
                    + ped_risk
                    + motion_risk
                    + (0.2 if traj_intersection else 0.0),
                )
                max_risk = max(max_risk, obj_risk)
                per_object[obj.stable_id] = {
                    "distance_m": dist,
                    "effective_distance_m": effective_sep,
                    "min_predicted_separation_m": pred_min_sep,
                    "ttc_s": pred_min_ttc if math.isfinite(pred_min_ttc) else 999.0,
                    "closing_speed_m_s": closing,
                    "uncertainty_radius_m": uncertainty,
                    "freshness_s": obj.freshness_s,
                    "risk": obj_risk,
                    "trajectory_intersection": 1.0 if traj_intersection else 0.0,
                }
                if traj_intersection:
                    factors.append(f"trajectory_intersection:{obj.stable_id}")
                if pred_min_ttc < config.ttc_threshold_s:
                    factors.append(f"low_ttc:{obj.stable_id}")
                if pred_min_sep < config.separation_threshold_m:
                    factors.append(f"low_separation:{obj.stable_id}")
                if (
                    obj.class_label == ObjectClass.PEDESTRIAN
                    and dist < config.pedestrian_proximity_m
                ):
                    factors.append(f"pedestrian_proximity:{obj.stable_id}")
                if obj.freshness_s > 0.2:
                    factors.append(f"stale_observation:{obj.stable_id}")

            if sensor_health == HealthStatus.DEGRADED:
                max_risk = min(1.0, max(max_risk, config.caution_risk + 0.05))
                factors.append("sensor_degraded")
            elif sensor_health == HealthStatus.FAILED:
                max_risk = 1.0
                factors.append("sensor_failed")

            diag.latency_ms = timer.elapsed_ms
            diag.counts["objects_assessed"] = len(per_object)
            diag.counts["near_misses"] = near_misses
            diag.numeric_metrics["max_risk"] = max_risk
            diag.numeric_metrics["min_ttc_s"] = min_ttc_s if math.isfinite(min_ttc_s) else 999.0
            diag.numeric_metrics["min_separation_m"] = min_sep if math.isfinite(min_sep) else 999.0
            if sensor_health != HealthStatus.OK:
                diag.health = HealthStatus.DEGRADED
            return RiskAssessment(
                run_id=world.run_id,
                frame_id=world.frame_id,
                timestamp_s=world.timestamp_s,
                min_ttc_s=min_ttc_s if math.isfinite(min_ttc_s) else 999.0,
                min_separation_m=min_sep if math.isfinite(min_sep) else 999.0,
                max_risk=max_risk,
                near_miss_count=near_misses,
                per_object=per_object,
                contributing_factors=sorted(set(factors)),
                sensor_health=sensor_health,
                diagnostics=diag,
            )
