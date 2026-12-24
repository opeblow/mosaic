"""Cost and hard-constraint evaluation for sampled trajectories."""

from __future__ import annotations

import math
from typing import Any

import numpy as np
from mosaic_common import (
    Decision,
    ObjectClass,
    PredictedTrajectory,
    PredictionSet,
    TrajectoryCandidate,
    WorldObject,
    WorldState,
)
from mosaic_common.geometry import obb_clearance, swept_obb_overlap


def _uncertainty_radius(cov_xy: tuple[float, float, float], k: float = 2.0) -> float:
    cxx, cxy, cyy = cov_xy
    cov = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
    eig = np.linalg.eigvalsh(cov)
    return k * math.sqrt(max(float(eig[-1]), 0.0))


def _pred_lookup(predictions: PredictionSet) -> dict[str, list[PredictedTrajectory]]:
    out: dict[str, list[PredictedTrajectory]] = {}
    for p in predictions.predictions:
        out.setdefault(p.object_id, []).append(p)
    return out


def _obstacle_pose(
    obj: WorldObject, hyp: PredictedTrajectory | None, t_s: float
) -> tuple[float, float, float, tuple[float, float, float]] | None:
    if hyp is not None:
        i = int(round(t_s / max(hyp.dt_s, 1e-6)))
        if i >= len(hyp.positions_xy_m):
            return None
        ox, oy = hyp.positions_xy_m[i]
        if i < len(hyp.velocities_xy_m):
            vx, vy = hyp.velocities_xy_m[i]
            heading = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.3 else obj.heading_rad
        else:
            heading = obj.heading_rad
        cov = (
            hyp.covariances_xy_m2[i]
            if i < len(hyp.covariances_xy_m2)
            else (0.0, 0.0, 0.0)
        )
        return ox, oy, heading, cov
    return (
        float(obj.state_mean[0]),
        float(obj.state_mean[1]),
        obj.heading_rad,
        (float(obj.covariance[0][0]), float(obj.covariance[0][1]), float(obj.covariance[1][1])),
    )


def evaluate_candidate(
    candidate: TrajectoryCandidate,
    world: WorldState,
    predictions: PredictionSet,
    decision: Decision,
    lane_centers_y_m: tuple[float, ...],
    ego_dims: tuple[float, float] = (4.5, 2.0),
    safety_margin_m: float = 1.0,
) -> dict[str, Any]:
    """Reject trajectories whose ego footprint overlaps or violates clearance.

    Predicted obstacle occupancy is inflated by the 2-sigma position uncertainty
    and a safety margin so a candidate cannot pass while the physical OBBs overlap.
    """
    hard_min_sep = 2.5
    if world.objects and any(o.class_label == ObjectClass.PEDESTRIAN for o in world.objects):
        hard_min_sep = 3.0
    preds_by_obj = _pred_lookup(predictions)
    min_sep = float("inf")
    min_clearance = float("inf")
    min_ttc = float("inf")
    collision_risk = 0.0
    valid = True
    reason = ""
    ego_l, ego_w = ego_dims
    prev_ego_pose: tuple[float, float, float] | None = None
    prev_obj_poses: dict[str, tuple[float, float, float]] = {}

    for i, state in enumerate(candidate.states):
        ex, ey, eyaw = float(state["x_m"]), float(state["y_m"]), float(state["yaw_rad"])
        t_s = i * float(state["dt_s"])
        for obj in world.objects:
            hyps = preds_by_obj.get(obj.stable_id)
            if hyps:
                clearance = float("inf")
                sep = float("inf")
                chosen_pose: tuple[float, float, float] | None = None
                for hyp in hyps:
                    pred = _obstacle_pose(obj, hyp, t_s)
                    if pred is None:
                        continue
                    ox, oy, ohead, cov = pred
                    u = _uncertainty_radius(cov, 2.0)
                    c = (
                        obb_clearance(
                            ex, ey, eyaw, ego_l, ego_w,
                            ox, oy, ohead, obj.length_m, obj.width_m,
                        )
                        - u
                    )
                    s = math.hypot(ex - ox, ey - oy) - u
                    if c < clearance:
                        clearance = c
                        chosen_pose = (ox, oy, ohead)
                    sep = min(sep, s)
                if not math.isfinite(clearance):
                    continue
            else:
                ox, oy, ohead, cov = _obstacle_pose(obj, None, t_s)
                assert ox is not None and oy is not None and ohead is not None
                u = 2.0 * math.sqrt(max(cov[0], cov[2], 0.0))
                clearance = obb_clearance(
                    ex, ey, eyaw, ego_l, ego_w,
                    ox, oy, ohead, obj.length_m, obj.width_m,
                ) - u
                sep = math.hypot(ex - ox, ey - oy) - u
                chosen_pose = (ox, oy, ohead)

            min_sep = min(min_sep, sep)
            min_clearance = min(min_clearance, clearance)
            if clearance <= safety_margin_m or sep < hard_min_sep:
                valid = False
                reason = f"hard_geometry_clearance:{obj.stable_id}:{clearance:.2f}m"

            if chosen_pose is not None and prev_ego_pose is not None:
                prev_obj = prev_obj_poses.get(obj.stable_id)
                if prev_obj is not None and swept_obb_overlap(
                    prev_ego_pose, (ex, ey, eyaw), ego_dims,
                    prev_obj, chosen_pose, (obj.length_m, obj.width_m),
                    samples=8,
                ):
                    valid = False
                    reason = reason or f"hard_swept_collision:{obj.stable_id}"
            if chosen_pose is not None:
                prev_obj_poses[obj.stable_id] = chosen_pose

            if sep < 8.0 or clearance < 8.0:
                collision_risk = max(
                    collision_risk,
                    1.0 - max(min(sep, clearance), 0.0) / 8.0,
                )
            if i > 0 and chosen_pose is not None:
                prev = candidate.states[i - 1]
                prev_sep = math.hypot(
                    float(prev["x_m"]) - chosen_pose[0],
                    float(prev["y_m"]) - chosen_pose[1],
                )
                cur_raw_sep = math.hypot(ex - chosen_pose[0], ey - chosen_pose[1])
                if prev_sep > cur_raw_sep and prev_sep > 1e-6:
                    ttc = (i + 1) * float(state["dt_s"]) * cur_raw_sep / max(
                        prev_sep - cur_raw_sep, 1e-6
                    )
                    min_ttc = min(min_ttc, ttc)
        prev_ego_pose = (ex, ey, eyaw)

    speeds = [float(s["speed_m_s"]) for s in candidate.states] or [0.0]
    progress = candidate.states[-1]["x_m"] - world.ego.pose.x_m if candidate.states else 0.0
    desired = decision.target_speed_m_s
    speed_error = abs(speeds[-1] - desired)
    accel_vals: list[float] = []
    for i in range(1, len(speeds)):
        accel_vals.append(
            (speeds[i] - speeds[i - 1]) / max(float(candidate.states[i]["dt_s"]), 1e-6)
        )
    jerk_vals: list[float] = []
    for i in range(1, len(accel_vals)):
        jerk_vals.append(
            (accel_vals[i] - accel_vals[i - 1])
            / max(float(candidate.states[i + 1]["dt_s"]), 1e-6)
        )
    max_accel = max((abs(a) for a in accel_vals), default=0.0)
    max_jerk = max((abs(j) for j in jerk_vals), default=0.0)
    if max_accel > 6.5:
        valid = False
        reason = reason or f"accel_limit:{max_accel:.2f}"
    lane_target = (
        min(lane_centers_y_m, key=lambda y: abs(y - world.ego.pose.y_m))
        if lane_centers_y_m
        else 0.0
    )
    lane_dev = abs(float(candidate.states[-1]["y_m"]) - lane_target) if candidate.states else 0.0

    if min_ttc < 0.8:
        valid = False
        reason = reason or f"hard_min_ttc:{min_ttc:.2f}s"

    cost_breakdown = {
        "collision_risk": 8.0 * collision_risk,
        "separation_penalty": max(0.0, 3.0 - min(min_sep, min_clearance)) * 2.0
        if math.isfinite(min_sep)
        else 0.0,
        "progress_penalty": max(0.0, 12.0 - progress) * 0.3,
        "speed_error": speed_error * 0.4,
        "comfort_accel": max_accel * 0.1,
        "comfort_jerk": max_jerk * 0.05,
        "lane_deviation": lane_dev * 0.2,
        "invalid": 1000.0 if not valid else 0.0,
    }
    return {
        "valid": valid,
        "rejection_reason": reason,
        "cost_total": sum(cost_breakdown.values()),
        "cost_breakdown": cost_breakdown,
        "min_separation_m": min(min_sep, min_clearance)
        if math.isfinite(min_sep) or math.isfinite(min_clearance)
        else 999.0,
        "min_ttc_s": min_ttc if math.isfinite(min_ttc) else 999.0,
    }
