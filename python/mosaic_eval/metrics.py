"""Ground-truth evaluation metrics for tracking and simulation runs.

Evaluation is one of the two modules allowed to access GroundTruthState.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from mosaic_common import GroundTruthState, TrackSet
from mosaic_common.geometry import obb_clearance
from scipy.optimize import linear_sum_assignment


@dataclass
class EvalAccumulator:
    match_radius_m: float = 4.0
    ego_dims: tuple[float, float] = (4.5, 2.0)
    sq_errors: list[float] = field(default_factory=list)
    abs_errors: list[float] = field(default_factory=list)
    id_switches: int = 0
    matched_gt_frames: int = 0
    total_gt_frames: int = 0
    false_tracks: int = 0
    missed_objects: int = 0
    total_track_frames: int = 0
    coasted_tracks: int = 0
    tick_times_ms: list[float] = field(default_factory=list)
    collision_count: int = 0
    collision_frames: int = 0
    collision_episodes: int = 0
    geometry_near_miss_frames: int = 0
    first_collision_time_s: float = float("inf")
    frame_collision_flags: list[bool] = field(default_factory=list)
    min_ego_gt_distance_m: float = float("inf")
    min_ego_gt_clearance_m: float = float("inf")
    previous_mapping: dict[str, str] = field(default_factory=dict)

    def update(self, gt: GroundTruthState, tracks: TrackSet, tick_time_ms: float) -> None:
        self.tick_times_ms.append(tick_time_ms)
        self.total_gt_frames += len(gt.objects)
        self.total_track_frames += len(tracks.tracks)
        observed_tracks = [t for t in tracks.tracks if t.misses == 0]
        self.coasted_tracks += len(tracks.tracks) - len(observed_tracks)
        frame_collision = any(
            event.type in ("collision_proxy", "collision_aabb") for event in gt.events
        )
        if frame_collision:
            self.collision_frames += 1
            if not math.isfinite(self.first_collision_time_s):
                self.first_collision_time_s = gt.timestamp_s
            if not self.frame_collision_flags or not self.frame_collision_flags[-1]:
                self.collision_episodes += 1
        for event in gt.events:
            if event.type in ("collision_proxy", "collision_aabb"):
                self.collision_count += 1
        self.frame_collision_flags.append(frame_collision)
        ego_l, ego_w = self.ego_dims
        for obj in gt.objects:
            d = math.hypot(obj.pose.x_m - gt.ego.pose.x_m, obj.pose.y_m - gt.ego.pose.y_m)
            self.min_ego_gt_distance_m = min(self.min_ego_gt_distance_m, d)
            clearance = obb_clearance(
                gt.ego.pose.x_m,
                gt.ego.pose.y_m,
                gt.ego.pose.yaw_rad,
                ego_l,
                ego_w,
                obj.pose.x_m,
                obj.pose.y_m,
                obj.pose.yaw_rad,
                obj.shape.length_m,
                obj.shape.width_m,
            )
            self.min_ego_gt_clearance_m = min(self.min_ego_gt_clearance_m, clearance)
            if 0.0 < clearance < 2.0 and not frame_collision:
                self.geometry_near_miss_frames += 1

        if not gt.objects or not observed_tracks:
            self.missed_objects += len(gt.objects)
            self.false_tracks += len(observed_tracks)
            self.previous_mapping.clear()
            return

        gt_ids = sorted(o.id for o in gt.objects)
        track_ids = sorted(t.track_id for t in observed_tracks)
        gt_by_id = {o.id: o for o in gt.objects}
        tr_by_id = {t.track_id: t for t in observed_tracks}
        cost = np.full((len(track_ids), len(gt_ids)), 1e6, dtype=float)
        for i, tid in enumerate(track_ids):
            tx, ty = tr_by_id[tid].state_mean[:2]
            for j, gid in enumerate(gt_ids):
                gx, gy = gt_by_id[gid].pose.x_m, gt_by_id[gid].pose.y_m
                d = math.hypot(tx - gx, ty - gy)
                if d <= self.match_radius_m:
                    cost[i, j] = d
        rows, cols = linear_sum_assignment(cost)
        matched_t: set[str] = set()
        matched_g: set[str] = set()
        current_mapping: dict[str, str] = {}
        for i, j in zip(rows, cols, strict=False):
            if cost[i, j] > self.match_radius_m:
                continue
            tid, gid = track_ids[i], gt_ids[j]
            matched_t.add(tid)
            matched_g.add(gid)
            current_mapping[tid] = gid
            self.matched_gt_frames += 1
            self.sq_errors.append(float(cost[i, j] ** 2))
            self.abs_errors.append(float(cost[i, j]))
            prev = self.previous_mapping.get(tid)
            if prev is not None and prev != gid:
                self.id_switches += 1
        self.false_tracks += len(track_ids) - len(matched_t)
        self.missed_objects += len(gt_ids) - len(matched_g)
        self.previous_mapping = current_mapping

    def summary(self) -> dict[str, float]:
        n = len(self.sq_errors)
        min_dist = self.min_ego_gt_distance_m if math.isfinite(self.min_ego_gt_distance_m) else -1.0
        min_clear = (
            self.min_ego_gt_clearance_m if math.isfinite(self.min_ego_gt_clearance_m) else -1.0
        )
        return {
            "pos_rmse_m": math.sqrt(sum(self.sq_errors) / n) if n else -1.0,
            "pos_mean_error_m": sum(self.abs_errors) / n if n else -1.0,
            "matched_pairs": float(n),
            "id_switches": float(self.id_switches),
            "false_tracks": float(self.false_tracks),
            "missed_objects": float(self.missed_objects),
            "coasted_tracks": float(self.coasted_tracks),
            "track_completeness": (
                self.matched_gt_frames / self.total_gt_frames if self.total_gt_frames else 0.0
            ),
            "collision_count": float(self.collision_count),
            "collision_frames": float(self.collision_frames),
            "collision_episodes": float(self.collision_episodes),
            "first_collision_time_s": (
                self.first_collision_time_s if math.isfinite(self.first_collision_time_s) else -1.0
            ),
            "geometry_near_miss_frames": float(self.geometry_near_miss_frames),
            "min_ego_gt_distance_m": min_dist,
            "min_ego_gt_clearance_m": min_clear,
        }

    def runtime_summary(self) -> dict[str, float]:
        tick_arr = (
            np.array(self.tick_times_ms, dtype=float) if self.tick_times_ms else np.array([0.0])
        )
        return {
            "mean_tick_ms": float(np.mean(tick_arr)),
            "p95_tick_ms": float(np.percentile(tick_arr, 95)),
            "max_tick_ms": float(np.max(tick_arr)),
        }
