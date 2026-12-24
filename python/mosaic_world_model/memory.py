"""Temporal scene memory with covariance growth, confidence decay and reacquisition."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

from mosaic_common import MemoryConfig, Track, WorldObject, WorldObjectStatus

from mosaic_world_model.object_state import mahalanobis_sq_4d, propagate_cv


@dataclass
class TemporalMemory:
    config: MemoryConfig
    records: dict[str, WorldObject] = field(default_factory=dict)
    missed_frames: dict[str, int] = field(default_factory=dict)

    def insert(self, obj: WorldObject) -> None:
        self.records[obj.stable_id] = obj.model_copy(deep=True)
        self.missed_frames[obj.stable_id] = 0

    def remove(self, stable_id: str) -> None:
        self.records.pop(stable_id, None)
        self.missed_frames.pop(stable_id, None)

    def associate_reacquisition(
        self,
        track: Track,
        gate: float | None = None,
    ) -> WorldObject | None:
        """Match a newly appearing track against a remembered object's predicted state."""
        threshold = self.config.reacquisition_gate if gate is None else gate
        best_id: str | None = None
        best_cost = float("inf")
        for stable_id, obj in sorted(self.records.items()):
            if obj.class_label != track.class_label:
                continue
            d2 = mahalanobis_sq_4d(
                track.state_mean, track.covariance, obj.state_mean, obj.covariance
            )
            if d2 <= threshold and d2 < best_cost:
                best_id, best_cost = stable_id, d2
        return self.records[best_id].model_copy(deep=True) if best_id is not None else None

    def propagate_missing(
        self,
        now_s: float,
        dt_s: float,
        occlusion_fn: Callable[[WorldObject], float],
        observed_ids: set[str] | None = None,
    ) -> tuple[list[WorldObject], list[dict[str, object]]]:
        """Advance all remembered objects that were not observed this tick."""
        retained: list[WorldObject] = []
        transitions: list[dict[str, object]] = []
        observed = observed_ids or set()
        for stable_id in sorted(self.records):
            if stable_id in observed:
                continue
            obj = self.records[stable_id].model_copy(deep=True)
            previous = obj.status
            missed = self.missed_frames.get(stable_id, 0) + 1
            self.missed_frames[stable_id] = missed

            occlusion_prob = occlusion_fn(obj)
            status = WorldObjectStatus.OCCLUDED if occlusion_prob >= 0.5 else WorldObjectStatus.LOST
            decay_multiplier = 1.0 if status == WorldObjectStatus.OCCLUDED else 2.0
            q = self.config.process_noise_m2_s3 * decay_multiplier
            mean, cov = propagate_cv(obj.state_mean, obj.covariance, dt_s, q_m2_s3=q)
            confidence = obj.confidence * math.exp(
                -self.config.confidence_decay_per_s * decay_multiplier * dt_s
            )
            vx, vy = mean[2], mean[3]
            heading = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.3 else obj.heading_rad
            obj.state_mean = mean
            obj.covariance = cov
            obj.accel_xy_m_s2 = (0.0, 0.0)
            obj.heading_rad = heading
            obj.freshness_s = max(0.0, now_s - obj.last_observation_s)
            obj.last_update_s = now_s
            obj.status = status
            obj.confidence = confidence
            obj.information_source = "memory"
            obj.occlusion_probability = occlusion_prob

            expired = (
                obj.freshness_s > self.config.max_occlusion_s
                or missed > self.config.max_coast_frames
                or confidence < self.config.min_confidence
            )
            if expired:
                obj.status = WorldObjectStatus.EXPIRED
                transitions.append(
                    {
                        "stable_id": stable_id,
                        "from": previous.value,
                        "to": WorldObjectStatus.EXPIRED.value,
                        "reason": "lifecycle_expiry",
                        "freshness_s": obj.freshness_s,
                        "confidence": obj.confidence,
                    }
                )
                self.remove(stable_id)
                continue

            if previous != status:
                transitions.append(
                    {
                        "stable_id": stable_id,
                        "from": previous.value,
                        "to": status.value,
                        "reason": (
                            "geometric_occlusion"
                            if status == WorldObjectStatus.OCCLUDED
                            else "observation_loss"
                        ),
                        "occlusion_probability": occlusion_prob,
                    }
                )
            self.records[stable_id] = obj
            retained.append(obj)
        return retained, transitions
