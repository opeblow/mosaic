"""Persistent world model integrating tracked observations and temporal memory."""

from __future__ import annotations

import math
from collections.abc import Callable

from mosaic_common import (
    Diagnostics,
    EgoOdometry,
    HealthStatus,
    ObjectClass,
    SensorFrame,
    Track,
    TrackSet,
    WorldObject,
    WorldObjectStatus,
    WorldState,
)
from mosaic_common.config import MemoryConfig
from mosaic_common.logging import Timer
from mosaic_sim.environment import StaticObstacle

from mosaic_world_model.memory import TemporalMemory
from mosaic_world_model.occlusion import is_geometrically_occluded


def default_dimensions(class_label: ObjectClass) -> tuple[float, float]:
    if class_label == ObjectClass.PEDESTRIAN:
        return (0.6, 0.6)
    if class_label == ObjectClass.EGO:
        return (4.5, 2.0)
    return (4.5, 2.0)


class WorldModel:
    """Maintains stable world objects distinct from raw sensor observations.

    Memory-disabled mode emits only currently observed tracks; memory-enabled
    mode retains occluded/lost objects with explicit uncertainty growth.
    """

    def __init__(
        self,
        run_id: str,
        config: MemoryConfig | None = None,
        memory_enabled: bool = False,
        static_obstacles: list[StaticObstacle] | None = None,
    ) -> None:
        self.run_id = run_id
        self.config = config or MemoryConfig()
        self.memory_enabled = memory_enabled
        self.static_obstacles = static_obstacles or []
        self.memory = TemporalMemory(self.config)
        self._stable_by_track: dict[str, str] = {}
        self._next_id = 1
        self._last_velocities: dict[str, tuple[float, float]] = {}

    def _new_stable_id(self) -> str:
        sid = f"W{self._next_id:04d}"
        self._next_id += 1
        return sid

    def _sensor_origins(self, sensor_frames: list[SensorFrame]) -> list[tuple[float, float]]:
        return [(f.mount_pose.x_m, f.mount_pose.y_m) for f in sensor_frames]

    def _occlusion_fn(
        self,
        sensor_origins: list[tuple[float, float]],
        occluders: list[WorldObject],
    ) -> Callable[[WorldObject], float]:
        return lambda obj: is_geometrically_occluded(
            (float(obj.state_mean[0]), float(obj.state_mean[1])),
            obj.stable_id,
            sensor_origins,
            self.static_obstacles,
            occluders,
        )

    def _observed_object(
        self, track: Track, now_s: float, dt_s: float, stable_id: str
    ) -> WorldObject:
        x, y, vx, vy = track.state_mean
        length_m, width_m = default_dimensions(track.class_label)
        prev_v = self._last_velocities.get(stable_id)
        denom = max(dt_s, 1e-3)
        accel = (
            ((vx - prev_v[0]) / denom, (vy - prev_v[1]) / denom)
            if prev_v is not None
            else (0.0, 0.0)
        )
        self._last_velocities[stable_id] = (vx, vy)
        self._last_velocities[track.track_id] = (vx, vy)
        heading = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.3 else 0.0
        return WorldObject(
            stable_id=stable_id,
            source_track_id=track.track_id,
            class_label=track.class_label,
            class_confidence=track.class_confidence,
            state_mean=track.state_mean,
            covariance=track.covariance,
            accel_xy_m_s2=accel,
            heading_rad=heading,
            length_m=length_m,
            width_m=width_m,
            last_observation_s=track.last_update_s,
            last_update_s=now_s,
            freshness_s=max(0.0, now_s - track.last_update_s),
            status=WorldObjectStatus.OBSERVED,
            confidence=track.confidence,
            information_source="observation",
            occlusion_probability=track.occlusion_probability,
        )

    def update(
        self,
        tracks: TrackSet,
        sensor_frames: list[SensorFrame],
        ego: EgoOdometry,
        dt_s: float,
    ) -> WorldState:
        with Timer() as timer:
            self.run_id = tracks.run_id
            now_s = tracks.timestamp_s
            origins = self._sensor_origins(sensor_frames)
            diag = Diagnostics(module_name="world_model")
            transitions: list[dict[str, object]] = []

            observed: list[WorldObject] = []
            for track in sorted(tracks.tracks, key=lambda t: t.track_id):
                if track.status in ("tentative", "coasted", "deleted"):
                    continue
                if track.last_update_s < now_s - 1e-6:
                    continue
                stable_id = self._stable_by_track.get(track.track_id)
                reacquired = False
                if stable_id is None and self.memory_enabled:
                    remembered = self.memory.associate_reacquisition(track)
                    if remembered is not None:
                        stable_id = remembered.stable_id
                        transitions.append(
                            {
                                "stable_id": stable_id,
                                "from": remembered.status.value,
                                "to": WorldObjectStatus.OBSERVED.value,
                                "reason": "reacquired_after_occlusion",
                                "new_source_track_id": track.track_id,
                            }
                        )
                        reacquired = True
                if stable_id is None:
                    stable_id = self._new_stable_id()
                self._stable_by_track[track.track_id] = stable_id
                obj = self._observed_object(track, now_s, dt_s, stable_id)
                observed.append(obj)
                if self.memory_enabled:
                    if stable_id in self.memory.records:
                        self.memory.missed_frames[stable_id] = 0
                    self.memory.insert(obj)
                    if reacquired:
                        diag.counts["reacquisitions"] = diag.counts.get("reacquisitions", 0) + 1

            remembered: list[WorldObject] = []
            if self.memory_enabled:
                active_track_ids = {o.source_track_id for o in observed}
                stale_track_ids = [
                    tid for tid in self._stable_by_track if tid not in active_track_ids
                ]
                for tid in stale_track_ids:
                    self._stable_by_track.pop(tid)
                    diag.counts["lost_tracks"] = diag.counts.get("lost_tracks", 0) + 1
                occluders = observed + sorted(
                    self.memory.records.values(), key=lambda o: o.stable_id
                )
                remembered, mem_transitions = self.memory.propagate_missing(
                    now_s,
                    dt_s,
                    self._occlusion_fn(origins, occluders),
                    observed_ids={o.stable_id for o in observed},
                )
                transitions.extend(mem_transitions)
            else:
                self.memory.records.clear()
                self.memory.missed_frames.clear()
                active_ids = {o.source_track_id for o in observed}
                self._stable_by_track = {
                    tid: sid for tid, sid in self._stable_by_track.items() if tid in active_ids
                }

            objects = sorted(observed + remembered, key=lambda o: o.stable_id)
            diag.latency_ms = timer.elapsed_ms
            diag.counts.update(
                {
                    "observed": len(observed),
                    "remembered": len(remembered),
                    "occluded": sum(1 for o in objects if o.status == WorldObjectStatus.OCCLUDED),
                    "lost": sum(1 for o in objects if o.status == WorldObjectStatus.LOST),
                    "active": len(objects),
                }
            )
            max_freshness = max((o.freshness_s for o in objects), default=0.0)
            diag.numeric_metrics["max_freshness_s"] = max_freshness
            diag.numeric_metrics["mean_confidence"] = (
                sum(o.confidence for o in objects) / len(objects) if objects else 0.0
            )
            if max_freshness > self.config.max_occlusion_s:
                diag.health = HealthStatus.DEGRADED
                diag.warnings.append("world model contains stale objects")
            return WorldState(
                run_id=self.run_id,
                frame_id=tracks.frame_id,
                timestamp_s=now_s,
                ego=ego,
                objects=objects,
                transitions=transitions,
                diagnostics=diag,
            )
