"""Multi-object tracker with CV-KF filtering, Hungarian association and lifecycle."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np
from mosaic_common import (
    Detection,
    DetectionSet,
    Diagnostics,
    HealthStatus,
    ObjectClass,
    Track,
    TrackSet,
)
from mosaic_common.logging import Timer

from mosaic_tracking.association import CHI2_2D_95, associate_measurements
from mosaic_tracking.kalman import ConstantVelocityKalmanFilter


@dataclass
class TrackerConfig:
    gate: float = 9.210340371976184
    q_m2_s3: float = 10.0
    confirm_hits: int = 3
    confirm_window: int = 4
    max_misses: int = 5
    initial_position_std_m: float = 2.0
    initial_velocity_std_m_s: float = 10.0
    min_confidence: float = 0.05
    confidence_decay: float = 0.7
    velocity_measurement_gain: float = 0.3


@dataclass
class _InternalTrack:
    track_id: str
    kf: ConstantVelocityKalmanFilter
    class_label: ObjectClass
    class_confidence: float
    age_frames: int = 1
    hits: int = 1
    misses: int = 0
    recent_hits: deque[bool] = field(default_factory=lambda: deque(maxlen=6))
    status: str = "tentative"
    confidence: float = 0.4
    last_update_s: float = 0.0

    def to_contract(self) -> Track:
        mean, cov = self.kf.as_tuples()
        return Track(
            track_id=self.track_id,
            state_mean=mean,
            covariance=cov,
            class_label=self.class_label,
            class_confidence=self.class_confidence,
            age_frames=self.age_frames,
            hits=self.hits,
            misses=self.misses,
            status=self.status,  # type: ignore[arg-type]
            confidence=self.confidence,
            last_update_s=self.last_update_s,
            source="track",
        )


class MultiObjectTracker:
    """Deterministic GNN/CV-KF multi-object tracker with stable identifiers."""

    def __init__(self, config: TrackerConfig | None = None, run_id: str = "unknown") -> None:
        self.config = config or TrackerConfig()
        self.run_id = run_id
        self._tracks: dict[str, _InternalTrack] = {}
        self._next_id = 1
        self._last_output: TrackSet | None = None

    @property
    def tracks(self) -> dict[str, _InternalTrack]:
        return self._tracks

    def _new_track(self, detection: Detection, timestamp_s: float) -> _InternalTrack:
        tid = f"T{self._next_id:04d}"
        self._next_id += 1
        x, y = detection.position_xy_m
        init_cov = np.diag(
            [
                self.config.initial_position_std_m ** 2,
                self.config.initial_position_std_m ** 2,
                self.config.initial_velocity_std_m_s ** 2,
                self.config.initial_velocity_std_m_s ** 2,
            ]
        )
        kf = ConstantVelocityKalmanFilter(x, y, covariance=init_cov, q_m2_s3=self.config.q_m2_s3)
        kf.predict(0.0)
        kf.update(detection.position_xy_m, detection.covariance_xy_m2)
        track = _InternalTrack(
            track_id=tid,
            kf=kf,
            class_label=detection.class_label,
            class_confidence=detection.class_confidence,
            hits=1,
            confidence=0.4,
            last_update_s=timestamp_s,
            status="tentative",
        )
        track.recent_hits.append(True)
        return track

    def update(self, detections: DetectionSet, dt_s: float) -> TrackSet:
        with Timer() as timer:
            self.run_id = detections.run_id
            diag = Diagnostics(module_name="tracker")
            for track in self._tracks.values():
                track.kf.predict(dt_s)

            filters = {tid: t.kf for tid, t in self._tracks.items()}
            result = associate_measurements(filters, detections.detections, self.config.gate)

            nis_values: list[float] = []
            for tid, det_idx, _cost in result.matches:
                track = self._tracks[tid]
                det = detections.detections[det_idx]
                nis = track.kf.update(det.position_xy_m, det.covariance_xy_m2)
                if nis is not None:
                    nis_values.append(nis)
                track.hits += 1
                track.misses = 0
                track.age_frames += 1
                track.recent_hits.append(True)
                track.confidence = min(1.0, track.confidence + 0.15)
                track.class_confidence = (
                    (1 - self.config.velocity_measurement_gain) * track.class_confidence
                    + self.config.velocity_measurement_gain * det.class_confidence
                )
                track.last_update_s = det.timestamp_s
                recent = sum(1 for h in track.recent_hits if h)
                if track.hits >= self.config.confirm_hits or recent >= self.config.confirm_window:
                    track.status = "confirmed"

            deleted = 0
            for tid in result.unmatched_track_ids:
                track = self._tracks[tid]
                track.misses += 1
                track.age_frames += 1
                track.recent_hits.append(False)
                track.confidence *= self.config.confidence_decay
                if track.hits >= self.config.confirm_hits and track.misses <= 1:
                    track.status = "coasted"
                if (
                    track.misses > self.config.max_misses
                    or track.confidence < self.config.min_confidence
                ):
                    track.status = "deleted"
                    del self._tracks[tid]
                    deleted += 1

            births = 0
            for det_idx in result.unmatched_detection_indices:
                new_track = self._new_track(detections.detections[det_idx], detections.timestamp_s)
                self._tracks[new_track.track_id] = new_track
                births += 1

            diag.latency_ms = timer.elapsed_ms
            diag.counts.update(
                {
                    "detections": len(detections.detections),
                    "matches": len(result.matches),
                    "births": births,
                    "deleted": deleted,
                    "active": len(self._tracks),
                    "confirmed": sum(1 for t in self._tracks.values() if t.status == "confirmed"),
                }
            )
            if nis_values:
                diag.numeric_metrics["mean_nis"] = float(np.mean(nis_values))
                diag.numeric_metrics["max_nis"] = float(np.max(nis_values))
                if diag.numeric_metrics["mean_nis"] > CHI2_2D_95:
                    diag.health = HealthStatus.DEGRADED
                    diag.warnings.append("elevated mean NIS")
            self._last_output = TrackSet(
                run_id=self.run_id,
                frame_id=detections.frame_id,
                timestamp_s=detections.timestamp_s,
                tracks=[
                    t.to_contract()
                    for t in sorted(self._tracks.values(), key=lambda x: x.track_id)
                ],
                diagnostics=diag,
            )
            return self._last_output

    def get_tracks(self) -> TrackSet | None:
        return self._last_output

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 1
        self._last_output = None
