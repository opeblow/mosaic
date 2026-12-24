"""Perception interfaces and sensor-frame detection normalization.

The synthetic baseline normalizes simulated sensor observations into Detection
contracts. It is NOT a trained camera computer-vision model.
"""

from __future__ import annotations

from typing import Protocol

from mosaic_common import (
    Detection,
    DetectionSet,
    DetectionSource,
    Diagnostics,
    HealthStatus,
    SensorFrame,
    SensorModality,
)
from mosaic_common.geometry import (
    local_to_world,
    polar_to_cartesian,
    rotate_covariance_2d,
)


class PerceptionModule(Protocol):
    def detect(self, frame: SensorFrame) -> DetectionSet: ...


class LearnedDetectionModel(Protocol):
    """Extensible PyTorch-backed perception interface (optional, not on baseline path)."""

    modality: SensorModality

    def load(self, checkpoint_path: str) -> None: ...

    def detect(self, frame: SensorFrame) -> DetectionSet: ...


def normalize_sensor_frame(frame: SensorFrame) -> DetectionSet:
    """Transform sensor-polar observations into world_enu detections with covariance."""
    diag = Diagnostics(
        module_name=f"perception_{frame.sensor_id}",
        health=HealthStatus.DEGRADED if frame.degraded else HealthStatus.OK,
    )
    if frame.degraded:
        diag.warnings.append(frame.degradation_reason or "sensor degraded")
    detections: list[Detection] = []
    for obs in frame.observations:
        x_local, y_local = polar_to_cartesian(obs.range_m, obs.bearing_rad)
        x_w, y_w = local_to_world(x_local, y_local, frame.mount_pose)
        cov_world = rotate_covariance_2d(obs.covariance_xy_m2, frame.mount_pose.yaw_rad)
        source = (
            DetectionSource.SIMULATED_DETECTION
            if frame.modality == SensorModality.CAMERA
            else DetectionSource.LIDAR_CLUSTERING
        )
        detections.append(
            Detection(
                detection_id=f"det_{obs.obs_id}",
                sensor_id=frame.sensor_id,
                modality=frame.modality,
                timestamp_s=obs.timestamp_s,
                position_xy_m=(x_w, y_w),
                covariance_xy_m2=cov_world,
                class_label=obs.class_label,
                class_confidence=obs.class_confidence,
                detection_confidence=obs.detection_confidence,
                radial_velocity_m_s=obs.radial_velocity_m_s,
                source=source,
                is_false_positive=obs.is_false_positive,
            )
        )
    diag.counts["detections"] = len(detections)
    diag.counts["false_positives"] = sum(1 for d in detections if d.is_false_positive)
    diag.numeric_metrics["timestamp_offset_s"] = frame.timestamp_s
    return DetectionSet(
        run_id=frame.run_id,
        frame_id=frame.frame_id,
        timestamp_s=frame.timestamp_s,
        detections=detections,
        diagnostics=diag,
    )


class SyntheticDetectionPerception:
    """Baseline perception: deterministic normalization of simulated sensor returns.

    Camera returns here are synthetic projected detections produced by the
    simulator's camera model, not outputs of a trained visual detector.
    """

    def detect(self, frame: SensorFrame) -> DetectionSet:
        return normalize_sensor_frame(frame)
