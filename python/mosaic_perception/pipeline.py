"""Baseline multi-sensor perception pipeline (normalization + diagnostics)."""

from __future__ import annotations

from mosaic_common import DetectionSet, Diagnostics, HealthStatus, SensorFrame

from mosaic_perception.base import PerceptionModule, SyntheticDetectionPerception


class DetectionPipeline:
    """Applies a perception module to each sensor frame and merges detections."""

    def __init__(self, module: PerceptionModule | None = None) -> None:
        self.module = module or SyntheticDetectionPerception()

    def process(self, frames: list[SensorFrame]) -> DetectionSet:
        diag = Diagnostics(module_name="detection_pipeline")
        if not frames:
            diag.health = HealthStatus.FAILED
            diag.warnings.append("no sensor frames received")
            ref_time = 0.0
            run_id = "unknown"
            frame_id = 0
        else:
            ref_time = max(f.timestamp_s for f in frames)
            run_id = frames[0].run_id
            frame_id = frames[0].frame_id
        detections = []
        for frame in sorted(frames, key=lambda f: f.sensor_id):
            result = self.module.detect(frame)
            detections.extend(result.detections)
            if result.diagnostics is not None:
                if result.diagnostics.health != HealthStatus.OK:
                    diag.health = HealthStatus.DEGRADED
                diag.warnings.extend(result.diagnostics.warnings)
        diag.counts["detections"] = len(detections)
        diag.counts["sensors"] = len(frames)
        return DetectionSet(
            run_id=run_id,
            frame_id=frame_id,
            timestamp_s=ref_time,
            detections=detections,
            diagnostics=diag,
        )
