"""Baseline perception: synthetic detection normalization (no trained CV model)."""

from mosaic_perception.base import (
    LearnedDetectionModel,
    PerceptionModule,
    SyntheticDetectionPerception,
    normalize_sensor_frame,
)
from mosaic_perception.pipeline import DetectionPipeline

__all__ = [
    "DetectionPipeline",
    "LearnedDetectionModel",
    "PerceptionModule",
    "SyntheticDetectionPerception",
    "normalize_sensor_frame",
]
