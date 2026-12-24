"""Baseline heterogeneous multi-sensor detection fusion (Day 1 minimal).

Associates detections from sensors with different covariances and timestamps
using a 2-DOF Mahalanobis gate, then applies independent covariance-weighted
fusion. Degraded or failed sensor frames are excluded by perception diagnostics.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from mosaic_common import (
    Detection,
    DetectionSet,
    DetectionSource,
    Diagnostics,
    ObjectClass,
    SensorModality,
)

CHI2_2D_95 = 5.991464547107982


@dataclass
class _Cluster:
    position: np.ndarray
    covariance: np.ndarray
    modality: SensorModality
    class_votes: dict[str, float] = field(default_factory=dict)
    detection_confidence: float = 0.0
    sensor_ids: set[str] = field(default_factory=set)
    is_false_positive: bool = False
    radial_velocity_m_s: float | None = None

    def add(self, det: Detection) -> None:
        p_new = np.array(det.position_xy_m, dtype=float)
        cxx, cxy, cyy = det.covariance_xy_m2
        r_new = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
        p_inv = np.linalg.inv(self.covariance)
        r_inv = np.linalg.inv(r_new)
        fused_cov = np.linalg.inv(p_inv + r_inv)
        fused_pos = fused_cov @ (p_inv @ self.position + r_inv @ p_new)
        self.position = fused_pos
        self.covariance = 0.5 * (fused_cov + fused_cov.T)
        key = det.class_label.value
        self.class_votes[key] = self.class_votes.get(key, 0.0) + det.class_confidence
        self.detection_confidence = max(self.detection_confidence, det.detection_confidence)
        self.sensor_ids.add(det.sensor_id)
        self.is_false_positive = self.is_false_positive or det.is_false_positive
        if det.radial_velocity_m_s is not None:
            self.radial_velocity_m_s = det.radial_velocity_m_s

    def to_detection(self, idx: int, frame_id: int, timestamp_s: float) -> Detection:
        best_class = max(self.class_votes, key=self.class_votes.get)
        total_votes = sum(self.class_votes.values()) or 1.0
        return Detection(
            detection_id=f"fused_{frame_id}_{idx}",
            sensor_id="fused",
            modality=self.modality,
            timestamp_s=timestamp_s,
            position_xy_m=(float(self.position[0]), float(self.position[1])),
            covariance_xy_m2=(
                float(self.covariance[0, 0]),
                float(self.covariance[0, 1]),
                float(self.covariance[1, 1]),
            ),
            class_label=ObjectClass(best_class),
            class_confidence=self.class_votes[best_class] / total_votes,
            detection_confidence=self.detection_confidence,
            radial_velocity_m_s=self.radial_velocity_m_s,
            source=DetectionSource.SIMULATED_DETECTION,
            is_false_positive=self.is_false_positive,
        )


class HeterogeneousFusionBaseline:
    """Gated nearest-cluster fusion with covariance weighting."""

    def __init__(self, gate: float = 9.210340371976184) -> None:
        self.gate = gate

    def fuse(self, detections: DetectionSet) -> DetectionSet:
        diag = Diagnostics(module_name="heterogeneous_fusion")
        clusters: list[_Cluster] = []
        ordered = sorted(
            detections.detections,
            key=lambda d: (-d.detection_confidence, d.timestamp_s, d.sensor_id, d.detection_id),
        )
        merged = 0
        for det in ordered:
            p = np.array(det.position_xy_m, dtype=float)
            cxx, cxy, cyy = det.covariance_xy_m2
            r = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
            best_idx, best_d2 = -1, float("inf")
            for idx, cl in enumerate(clusters):
                if det.sensor_id in cl.sensor_ids:
                    continue
                S = cl.covariance + r
                diff = p - cl.position
                try:
                    d2 = float(diff.T @ np.linalg.inv(S) @ diff)
                except np.linalg.LinAlgError:
                    continue
                if d2 <= self.gate and d2 < best_d2:
                    best_idx, best_d2 = idx, d2
            if best_idx >= 0:
                clusters[best_idx].add(det)
                merged += 1
            else:
                clusters.append(
                    _Cluster(
                        position=p,
                        covariance=r,
                        modality=det.modality,
                        class_votes={det.class_label.value: det.class_confidence},
                        detection_confidence=det.detection_confidence,
                        sensor_ids={det.sensor_id},
                        is_false_positive=det.is_false_positive,
                        radial_velocity_m_s=det.radial_velocity_m_s,
                    )
                )
        fused = [
            cl.to_detection(i, detections.frame_id, detections.timestamp_s)
            for i, cl in enumerate(clusters)
        ]
        diag.counts.update(
            {
                "detections_in": len(detections.detections),
                "fused": len(fused),
                "merged": merged,
            }
        )
        diag.numeric_metrics["mean_fused_cov_trace"] = (
            float(np.mean([c.covariance.trace() for c in clusters])) if clusters else 0.0
        )
        return DetectionSet(
            run_id=detections.run_id,
            frame_id=detections.frame_id,
            timestamp_s=detections.timestamp_s,
            detections=fused,
            diagnostics=diag,
        )
