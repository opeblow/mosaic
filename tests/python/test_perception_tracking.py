"""Unit tests for perception normalization, CV-KF, association and track lifecycle."""

from __future__ import annotations

import math

import numpy as np
import pytest
from mosaic_common import (
    Detection,
    DetectionSet,
    DetectionSource,
    ObjectClass,
    RawObservation,
    SensorFrame,
    SensorModality,
    SensorMountPose,
    SensorNoiseModel,
)
from mosaic_perception import SyntheticDetectionPerception, normalize_sensor_frame
from mosaic_tracking import (
    AssociationResult,
    ConstantVelocityKalmanFilter,
    MultiObjectTracker,
    TrackerConfig,
    associate_measurements,
)


def _frame(mount_yaw: float = 0.0, range_m: float = 10.0, bearing: float = 0.0) -> SensorFrame:
    return SensorFrame(
        run_id="r",
        frame_id=0,
        sensor_id="lidar",
        modality=SensorModality.LIDAR,
        timestamp_s=0.0,
        coordinate_frame="sensor_lidar",
        mount_pose=SensorMountPose(x_m=0.0, y_m=0.0, yaw_rad=mount_yaw),
        noise=SensorNoiseModel(),
        observations=[
            RawObservation(
                obs_id="o0",
                timestamp_s=0.0,
                range_m=range_m,
                bearing_rad=bearing,
                covariance_xy_m2=(0.01, 0.0, 0.04),
            )
        ],
    )


def test_normalize_sensor_frame_rotation_and_covariance():
    ds = normalize_sensor_frame(_frame(mount_yaw=math.pi / 2, range_m=10.0, bearing=0.0))
    assert len(ds.detections) == 1
    d = ds.detections[0]
    assert d.position_xy_m[0] == pytest.approx(0.0, abs=1e-9)
    assert d.position_xy_m[1] == pytest.approx(10.0, abs=1e-9)
    assert d.covariance_xy_m2[0] == pytest.approx(0.04)
    assert d.covariance_xy_m2[2] == pytest.approx(0.01)
    assert d.source == DetectionSource.LIDAR_CLUSTERING
    assert SyntheticDetectionPerception().detect(_frame()).detections[0].sensor_id == "lidar"


def test_kalman_filter_converges_to_constant_velocity():
    kf = ConstantVelocityKalmanFilter(0.0, 0.0, covariance=np.diag([100.0, 100.0, 100.0, 100.0]))
    for k in range(1, 41):
        kf.predict(0.1)
        nis = kf.update((1.2 * k, 0.0), (0.01, 0.0, 0.01))
        assert nis >= 0
    assert kf.mean[0] == pytest.approx(48.0, abs=0.2)
    assert kf.mean[2] == pytest.approx(12.0, abs=0.3)
    assert kf.cov[0, 0] < 0.1


def test_kalman_filter_predict_requires_covariance():
    kf = ConstantVelocityKalmanFilter(0.0, 0.0)
    with pytest.raises(RuntimeError):
        kf.update((0.0, 0.0), (0.1, 0.0, 0.1))


def _det(det_id: str, x: float, y: float = 0.0, cov: float = 0.01) -> Detection:
    return Detection(
        detection_id=det_id,
        sensor_id="s",
        modality=SensorModality.LIDAR,
        timestamp_s=0.0,
        position_xy_m=(x, y),
        covariance_xy_m2=(cov, 0.0, cov),
        class_label=ObjectClass.VEHICLE,
        class_confidence=0.9,
        detection_confidence=0.9,
    )


def test_association_gate_and_hungarian_assignment():
    f1 = ConstantVelocityKalmanFilter(10.0, 0.0, covariance=np.eye(4) * 0.5)
    f2 = ConstantVelocityKalmanFilter(50.0, 0.0, covariance=np.eye(4) * 0.5)
    f1.predict(0.1)
    f2.predict(0.1)
    dets = [_det("d0", 51.0), _det("d1", 10.2), _det("d2", 25.0)]
    result = associate_measurements({"T1": f1, "T2": f2}, dets)
    assert isinstance(result, AssociationResult)
    assert sorted((tid, idx) for tid, idx, _ in result.matches) == [("T1", 1), ("T2", 0)]
    assert result.unmatched_detection_indices == [2]


def test_track_lifecycle_and_stable_ids():
    tracker = MultiObjectTracker(TrackerConfig(confirm_hits=2, max_misses=1), run_id="r")
    ts = DetectionSet(run_id="r", frame_id=0, timestamp_s=0.0)
    ts.detections = [_det("d0", 10.0)]
    t1 = tracker.update(ts, 0.0)
    assert len(t1.tracks) == 1 and t1.tracks[0].status == "tentative"
    stable_id = t1.tracks[0].track_id

    ts2 = DetectionSet(run_id="r", frame_id=1, timestamp_s=0.1)
    ts2.detections = [_det("d1", 11.2)]
    t2 = tracker.update(ts2, 0.1)
    assert t2.tracks[0].track_id == stable_id
    assert t2.tracks[0].status == "confirmed"

    empty = DetectionSet(run_id="r", frame_id=2, timestamp_s=0.2)
    t3 = tracker.update(empty, 0.1)
    assert t3.tracks[0].status == "coasted"
    t4 = tracker.update(empty, 0.1)
    assert len(t4.tracks) == 0
    assert t4.diagnostics is not None
    assert t4.diagnostics.counts["deleted"] == 1
