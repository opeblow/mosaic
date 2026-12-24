"""Unit tests for camera/LiDAR observation models."""

from __future__ import annotations

import pytest
from mosaic_common import (
    GroundTruthObject,
    GroundTruthState,
    ObjectClass,
    ObjectShape,
    Pose2D,
    SeededRNG,
    VehicleState,
    Velocity2D,
)
from mosaic_common.config import SensorConfig, SensorNoiseConfig
from mosaic_sim import CameraSensorModel, LidarSensorModel, SensorSuite, StaticObstacle


def _gt(
    x_obj: float = 30.0,
    y_obj: float = 0.0,
    ego_x: float = 0.0,
    frame_id: int = 0,
    timestamp_s: float = 0.0,
) -> GroundTruthState:
    return GroundTruthState(
        run_id="r",
        frame_id=frame_id,
        timestamp_s=timestamp_s,
        ego=VehicleState(pose=Pose2D(x_m=ego_x, y_m=0.0), speed_m_s=10.0),
        objects=[
            GroundTruthObject(
                id="target_1",
                object_class=ObjectClass.VEHICLE,
                pose=Pose2D(x_m=x_obj, y_m=y_obj),
                velocity=Velocity2D(vx_m_s=12.0, vy_m_s=0.0),
                speed_m_s=12.0,
                shape=ObjectShape(),
            )
        ],
    )


def _cfg(**kwargs) -> SensorConfig:
    base = {
        "id": "lidar",
        "type": "lidar",
        "fov_deg": 360.0,
        "range_m": 60.0,
        "rate_hz": 10.0,
        "noise": SensorNoiseConfig(range_std_m=0.05, bearing_std_rad=0.005, miss_probability=0.0),
    }
    base.update(kwargs)
    return SensorConfig.model_validate(base)


def test_lidar_range_and_bearing_noise_statistics():
    model = LidarSensorModel(
        _cfg(noise=SensorNoiseConfig(range_std_m=0.3, bearing_std_rad=0.02, miss_probability=0.0))
    )
    rng = SeededRNG(7)
    ranges = []
    for k in range(200):
        frame = model.observe(_gt(frame_id=k, timestamp_s=k * 0.1), rng)
        assert len(frame.observations) == 1
        obs = frame.observations[0]
        ranges.append(obs.range_m)
        assert obs.covariance_xy_m2[0] > 0
    mean = sum(ranges) / len(ranges)
    assert abs(mean - 30.0) < 0.2


def test_camera_fov_and_range_limits():
    cam = CameraSensorModel(_cfg(id="cam", type="camera", fov_deg=90.0, range_m=50.0))
    rng = SeededRNG(1)
    assert len(cam.observe(_gt(x_obj=30.0, y_obj=0.0), rng).observations) == 1
    assert len(cam.observe(_gt(x_obj=30.0, y_obj=40.0), rng).observations) == 0
    assert len(cam.observe(_gt(x_obj=70.0, y_obj=0.0), rng).observations) == 0


def test_occlusion_by_static_obstacle():
    obstacle = StaticObstacle("wall", 15.0, 0.0, 2.0, 6.0)
    lidar = LidarSensorModel(_cfg(), [obstacle])
    frame = lidar.observe(_gt(), SeededRNG(3))
    assert len(frame.observations) == 0
    assert frame.diagnostics is not None
    assert frame.diagnostics.counts["occluded"] == 1
    visible = LidarSensorModel(_cfg(), []).observe(_gt(), SeededRNG(3))
    assert len(visible.observations) == 1


def test_missed_detections_and_false_positives():
    lidar = LidarSensorModel(
        _cfg(noise=SensorNoiseConfig(miss_probability=1.0, false_positive_rate=2.0))
    )
    frame = lidar.observe(_gt(), SeededRNG(11))
    assert all(o.is_false_positive for o in frame.observations)
    assert frame.diagnostics is not None
    assert frame.diagnostics.counts["missed"] == 1
    assert frame.diagnostics.counts["total"] == len(frame.observations)


def test_degradation_changes_noise_and_health():
    cfg = _cfg(
        noise=SensorNoiseConfig(
            range_std_m=0.05,
            miss_probability=0.0,
            degrade_after_s=1.0,
            degrade_miss_probability=1.0,
            degrade_range_std_m=2.0,
        )
    )
    lidar = LidarSensorModel(cfg)
    normal = lidar.observe(_gt(timestamp_s=0.5), SeededRNG(5))
    degraded = lidar.observe(_gt(timestamp_s=1.5), SeededRNG(5))
    assert not normal.degraded
    assert degraded.degraded
    assert degraded.noise.range_std_m == pytest.approx(2.0)
    assert degraded.diagnostics is not None
    assert degraded.diagnostics.health.value == "DEGRADED"
    assert len(degraded.observations) == 0


def test_independent_sensor_timestamps_and_mount_world_pose():
    cfg_cam = _cfg(
        id="cam",
        type="camera",
        fov_deg=90.0,
        time_offset_s=0.02,
        mount={"x_m": 1.5, "y_m": 0.0, "yaw_rad": 0.0},
    )
    cfg_lid = _cfg(id="lidar", type="lidar", time_offset_s=-0.01)
    suite = SensorSuite([cfg_cam, cfg_lid], SeededRNG(2))
    frames = suite.observe(_gt(ego_x=10.0, timestamp_s=1.0))
    by_id = {f.sensor_id: f for f in frames}
    assert by_id["cam"].timestamp_s == pytest.approx(1.02)
    assert by_id["lidar"].timestamp_s == pytest.approx(0.99)
    assert by_id["cam"].mount_pose.x_m == pytest.approx(11.5)


def test_sensor_frames_never_expose_ground_truth_ids():
    lidar = LidarSensorModel(_cfg())
    frame = lidar.observe(_gt(), SeededRNG(0))
    dump = frame.model_dump_json()
    assert "target_1" not in dump
    assert frame.observations[0].obs_id.startswith("lidar_")
