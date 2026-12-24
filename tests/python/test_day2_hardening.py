from __future__ import annotations

from pathlib import Path

import pytest
from mosaic_common import (
    ControlCommand,
    EgoOdometry,
    HealthStatus,
    Pose2D,
    SensorFrame,
    SensorModality,
    SensorMountPose,
    Track,
    TrackSet,
)
from mosaic_common.config import MemoryConfig, load_scenario
from mosaic_eval import VerticalSliceRunner
from mosaic_safety import SafetyMonitor
from mosaic_world_model import WorldModel
from pydantic import ValidationError


def test_memory_config_rejects_invalid_values() -> None:
    with pytest.raises(ValidationError):
        MemoryConfig(max_occlusion_s=-1)
    with pytest.raises(ValidationError):
        MemoryConfig(min_confidence=-0.1)
    with pytest.raises(ValidationError):
        MemoryConfig(min_confidence=1.1)
    with pytest.raises(ValidationError):
        MemoryConfig(max_coast_frames=-1)
    with pytest.raises(ValidationError):
        MemoryConfig(confidence_decay_per_s=-0.1)
    with pytest.raises(ValidationError):
        MemoryConfig(process_noise_m2_s3=0)
    with pytest.raises(ValidationError):
        MemoryConfig(reacquisition_gate=0)


def test_memory_config_boundary_values_and_existing_scenarios_load() -> None:
    cfg = MemoryConfig(
        max_occlusion_s=0,
        max_coast_frames=0,
        confidence_decay_per_s=0,
        min_confidence=0.0,
    )
    assert cfg.max_occlusion_s == 0
    for p in sorted(Path("configs/scenarios").glob("D*.yaml")):
        load_scenario(p)


def test_safety_monitor_fail_closed_for_missing_inputs() -> None:
    sm = SafetyMonitor()
    cmd = ControlCommand(
        run_id="r",
        frame_id=1,
        timestamp_s=0.1,
        accel_m_s2=2.0,
        steer_rad=0.0,
        source="controller",
    )
    verdict = sm.evaluate(
        proposed=cmd,
        plan=None,
        risk=None,
        world=None,
        sensor_health=HealthStatus.FAILED,
        ego=None,
    )
    assert verdict.approved is False
    assert verdict.fallback_mode.value == "EMERGENCY_STOP"
    assert verdict.command.source == "fallback"
    assert verdict.command.accel_m_s2 <= -1.0
    assert "critical_info_missing" in verdict.reasons


def test_safety_monitor_fail_closed_for_invalid_command() -> None:
    sm = SafetyMonitor()
    bad = ControlCommand(
        run_id="r",
        frame_id=1,
        timestamp_s=0.1,
        accel_m_s2=99.0,
        steer_rad=0.0,
        source="controller",
    )
    verdict = sm.evaluate(
        proposed=bad,
        plan=None,
        risk=None,
        world=None,
        sensor_health=HealthStatus.FAILED,
        ego=None,
    )
    assert verdict.approved is False
    assert verdict.fallback_mode.value == "EMERGENCY_STOP"
    assert "invalid_command" in verdict.reasons


def test_d5_geometry_collision_semantics_are_reported(tmp_path: Path) -> None:
    """D5: footprint-aware avoidance yields zero geometric collisions with stop-only safety.

    The geometry detector remains active (S2 open-loop still reports collisions), while
    the closed-loop stack now prevents D5 OBB overlap without weakening collision geometry.
    """
    cfg = load_scenario("configs/scenarios/D5_emergency_braking.yaml")
    report = VerticalSliceRunner(cfg, tmp_path / "d5").run()
    assert report.metrics["min_separation_m"] == report.metrics["min_predicted_separation_m"]
    assert report.metrics["min_ego_gt_distance_m"] > 1.0
    assert report.metrics["min_ego_gt_clearance_m"] > 0.0
    assert report.metrics["collision_count"] == 0.0
    assert report.metrics["collision_episodes"] == 0.0
    assert report.metrics["collision_frames"] == 0.0
    assert report.metrics["safety_interventions"] > 0.0

    s2 = load_scenario("configs/scenarios/S2_lead_vehicle_brake.yaml")
    s2_report = VerticalSliceRunner(s2, tmp_path / "s2").run()
    assert s2_report.metadata["autonomy_mode"] == "open_loop"
    assert s2_report.metrics["collision_episodes"] > 0.0
    assert s2_report.metrics["min_ego_gt_clearance_m"] == 0.0


def test_world_model_reacquires_same_stable_id_after_lost_track() -> None:
    wm = WorldModel(run_id="r", memory_enabled=True)
    ego = EgoOdometry(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        pose=Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0),
        speed_m_s=0.0,
    )
    frame = SensorFrame(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        sensor_id="lidar",
        modality=SensorModality.LIDAR,
        mount_pose=SensorMountPose(),
        coordinate_frame="world_enu",
        noise={"range_std_m": 0.0, "bearing_std_rad": 0.0},
        detections=[],
    )
    cov = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
    t1 = Track(
        track_id="T0001",
        state_mean=(20.0, 0.0, 10.0, 0.0),
        covariance=cov,
        class_label="vehicle",
        class_confidence=0.9,
        age_frames=5,
        hits=5,
        misses=0,
        status="confirmed",
        confidence=1.0,
        last_update_s=0.0,
    )
    ws1 = wm.update(
        TrackSet(run_id="r", frame_id=0, timestamp_s=0.0, tracks=[t1]),
        [frame],
        ego,
        0.1,
    )
    assert ws1.objects[0].stable_id == "W0001"

    ws2 = wm.update(
        TrackSet(run_id="r", frame_id=1, timestamp_s=0.1, tracks=[]),
        [frame],
        EgoOdometry(
            run_id="r",
            frame_id=1,
            timestamp_s=0.1,
            pose=Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0),
            speed_m_s=0.0,
        ),
        0.1,
    )
    assert len(ws2.objects) == 1
    assert ws2.objects[0].status.value in ("lost", "occluded")

    t2 = Track(
        track_id="T0099",
        state_mean=(21.0, 0.0, 10.0, 0.0),
        covariance=cov,
        class_label="vehicle",
        class_confidence=0.9,
        age_frames=1,
        hits=1,
        misses=0,
        status="confirmed",
        confidence=0.9,
        last_update_s=0.2,
    )
    ws3 = wm.update(
        TrackSet(run_id="r", frame_id=2, timestamp_s=0.2, tracks=[t2]),
        [frame],
        EgoOdometry(
            run_id="r",
            frame_id=2,
            timestamp_s=0.2,
            pose=Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0),
            speed_m_s=0.0,
        ),
        0.1,
    )
    assert any(o.stable_id == "W0001" for o in ws3.objects)
    assert any(tr.get("reason") == "reacquired_after_occlusion" for tr in ws3.transitions)
