from __future__ import annotations

import pytest
from mosaic_common import (
    BehaviourState,
    ControlCommand,
    Decision,
    EgoOdometry,
    Pose2D,
    PredictedTrajectory,
    PredictionSet,
    SafetyConfig,
    TrajectoryCandidate,
    WorldObject,
    WorldObjectStatus,
    WorldState,
)
from mosaic_common.config import AgentConfig, EgoConfig, load_scenario
from mosaic_common.geometry import obb_clearance, obb_overlap, swept_obb_overlap
from mosaic_planning.costs import evaluate_candidate
from mosaic_prediction.models import generate_trajectory
from mosaic_safety import SafetyMonitor
from mosaic_sim import SimulationEngine
from pydantic import ValidationError

COV = (
    (0.01, 0.0, 0.0, 0.0),
    (0.0, 0.01, 0.0, 0.0),
    (0.0, 0.0, 1.0, 0.0),
    (0.0, 0.0, 0.0, 1.0),
)


def test_vehicle_dimensions_validated() -> None:
    with pytest.raises(ValidationError):
        EgoConfig(length_m=0.0)
    with pytest.raises(ValidationError):
        EgoConfig(width_m=-1.0)
    with pytest.raises(ValidationError):
        EgoConfig(length_m=2.0, wheelbase_m=2.8)
    with pytest.raises(ValidationError):
        AgentConfig(id="a", length_m=0.0)
    cfg = EgoConfig(length_m=5.0, width_m=2.2)
    assert (cfg.length_m, cfg.width_m) == (5.0, 2.2)


def test_obb_geometry_and_swept_detection() -> None:
    assert obb_overlap(0.0, 0.0, 0.0, 4.5, 2.0, 4.0, 0.0, 0.0, 4.5, 2.0)
    assert not obb_overlap(0.0, 0.0, 0.0, 4.5, 2.0, 5.0, 0.0, 0.0, 4.5, 2.0)
    assert obb_clearance(0.0, 0.0, 0.0, 4.5, 2.0, 5.0, 0.0, 0.0, 4.5, 2.0) == pytest.approx(
        0.5
    )
    assert obb_overlap(0.0, 0.0, 0.0, 4.5, 2.0, 0.0, 1.9, 0.0, 4.5, 2.0)
    assert not obb_overlap(0.0, 0.0, 0.0, 4.5, 2.0, 0.0, 2.1, 0.0, 4.5, 2.0)
    assert obb_overlap(0.0, 0.0, 0.0, 4.0, 1.0, 1.0, 1.0, 1.5707963267948966, 4.0, 1.0)
    assert swept_obb_overlap(
        (0.0, 0.0, 0.0),
        (10.0, 0.0, 0.0),
        (4.5, 2.0),
        (5.0, 0.0, 0.0),
        (5.0, 0.0, 0.0),
        (4.5, 2.0),
    )
    assert not swept_obb_overlap(
        (0.0, -2.5, 0.0),
        (10.0, -2.5, 0.0),
        (4.5, 2.0),
        (5.0, 0.0, 0.0),
        (5.0, 0.0, 0.0),
        (4.5, 2.0),
    )
    assert obb_clearance(
        28.7, 1.5, 0.0, 4.5, 2.0,
        42.0, 43.0, 1.5707963267948966, 2.5, 1.2,
    ) > 35.0


def test_parameterized_ego_dimensions_affect_collision_detection() -> None:
    cfg = load_scenario("configs/scenarios/S1_straight_clear.yaml")
    cfg.duration_s = 0.2
    cfg.dt_s = 0.1
    cfg.ego.start.x_m = 0.0
    cfg.ego.start.speed_m_s = 0.0
    cfg.agents = [
        AgentConfig(
            id="stationary_lead",
            start={"x_m": 7.0, "y_m": 0.0, "yaw_rad": 0.0, "speed_m_s": 0.0},
        )
    ]
    cmd = ControlCommand(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        accel_m_s2=0.0,
        steer_rad=0.0,
        source="open_loop",
    )
    short_sim = SimulationEngine(cfg)
    short_sim.step(cmd)
    assert not any(e.type == "collision_aabb" for e in short_sim.get_state().events)

    cfg.ego.length_m = 12.0
    long_sim = SimulationEngine(cfg)
    long_sim.step(cmd)
    assert any(e.type == "collision_aabb" for e in long_sim.get_state().events)


def test_planning_cost_uses_time_aligned_prediction() -> None:
    world = WorldState(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        ego=EgoOdometry(
            run_id="r",
            frame_id=0,
            timestamp_s=0.0,
            pose=Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0),
            speed_m_s=10.0,
        ),
        objects=[
            WorldObject(
                stable_id="W0001",
                source_track_id="T0001",
                class_label="vehicle",
                class_confidence=1.0,
                state_mean=(16.0, 0.0, 10.0, 0.0),
                covariance=COV,
                heading_rad=0.0,
                length_m=4.5,
                width_m=2.0,
                last_observation_s=0.0,
                last_update_s=0.0,
                status=WorldObjectStatus.OBSERVED,
            )
        ],
    )
    pred = PredictedTrajectory(
        object_id="W0001",
        model="cv",
        prediction_timestamp_s=0.0,
        horizon_s=3.0,
        dt_s=0.1,
        positions_xy_m=[(16.0 + 10.0 * (i + 1) * 0.1, 0.0) for i in range(30)],
        velocities_xy_m=[(10.0, 0.0)] * 30,
        covariances_xy_m2=[(0.01, 0.0, 0.01)] * 30,
    )
    cand = TrajectoryCandidate(
        candidate_id="cand_maintain",
        states=[
            {
                "x_m": 10.0 * (i + 1) * 0.25,
                "y_m": 0.0,
                "yaw_rad": 0.0,
                "speed_m_s": 10.0,
                "dt_s": 0.25,
            }
            for i in range(10)
        ],
        valid=True,
    )
    decision = Decision(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        state=BehaviourState.CRUISE,
        reason="test",
        target_speed_m_s=10.0,
        risk=0.0,
    )
    preds = PredictionSet(run_id="r", frame_id=0, timestamp_s=0.0, predictions=[pred])
    result = evaluate_candidate(cand, world, preds, decision, (-1.75, 1.75))
    assert result["valid"] is True
    assert result["min_separation_m"] > 8.0


def test_safety_monitor_independent_braking_geometry_check() -> None:
    mon = SafetyMonitor(SafetyConfig(), ego_dims=(4.5, 2.0))
    ego = EgoOdometry(
        run_id="r",
        frame_id=1,
        timestamp_s=0.1,
        pose=Pose2D(x_m=50.0, y_m=0.0, yaw_rad=0.0),
        speed_m_s=10.0,
    )
    obj = WorldObject(
        stable_id="W0001",
        source_track_id="T0001",
        class_label="vehicle",
        class_confidence=1.0,
        state_mean=(66.0, 0.0, 0.0, 0.0),
        covariance=COV,
        heading_rad=0.0,
        length_m=4.5,
        width_m=2.0,
        last_observation_s=0.1,
        last_update_s=0.1,
        status=WorldObjectStatus.OBSERVED,
    )
    world = WorldState(run_id="r", frame_id=1, timestamp_s=0.1, ego=ego, objects=[obj])
    assert mon._braking_geometry_safe(ego, -6.0, world) is True
    assert mon._braking_geometry_safe(ego, -1.0, world) is False


def test_braking_hypothesis_never_reverses() -> None:
    obj = WorldObject(
        stable_id="W0001",
        source_track_id="T0001",
        class_label="vehicle",
        class_confidence=1.0,
        state_mean=(58.9, 0.0, 0.074, -0.12),
        covariance=COV,
        heading_rad=0.0,
        length_m=4.5,
        width_m=2.0,
        last_observation_s=0.0,
        last_update_s=0.0,
        status=WorldObjectStatus.OBSERVED,
    )
    traj = generate_trajectory(
        obj=obj,
        model="cv",
        horizon_s=3.0,
        dt_s=0.1,
        prediction_timestamp_s=0.0,
        hypothesis_id="brake",
        accel_m_s2=-3.0,
    )
    assert all(vx >= 0.0 for vx, _ in traj.velocities_xy_m)
    assert all(
        b[0] >= a[0]
        for a, b in zip(traj.positions_xy_m, traj.positions_xy_m[1:], strict=False)
    )
