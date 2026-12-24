"""Unit tests for simulation engine, dynamics, and deterministic execution."""

from __future__ import annotations

import math

import pytest
from mosaic_common import (
    ControlCommand,
    Pose2D,
    VehicleState,
)
from mosaic_common.config import ScenarioConfig
from mosaic_sim import SimulationEngine
from mosaic_sim.dynamics import bicycle_step
from mosaic_sim.environment import RoadEnvironment, StaticObstacle


def _cmd(run_id: str = "r", frame_id: int = 0, timestamp_s: float = 0.0) -> ControlCommand:
    return ControlCommand(run_id=run_id, frame_id=frame_id, timestamp_s=timestamp_s)


def test_bicycle_step_straight_and_turning():
    state = VehicleState(pose=Pose2D(x_m=0.0, y_m=0.0, yaw_rad=0.0), speed_m_s=10.0)
    nxt = bicycle_step(state, 0.0, 0.0, 0.1)
    assert nxt.pose.x_m == pytest.approx(1.0)
    assert nxt.pose.y_m == pytest.approx(0.0)
    turned = bicycle_step(state, 0.0, 0.2, 0.1, wheelbase_m=2.8)
    assert turned.pose.yaw_rad > 0
    assert bicycle_step(turned, 0.0, 0.2, 0.1).pose.y_m > 0


def test_bicycle_command_saturation():
    state = VehicleState(pose=Pose2D(x_m=0.0, y_m=0.0), speed_m_s=0.0)
    nxt = bicycle_step(state, 100.0, 5.0, 0.1, max_accel_m_s2=3.0, max_steer_rad=0.5)
    assert nxt.accel_m_s2 == pytest.approx(3.0)
    assert nxt.steer_rad == pytest.approx(0.5)
    assert nxt.speed_m_s == pytest.approx(0.3)


def test_road_environment():
    road = RoadEnvironment(
        ScenarioConfig(scenario_id="r").map, [StaticObstacle("o", 10.0, 0.0, 2.0, 1.0)]
    )
    assert road.lane_centers_y_m == (-1.75, 1.75)
    assert road.within_road(10.0, 1.0)
    assert not road.within_road(10.0, 5.0)
    assert road.obstacles[0].corners()[0] == (9.0, -0.5)


def test_scenario_determinism_and_reset():
    cfg = ScenarioConfig(
        scenario_id="det",
        seed=99,
        dt_s=0.1,
        duration_s=1.0,
        ego={"start": {"x_m": 0.0, "speed_m_s": 10.0}},
        agents=[{"id": "a1", "start": {"x_m": 20.0, "speed_m_s": 5.0}}],
    )
    sim = SimulationEngine(cfg)
    run_a = []
    while not sim.clock.done:
        run_a.append(sim.step(_cmd()).model_dump(mode="json"))
    sim.reset()
    run_b = []
    while not sim.clock.done:
        run_b.append(sim.step(_cmd()).model_dump(mode="json"))
    assert run_a == run_b
    assert len(run_a) == 10
    assert run_a[-1]["ego"]["pose"]["x_m"] == pytest.approx(10.0)


def test_different_seeds_produce_same_ground_truth_without_noise():
    cfg = ScenarioConfig(scenario_id="det", seed=1, dt_s=0.1, duration_s=0.5)
    a = SimulationEngine(cfg)
    b = SimulationEngine(cfg.model_copy(update={"seed": 2}))
    ga = a.step(_cmd()).model_dump(mode="json")
    gb = b.step(_cmd()).model_dump(mode="json")
    ga.pop("run_id")
    gb.pop("run_id")
    assert ga == gb


def test_scripted_brake_and_pedestrian():
    cfg = ScenarioConfig(
        scenario_id="script",
        dt_s=0.1,
        duration_s=5.0,
        agents=[
            {
                "id": "lead",
                "behavior": "scripted_brake",
                "start": {"x_m": 20.0, "speed_m_s": 12.0},
                "script": [
                    {"at_s": 1.0, "action": "decelerate_to", "speed_m_s": 2.0, "accel_m_s2": -4.0}
                ],
            },
            {
                "id": "ped",
                "type": "pedestrian",
                "start": {"x_m": 30.0, "y_m": -5.0, "yaw_rad": math.pi / 2, "speed_m_s": 1.5},
            },
        ],
    )
    sim = SimulationEngine(cfg)
    initial = sim.get_state()
    final = None
    while not sim.clock.done:
        final = sim.step(_cmd())
    assert final is not None
    lead = next(o for o in final.objects if o.id == "lead")
    ped = next(o for o in final.objects if o.id == "ped")
    assert lead.speed_m_s == pytest.approx(2.0)
    assert ped.pose.y_m > initial.objects[1].pose.y_m
