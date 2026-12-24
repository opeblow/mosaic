"""Unit tests for shared contracts, config, RNG, clock, geometry, logging."""

from __future__ import annotations

import json
import math

import pytest
from mosaic_common import (
    SCHEMA_VERSION,
    GroundTruthState,
    JsonlLogger,
    ScenarioConfig,
    SeededRNG,
    SensorFrame,
    SensorModality,
    SimulationClock,
    load_scenario,
)
from mosaic_common.errors import ConfigError
from mosaic_common.geometry import (
    cartesian_to_polar,
    local_to_world,
    polar_to_cartesian,
    rotate_covariance_2d,
    transform_covariance_polar_to_world_xy,
    world_to_local,
    wrap_angle,
)


def test_versioned_contract_roundtrip():
    gt = GroundTruthState(
        run_id="r1",
        frame_id=0,
        timestamp_s=0.0,
        ego={"pose": {"x_m": 1.0, "y_m": 2.0, "yaw_rad": 0.1}, "speed_m_s": 10.0},
        objects=[],
    )
    assert gt.schema_version == SCHEMA_VERSION
    decoded = GroundTruthState.model_validate_json(gt.model_dump_json())
    assert decoded == gt


def test_generated_json_schemas_exist_and_include_version():
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    for name in ("ground_truth", "sensor_frame", "detection", "track", "experiment_report"):
        path = root / "schemas" / f"{name}.schema.json"
        assert path.is_file(), name
        schema = json.loads(path.read_text(encoding="utf-8"))
        assert "properties" in schema and "schema_version" in schema["properties"]


def test_config_validation_and_hash():
    cfg = ScenarioConfig(scenario_id="test", dt_s=0.1, duration_s=1.0, seed=7)
    same = ScenarioConfig(scenario_id="test", dt_s=0.1, duration_s=1.0, seed=7)
    diff = ScenarioConfig(scenario_id="test", dt_s=0.1, duration_s=1.0, seed=8)
    assert cfg.config_hash() == same.config_hash()
    assert cfg.config_hash() != diff.config_hash()
    with pytest.raises(ValueError):
        ScenarioConfig(scenario_id="bad", dt_s=-1.0)


def test_config_rejects_duplicate_ids():
    with pytest.raises(ValueError):
        ScenarioConfig(
            scenario_id="dup",
            agents=[{"id": "a"}, {"id": "a"}],
        )


def test_load_scenario_file():
    root = __import__("pathlib").Path(__file__).resolve().parents[2]
    cfg = load_scenario(root / "configs" / "scenarios" / "S2_lead_vehicle_brake.yaml")
    assert cfg.scenario_id == "S2_lead_vehicle_brake"
    assert cfg.seed == 42
    assert len(cfg.sensors) == 2
    with pytest.raises(ConfigError):
        load_scenario(root / "configs" / "scenarios" / "does_not_exist.yaml")


def test_rng_stream_determinism_and_independence():
    a = SeededRNG(123)
    b = SeededRNG(123)
    assert list(a.stream("camera").random(5)) == list(b.stream("camera").random(5))
    assert list(a.stream("lidar").random(5)) == list(b.stream("lidar").random(5))
    c = SeededRNG(123)
    _ = c.stream("camera").random(20)
    fresh = SeededRNG(123)
    assert list(c.stream("lidar").random(5)) == list(fresh.stream("lidar").random(5))


def test_clock_fixed_timestep():
    clock = SimulationClock(0.1, 0.3)
    frames = []
    while not clock.done:
        frames.append(clock.tick())
    assert frames == [(0, 0.0), (1, 0.1), (2, 0.2)]
    with pytest.raises(RuntimeError):
        clock.tick()
    clock.reset()
    assert clock.frame_id == 0 and clock.time_s == 0.0


def test_coordinate_transforms():
    mount = {"x_m": 10.0, "y_m": 5.0, "yaw_rad": math.pi / 2}
    local = world_to_local(10.0, 8.0, mount)
    assert local[0] == pytest.approx(3.0)
    assert local[1] == pytest.approx(0.0)
    world = local_to_world(*local, mount)
    assert world[0] == pytest.approx(10.0)
    assert world[1] == pytest.approx(8.0)
    r, th = cartesian_to_polar(*local)
    assert r == pytest.approx(3.0)
    assert polar_to_cartesian(r, th) == pytest.approx(local)


def test_covariance_rotation_and_wrap_angle():
    cov = (4.0, 0.0, 1.0)
    rotated = rotate_covariance_2d(cov, math.pi / 2)
    assert rotated == pytest.approx((1.0, 0.0, 4.0))
    c = transform_covariance_polar_to_world_xy(10.0, 0.0, 0.1, 0.01, 0.0)
    assert c[0] == pytest.approx(0.01)
    assert c[2] == pytest.approx((10.0 * 0.01) ** 2)
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi)


def test_jsonl_logger(tmp_path):
    path = tmp_path / "log.jsonl"
    with JsonlLogger(path) as logger:
        logger.write({"b": 2, "a": 1})
        logger.write({"frame": 1})
    lines = path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2
    assert lines[0] == '{"a":1,"b":2}'


def test_sensor_frame_contract_validation():
    frame = SensorFrame(
        run_id="r1",
        frame_id=1,
        sensor_id="lidar",
        modality=SensorModality.LIDAR,
        timestamp_s=0.1,
        coordinate_frame="sensor_lidar",
        mount_pose={"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
        noise={"range_std_m": 0.05},
        observations=[],
    )
    assert SensorFrame.model_validate_json(frame.model_dump_json()) == frame
