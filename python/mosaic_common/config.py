"""Configuration loading, validation, and deterministic hashing."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Literal

import yaml
from pydantic import BaseModel, Field, model_validator

from mosaic_common.errors import ConfigError
from mosaic_common.types import SCHEMA_VERSION, SensorMountPose


class StaticObstacleConfig(BaseModel):
    id: str
    center_x_m: float
    center_y_m: float
    length_m: float
    width_m: float


class MapConfig(BaseModel):
    type: str = "straight_two_lane"
    length_m: float = 250.0
    lane_width_m: float = 3.5
    obstacles: list[StaticObstacleConfig] = Field(default_factory=list)

    @model_validator(mode="after")
    def _validate(self) -> MapConfig:
        if self.length_m <= 0 or self.lane_width_m <= 0:
            raise ValueError("map length and lane width must be positive")
        return self


class StartState(BaseModel):
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    speed_m_s: float = 0.0


class EgoConfig(BaseModel):
    id: str = "ego"
    model: str = "bicycle"
    wheelbase_m: float = 2.8
    length_m: float = 4.5
    width_m: float = 2.0
    max_accel_m_s2: float = 3.0
    max_decel_m_s2: float = -6.0
    max_speed_m_s: float = 30.0
    max_steer_rad: float = 0.5
    start: StartState = Field(default_factory=StartState)
    goal: dict[str, Any] = Field(default_factory=lambda: {"type": "reach_x", "x_m": 180.0})

    @model_validator(mode="after")
    def _validate(self) -> EgoConfig:
        if self.wheelbase_m <= 0 or self.length_m <= 0 or self.width_m <= 0:
            raise ValueError("ego wheelbase, length, and width must be positive")
        if self.length_m < self.wheelbase_m:
            raise ValueError("ego length must be at least the wheelbase")
        return self


class AgentScriptStep(BaseModel):
    at_s: float
    action: Literal["decelerate_to", "accelerate_to", "set_speed"]
    speed_m_s: float = 0.0
    accel_m_s2: float = -3.0


class AgentConfig(BaseModel):
    id: str
    type: Literal["vehicle", "pedestrian"] = "vehicle"
    behavior: str = "constant_speed"
    start: StartState = Field(default_factory=StartState)
    script: list[AgentScriptStep] = Field(default_factory=list)
    length_m: float = 4.5
    width_m: float = 2.0

    @model_validator(mode="after")
    def _validate(self) -> AgentConfig:
        if self.length_m <= 0 or self.width_m <= 0:
            raise ValueError("agent length and width must be positive")
        return self


class SensorNoiseConfig(BaseModel):
    range_std_m: float = 0.05
    bearing_std_rad: float = 0.005
    miss_probability: float = 0.01
    false_positive_rate: float = 0.0
    degrade_after_s: float | None = None
    degrade_miss_probability: float = 1.0
    degrade_range_std_m: float | None = None
    degrade_bearing_std_rad: float | None = None


class SensorConfig(BaseModel):
    id: str
    type: Literal["camera", "lidar"] = "lidar"
    fov_deg: float = 360.0
    range_m: float = 60.0
    rate_hz: float = 10.0
    noise: SensorNoiseConfig = Field(default_factory=SensorNoiseConfig)
    mount: SensorMountPose = Field(default_factory=SensorMountPose)
    occlusion_enabled: bool = True
    time_offset_s: float = 0.0
    lane_ray_count: int = 120

    @model_validator(mode="after")
    def _validate(self) -> SensorConfig:
        if not (0 < self.fov_deg <= 360):
            raise ValueError("fov_deg must be in (0, 360]")
        if self.range_m <= 0 or self.rate_hz <= 0:
            raise ValueError("range_m and rate_hz must be positive")
        if not (0 <= self.noise.miss_probability <= 1):
            raise ValueError("miss_probability must be in [0, 1]")
        return self


class EvaluationConfig(BaseModel):
    metrics: list[str] = Field(default_factory=list)
    pass_criteria: dict[str, Any] = Field(default_factory=dict)


class MemoryConfig(BaseModel):
    max_occlusion_s: float = 3.0
    max_coast_frames: int = 8
    confidence_decay_per_s: float = 0.35
    process_noise_m2_s3: float = 2.0
    reacquisition_gate: float = 9.210340371976184
    min_confidence: float = 0.08

    @model_validator(mode="after")
    def _validate(self) -> MemoryConfig:
        if self.max_occlusion_s < 0:
            raise ValueError("memory.max_occlusion_s must be >= 0")
        if self.max_coast_frames < 0:
            raise ValueError("memory.max_coast_frames must be >= 0")
        if self.confidence_decay_per_s < 0:
            raise ValueError("memory.confidence_decay_per_s must be >= 0")
        if self.process_noise_m2_s3 <= 0:
            raise ValueError("memory.process_noise_m2_s3 must be > 0")
        if self.reacquisition_gate <= 0:
            raise ValueError("memory.reacquisition_gate must be > 0")
        if not (0 <= self.min_confidence <= 1):
            raise ValueError("memory.min_confidence must be within [0, 1]")
        return self


class AutonomyConfig(BaseModel):
    mode: Literal["open_loop", "closed_loop"] = "open_loop"
    prediction_model: Literal["cv", "ctrv", "lane_following"] = "cv"
    prediction_horizon_s: float = 3.0
    prediction_dt_s: float = 0.1
    multi_hypothesis: bool = True
    planner_horizon_s: float = 2.5
    planner_dt_s: float = 0.25
    desired_speed_m_s: float = 10.0
    target_lane_y_m: float | None = None
    safety_monitor_enabled: bool = True


class RiskConfig(BaseModel):
    ttc_threshold_s: float = 3.5
    separation_threshold_m: float = 7.0
    near_miss_separation_m: float = 3.0
    pedestrian_proximity_m: float = 9.0
    hard_min_separation_m: float = 2.5
    uncertainty_inflation_k: float = 2.0
    caution_risk: float = 0.25
    yield_risk: float = 0.45
    brake_risk: float = 0.65
    emergency_risk: float = 0.85
    hysteresis: float = 0.08


class ControlConfig(BaseModel):
    kp: float = 0.9
    ki: float = 0.05
    kd: float = 0.1
    lookahead_m: float = 6.0
    max_steer_rad: float = 0.5
    max_accel_m_s2: float = 3.0
    max_decel_m_s2: float = -6.0


class SafetyConfig(BaseModel):
    fail_closed: bool = True
    max_stale_s: float = 0.6
    max_cov_trace_m2: float = 40.0
    caution_decel_m_s2: float = -1.5
    emergency_decel_m_s2: float = -6.0


class ScenarioConfig(BaseModel):
    schema_version: str = SCHEMA_VERSION
    scenario_id: str
    name: str = ""
    description: str = ""
    seed: int = 42
    duration_s: float = 12.0
    dt_s: float = 0.1
    map: MapConfig = Field(default_factory=MapConfig)
    ego: EgoConfig = Field(default_factory=EgoConfig)
    agents: list[AgentConfig] = Field(default_factory=list)
    sensors: list[SensorConfig] = Field(default_factory=list)
    memory_enabled: bool = False
    autonomy: AutonomyConfig = Field(default_factory=AutonomyConfig)
    memory: MemoryConfig = Field(default_factory=MemoryConfig)
    risk: RiskConfig = Field(default_factory=RiskConfig)
    control: ControlConfig = Field(default_factory=ControlConfig)
    safety: SafetyConfig = Field(default_factory=SafetyConfig)
    evaluation: EvaluationConfig = Field(default_factory=EvaluationConfig)

    @model_validator(mode="after")
    def _validate(self) -> ScenarioConfig:
        if self.dt_s <= 0 or self.duration_s <= 0:
            raise ValueError("dt_s and duration_s must be positive")
        ids = [self.ego.id] + [a.id for a in self.agents]
        if len(ids) != len(set(ids)):
            raise ValueError("duplicate object ids in scenario")
        sensor_ids = [s.id for s in self.sensors]
        if len(sensor_ids) != len(set(sensor_ids)):
            raise ValueError("duplicate sensor ids in scenario")
        return self

    def config_hash(self) -> str:
        canonical = json.dumps(self.model_dump(mode="json"), sort_keys=True, separators=(",", ":"))
        return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def load_scenario(path: str | Path) -> ScenarioConfig:
    """Load and validate a scenario from YAML or JSON."""
    p = Path(path)
    if not p.is_file():
        raise ConfigError(f"scenario file not found: {p}")
    try:
        raw = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (yaml.YAMLError, OSError) as exc:
        raise ConfigError(f"failed to read scenario {p}: {exc}") from exc
    try:
        return ScenarioConfig.model_validate(raw)
    except Exception as exc:
        raise ConfigError(f"invalid scenario {p}: {exc}") from exc
