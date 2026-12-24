"""Versioned shared data contracts for MOSAIC.

GroundTruthState is produced by simulation/scenario generation and may be
consumed only by simulation internals (sensor modelling) and evaluation.
"""

from __future__ import annotations

from enum import StrEnum
from typing import Any, Literal

from pydantic import BaseModel, Field, model_validator

SCHEMA_VERSION = "1.0.0"
COORDINATE_FRAME = "world_enu"


class HealthStatus(StrEnum):
    OK = "OK"
    DEGRADED = "DEGRADED"
    FAILED = "FAILED"


class ObjectClass(StrEnum):
    EGO = "ego"
    VEHICLE = "vehicle"
    PEDESTRIAN = "pedestrian"


class SensorModality(StrEnum):
    CAMERA = "camera"
    LIDAR = "lidar"


class DetectionSource(StrEnum):
    SIMULATED_DETECTION = "simulated_detection"
    CAMERA_CV = "camera_cv"
    LIDAR_CLUSTERING = "lidar_clustering"
    LEARNED_MODEL = "learned_model"


class WorldObjectStatus(StrEnum):
    OBSERVED = "observed"
    PREDICTED = "predicted"
    OCCLUDED = "occluded"
    LOST = "lost"
    EXPIRED = "expired"


class BehaviourState(StrEnum):
    CRUISE = "CRUISE"
    CAUTION = "CAUTION"
    YIELD = "YIELD"
    BRAKE = "BRAKE"
    EMERGENCY_STOP = "EMERGENCY_STOP"
    DEGRADED_OPERATION = "DEGRADED_OPERATION"


class FallbackMode(StrEnum):
    NORMAL = "NORMAL"
    CAUTION = "CAUTION"
    DEGRADED = "DEGRADED"
    EMERGENCY_STOP = "EMERGENCY_STOP"


class PredictionModelType(StrEnum):
    CV = "cv"
    CTRV = "ctrv"
    LANE_FOLLOWING = "lane_following"


class Diagnostics(BaseModel):
    module_name: str
    latency_ms: float = 0.0
    health: HealthStatus = HealthStatus.OK
    counts: dict[str, int] = Field(default_factory=dict)
    warnings: list[str] = Field(default_factory=list)
    numeric_metrics: dict[str, float] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _check_latency(self) -> Diagnostics:
        if self.latency_ms < 0:
            raise ValueError("latency_ms must be non-negative")
        return self


class Pose2D(BaseModel):
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


class Velocity2D(BaseModel):
    vx_m_s: float
    vy_m_s: float


class ObjectShape(BaseModel):
    length_m: float = 4.5
    width_m: float = 2.0
    height_m: float = 1.5


class VehicleState(BaseModel):
    pose: Pose2D
    speed_m_s: float = 0.0
    accel_m_s2: float = 0.0
    steer_rad: float = 0.0


class GroundTruthObject(BaseModel):
    id: str
    object_class: ObjectClass
    pose: Pose2D
    velocity: Velocity2D
    speed_m_s: float
    shape: ObjectShape
    visible: bool = True
    behavior: str = "constant_speed"


class SimEvent(BaseModel):
    type: str
    timestamp_s: float
    detail: str = ""


class GroundTruthState(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    coordinate_frame: str = COORDINATE_FRAME
    ego: VehicleState
    objects: list[GroundTruthObject] = Field(default_factory=list)
    events: list[SimEvent] = Field(default_factory=list)


class ControlCommand(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    accel_m_s2: float = 0.0
    steer_rad: float = 0.0
    source: Literal["controller", "fallback", "open_loop"] = "open_loop"


class SensorNoiseModel(BaseModel):
    range_std_m: float = 0.05
    bearing_std_rad: float = 0.005
    miss_probability: float = 0.01
    false_positive_rate: float = 0.0


class SensorMountPose(BaseModel):
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0


class RawObservation(BaseModel):
    obs_id: str
    timestamp_s: float
    range_m: float
    bearing_rad: float
    radial_velocity_m_s: float | None = None
    class_label: ObjectClass = ObjectClass.VEHICLE
    class_confidence: float = 1.0
    detection_confidence: float = 1.0
    is_false_positive: bool = False
    covariance_xy_m2: tuple[float, float, float] = (0.01, 0.0, 0.01)


class SensorFrame(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    sensor_id: str
    modality: SensorModality
    timestamp_s: float
    coordinate_frame: str
    mount_pose: SensorMountPose
    noise: SensorNoiseModel
    degraded: bool = False
    degradation_reason: str = ""
    observations: list[RawObservation] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class Detection(BaseModel):
    detection_id: str
    sensor_id: str
    modality: SensorModality
    timestamp_s: float
    position_xy_m: tuple[float, float]
    covariance_xy_m2: tuple[float, float, float]
    class_label: ObjectClass
    class_confidence: float
    detection_confidence: float
    radial_velocity_m_s: float | None = None
    source: DetectionSource = DetectionSource.SIMULATED_DETECTION
    is_false_positive: bool = False


class DetectionSet(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    coordinate_frame: str = COORDINATE_FRAME
    detections: list[Detection] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class Track(BaseModel):
    track_id: str
    state_mean: tuple[float, float, float, float]
    covariance: tuple[tuple[float, float, float, float], ...]
    class_label: ObjectClass
    class_confidence: float
    age_frames: int
    hits: int
    misses: int
    status: Literal["tentative", "confirmed", "coasted", "deleted"]
    confidence: float
    last_update_s: float
    source: Literal["track", "memory"] = "track"
    occlusion_probability: float = 0.0


class TrackSet(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    coordinate_frame: str = COORDINATE_FRAME
    tracks: list[Track] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class ExperimentReport(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    scenario_id: str
    seed: int
    config_hash: str
    num_frames: int
    duration_s: float
    metrics: dict[str, float] = Field(default_factory=dict)
    diagnostics: dict[str, Any] = Field(default_factory=dict)
    metadata: dict[str, Any] = Field(default_factory=dict)
    day2: dict[str, Any] = Field(default_factory=dict)


class EgoOdometry(BaseModel):
    """Ego's own state estimate; never contains other agents' ground truth."""

    run_id: str
    frame_id: int
    timestamp_s: float
    pose: Pose2D
    speed_m_s: float
    accel_m_s2: float = 0.0
    steer_rad: float = 0.0


class WorldObject(BaseModel):
    stable_id: str
    source_track_id: str
    class_label: ObjectClass
    class_confidence: float
    state_mean: tuple[float, float, float, float]
    covariance: tuple[tuple[float, float, float, float], ...]
    accel_xy_m_s2: tuple[float, float] = (0.0, 0.0)
    heading_rad: float = 0.0
    length_m: float = 4.5
    width_m: float = 2.0
    last_observation_s: float
    last_update_s: float
    freshness_s: float = 0.0
    status: WorldObjectStatus = WorldObjectStatus.OBSERVED
    confidence: float = 1.0
    information_source: Literal["observation", "prediction", "memory"] = "observation"
    occlusion_probability: float = 0.0


class WorldState(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    coordinate_frame: str = COORDINATE_FRAME
    ego: EgoOdometry
    objects: list[WorldObject] = Field(default_factory=list)
    transitions: list[dict[str, Any]] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class PredictedTrajectory(BaseModel):
    object_id: str
    model: PredictionModelType
    hypothesis_id: str = "nominal"
    hypothesis_probability: float = 1.0
    prediction_timestamp_s: float
    horizon_s: float
    dt_s: float
    positions_xy_m: list[tuple[float, float]] = Field(default_factory=list)
    velocities_xy_m: list[tuple[float, float]] = Field(default_factory=list)
    covariances_xy_m2: list[tuple[float, float, float]] = Field(default_factory=list)


class PredictionSet(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    predictions: list[PredictedTrajectory] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class RiskAssessment(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    min_ttc_s: float
    min_separation_m: float
    max_risk: float
    near_miss_count: int = 0
    per_object: dict[str, dict[str, float]] = Field(default_factory=dict)
    contributing_factors: list[str] = Field(default_factory=list)
    sensor_health: HealthStatus = HealthStatus.OK
    diagnostics: Diagnostics | None = None


class Decision(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    state: BehaviourState
    reason: str
    target_speed_m_s: float
    risk: float
    contributing_factors: list[str] = Field(default_factory=list)
    diagnostics: Diagnostics | None = None


class TrajectoryCandidate(BaseModel):
    candidate_id: str
    states: list[dict[str, float]] = Field(default_factory=list)
    valid: bool = True
    rejection_reason: str = ""
    cost_total: float = 0.0
    cost_breakdown: dict[str, float] = Field(default_factory=dict)
    min_separation_m: float = float("inf")
    min_ttc_s: float = float("inf")


class Plan(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    planning_status: Literal["ok", "no_valid_candidate", "failed"] = "ok"
    candidates: list[TrajectoryCandidate] = Field(default_factory=list)
    selected_id: str | None = None
    rejected: list[TrajectoryCandidate] = Field(default_factory=list)
    cost_breakdown: dict[str, float] = Field(default_factory=dict)
    diagnostics: Diagnostics | None = None


class SafetyVerdict(BaseModel):
    schema_version: str = SCHEMA_VERSION
    run_id: str
    frame_id: int
    timestamp_s: float
    approved: bool
    fallback_mode: FallbackMode
    command: ControlCommand
    reasons: list[str] = Field(default_factory=list)
    checks: dict[str, bool] = Field(default_factory=dict)
    diagnostics: Diagnostics | None = None


