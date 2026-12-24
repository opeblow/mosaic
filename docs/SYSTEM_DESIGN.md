# MOSAIC System Design

## 1. Scope

This document defines subsystem responsibilities, module boundaries, and interface contracts for MOSAIC. It is the implementation-facing companion to `docs/ARCHITECTURE.md`.

## 2. Global Conventions

- **Units**: meters, seconds, radians, m/s, m/s^2.
- **Frames**: `world_enu` (default), `ego_body` (x forward, y left), sensor frames declared by mount transform.
- **Time**: simulation time (`timestamp_s`) is authoritative; wall-clock used only for profiling.
- **Determinism**: all stochastic components accept an explicit RNG seed/stream.
- **Versioning**: every serialized payload includes `schema_version`.
- **No truth leakage**: perception/fusion/tracking/prediction/planning receive only observations/estimates, never `GroundTruthState`.

## 3. Repository/Module Structure

```text
python/
  mosaic_common/        # types, geometry, transforms, seeding, schemas, logging, time
  mosaic_sim/           # scenario loader, world state, sensor scheduler, runner
  mosaic_perception/    # camera/lidar/radar detectors (classical baselines)
  mosaic_fusion/        # time sync, association, measurement fusion
  mosaic_tracking/      # track manager, filters, data association
  mosaic_world_model/   # entity store, memory, occlusion reasoning
  mosaic_prediction/    # intent/motion prediction models
  mosaic_planning/      # risk, behavior decision, trajectory generation
  mosaic_control/       # longitudinal/lateral controllers
  mosaic_safety/        # ODD/health monitors, fallback manager
  mosaic_eval/          # metrics, scenarios, batch runner, reports
cpp/
  include/mosaic/       # geometry.hpp, dynamics.hpp, sim_core.hpp, collision.hpp
  src/                  # implementations
web/src/                # UI, Convex client, visualization
convex/                 # schema.ts, scenarios.ts, runs.ts, telemetry.ts, metrics.ts
schemas/                # JSON schema contracts
```

## 4. Subsystem Contracts

Each contract below specifies the required interface. Python is the reference API; C++/TS equivalents must preserve field names and semantics.

### 4.1 Simulation and Environment Generation

**Responsibility**: advance deterministic world state and provide ground truth.

**Inputs**
- `ScenarioConfig` (map, agents, ego start, behaviors, dt, seed, duration)
- `ControlCommand` (ego actuation)

**Outputs**
- `GroundTruthState` (ego + agents + static objects)
- `SimEvent` (collision, out-of-bounds, timeout)

**Interface (Python)**
```python
class SimulationEngine(Protocol):
    def reset(self, config: ScenarioConfig) -> GroundTruthState: ...
    def step(self, command: ControlCommand, dt_s: float) -> tuple[GroundTruthState, list[SimEvent]]: ...
    def get_time_s(self) -> float: ...
```

**Rules**
- Fixed timestep only in baseline mode.
- Agent scripts are deterministic (IDM-like/lane-follow/turn script) with seeded perturbations.

### 4.2 Sensor Modelling

**Responsibility**: transform ground truth into sensor-specific observations with noise, FOV, range, and occlusion.

**Inputs**: `GroundTruthState`, `SensorConfig`, RNG stream.
**Outputs**: `SensorFrame` (`CameraFrame | LidarFrame | RadarFrame`).

**Interface**
```python
class SensorModel(Protocol):
    sensor_id: str
    modality: Literal["camera", "lidar", "radar"]
    def observe(self, gt: GroundTruthState, rng: RandomGenerator) -> SensorFrame: ...
```

**Minimum sensor set**
- Camera-like: 2D detections in image-like bearing space + estimated range (noisy), class label noise.
- Lidar-like: 2D point returns / clustered detections with range-bearing noise.
- Radar-like (optional): range + radial velocity, lower angular resolution.

### 4.3 Perception

**Responsibility**: convert raw sensor frames into normalized detections.

**Inputs**: `SensorFrame`
**Outputs**: `DetectionSet`

**Interface**
```python
class PerceptionModule(Protocol):
    def detect(self, frame: SensorFrame) -> DetectionSet: ...
```

**Baseline**
- Lidar: clustering + centroid + bounding box.
- Camera: project GT-visible objects through camera model in sim sensor path but emit only detection observations (implementation note: camera detector consumes camera frame, not GT object list; for baseline, camera frame carries projected noisy measurements produced by sensor model).
- Radar: thresholded detections passthrough.

### 4.4 Multi-Sensor Fusion

**Responsibility**: time-align and associate detections from multiple sensors into fused measurements.

**Inputs**: list[`DetectionSet`], ego pose, fusion config.
**Outputs**: `FusedMeasurementSet`

**Interface**
```python
class FusionModule(Protocol):
    def fuse(self, detections: list[DetectionSet], timestamp_s: float) -> FusedMeasurementSet: ...
```

**Baseline**: nearest-neighbor / gated Mahalanobis association; covariance-weighted position/velocity fusion.

### 4.5 Object Detection and Tracking

**Responsibility**: maintain persistent track identities across frames.

**Inputs**: `FusedMeasurementSet`, previous `TrackSet`.
**Outputs**: `TrackSet`.

**Interface**
```python
class Tracker(Protocol):
    def update(self, measurements: FusedMeasurementSet, dt_s: float) -> TrackSet: ...
    def get_tracks(self) -> TrackSet: ...
```

**Baseline**: constant-velocity Kalman filter per track + global nearest-neighbor or Hungarian assignment + track birth/death logic.

### 4.6 State Estimation

**Responsibility**: provide filtered kinematic state and uncertainty.

**Inputs**: assigned measurement, prior state.
**Outputs**: posterior `StateEstimate` (mean, covariance).

**Interface**
```python
class StateEstimator(Protocol):
    def predict(self, dt_s: float) -> StateEstimate: ...
    def update(self, measurement: Measurement) -> StateEstimate: ...
```

**Baseline**: linear KF (CV model). Extension: EKF/CTRV for turning targets.

### 4.7 Persistent World Model

**Responsibility**: maintain canonical, queryable world state for downstream modules.

**Inputs**: `TrackSet`, ego state, map/lane context, timestamp.
**Outputs**: `WorldModelSnapshot`.

**Interface**
```python
class WorldModel(Protocol):
    def update(self, tracks: TrackSet, ego_state: EgoState, timestamp_s: float) -> WorldModelSnapshot: ...
    def get_snapshot(self) -> WorldModelSnapshot: ...
```

**Contains**: active objects, occluded-memory objects, lane/map references, ego state, freshness/health metadata.

### 4.8 Temporal Scene Memory

**Responsibility**: retain unseen-but-recently-observed objects with decaying confidence.

**Inputs**: track disappearance events, last known states, occlusion evidence.
**Outputs**: memory objects with TTL/confidence decay.

**Interface**
```python
class TemporalMemory(Protocol):
    def update(self, snapshot: WorldModelSnapshot) -> list[MemoryObject]: ...
    def prune(self, timestamp_s: float) -> None: ...
```

**Rule**: memory objects are explicitly marked `source="memory"` and never promoted to confirmed active tracks without new observation.

### 4.9 Occlusion Reasoning

**Responsibility**: distinguish "not observed" due to occlusion vs true absence.

**Inputs**: sensor FOV/rays, static obstacles, tracked objects, map geometry.
**Outputs**: occlusion probability / visibility status per tracked or memory object.

**Interface**
```python
class OcclusionReasoner(Protocol):
    def evaluate(self, world: WorldModelSnapshot, sensor_frames: list[SensorFrame]) -> OcclusionReport: ...
```

**Baseline**: 2D ray/grid occlusion mask from lidar/camera FOV and object footprints.

### 4.10 Behaviour Prediction

**Responsibility**: predict other agents' future motion.

**Inputs**: `WorldModelSnapshot`, history buffer.
**Outputs**: `PredictionSet` (multi-hypothesis trajectories).

**Interface**
```python
class Predictor(Protocol):
    def predict(self, world: WorldModelSnapshot, horizon_s: float) -> PredictionSet: ...
```

**Baselines**
- Constant velocity / constant yaw-rate rollout.
- Lane-follow + IDM speed profile for road-constrained agents.

### 4.11 Uncertainty Estimation

**Responsibility**: normalize and expose uncertainty across modules.

**Inputs**: KF covariances, innovation stats, prediction spread, sensor health.
**Outputs**: uncertainty scalars/labels attached to tracks, predictions, and plan.

**Interface**
```python
class UncertaintyEstimator(Protocol):
    def assess(self, tracks: TrackSet, predictions: PredictionSet, diagnostics: dict) -> UncertaintyReport: ...
```

**Metrics**: covariance trace, NIS, track confidence, prediction entropy/spread.

### 4.12 Risk Assessment

**Responsibility**: compute collision/near-miss risk for candidate ego actions.

**Inputs**: ego trajectory candidate(s), `PredictionSet`, map constraints.
**Outputs**: `RiskAssessment`.

**Interface**
```python
class RiskAssessor(Protocol):
    def assess(self, ego_plan: Trajectory, world: WorldModelSnapshot, predictions: PredictionSet) -> RiskAssessment: ...
```

**Baseline metrics**: min predicted distance, TTC, headway, collision probability proxy.

### 4.13 Decision-Making

**Responsibility**: choose high-level maneuver.

**Inputs**: world snapshot, risk report, route goal, safety status.
**Outputs**: `BehaviorDecision` (`LANE_KEEP`, `YIELD`, `FOLLOW`, `STOP`, `CHANGE_LANE_LEFT/RIGHT` [future]).

**Interface**
```python
class DecisionModule(Protocol):
    def decide(self, world: WorldModelSnapshot, risk: RiskAssessment, goal: Goal) -> BehaviorDecision: ...
```

**Baseline**: rule-based policy with hysteresis and safety overrides.

### 4.14 Motion Planning

**Responsibility**: produce feasible, collision-checked trajectory.

**Inputs**: decision, ego state, predictions, map.
**Outputs**: `Trajectory`.

**Interface**
```python
class MotionPlanner(Protocol):
    def plan(self, world: WorldModelSnapshot, decision: BehaviorDecision, predictions: PredictionSet) -> Trajectory: ...
```

**Baseline**: sampled longitudinal profiles + lateral offset candidates (lattice-lite) scored by safety, comfort, progress.

### 4.15 Vehicle Control

**Responsibility**: track planned trajectory.

**Inputs**: `Trajectory`, current ego state.
**Outputs**: `ControlCommand`.

**Interface**
```python
class Controller(Protocol):
    def compute(self, ego_state: EgoState, trajectory: Trajectory, dt_s: float) -> ControlCommand: ...
```

**Baseline**: PID longitudinal + pure pursuit (or Stanley-lite) lateral, command saturation.

### 4.16 Safety Monitoring and Fallback

**Responsibility**: enforce runtime safety envelope and degrade gracefully.

**Inputs**: module health, timestamps, world/prediction/risk/plan validity.
**Outputs**: `SafetyStatus`, optional override `ControlCommand`.

**Interface**
```python
class SafetyMonitor(Protocol):
    def evaluate(self, context: SafetyContext) -> SafetyDecision: ...
```

**Fallback levels**
- `NOMINAL`: planner command accepted.
- `CAUTION`: reduced speed cap.
- `DEGRADED`: hold lane + controlled braking.
- `EMERGENCY_STOP`: maximum safe deceleration to stop.

### 4.17 Experiment Evaluation and Benchmarking

**Responsibility**: score run quality and compare baselines.

**Inputs**: run logs (GT + observations + estimates + predictions + plans + controls), config.
**Outputs**: `ExperimentReport`.

**Interface**
```python
class Evaluator(Protocol):
    def evaluate(self, run_log: RunLog, config: ScenarioConfig) -> ExperimentReport: ...
```

**Metrics**: tracking (MOTA-like simplified/ID switches/count errors), prediction ADE/FDE, planning safety (min TTC/distance), comfort (jerk), completion, runtime.

## 5. C++ Interface Contracts (Native Core)

C++ owns deterministic, CPU-sensitive kernels. Python remains source of orchestration.

```cpp
namespace mosaic {
struct Pose2D { double x; double y; double yaw_rad; };
struct Twist2D { double vx; double vy; double yaw_rate_rad_s; };
struct VehicleState { Pose2D pose; Twist2D twist; double accel_m_s2; };

class IDynamicsModel {
 public:
  virtual ~IDynamicsModel() = default;
  virtual VehicleState step(const VehicleState& state,
                            double steer_rad, double accel_m_s2, double dt_s) const = 0;
};

class ICollisionChecker {
 public:
  virtual ~ICollisionChecker() = default;
  virtual bool intersects(const Polygon2D& a, const Polygon2D& b) const = 0;
  virtual double min_distance(const Polygon2D& a, const Polygon2D& b) const = 0;
};
}
```

**Build flag**: `MOSAIC_BUILD_NATIVE=ON/OFF`. Python selects native implementation when available.

## 6. TypeScript / Convex Contracts

### 6.1 Convex Data Model (App State)

- `scenarios`: name, description, config JSON, schema_version, createdAt.
- `runs`: scenarioId, seed, status (`queued|running|completed|failed`), mode (`local|daytona`), startedAt, endedAt, gitSha.
- `telemetry_chunks`: runId, tStart, tEnd, payload (downsampled frames), sequence.
- `metrics`: runId, metric key/values, summary.
- `artifacts`: runId, type (`report|log|config`), url/blob ref.

### 6.2 Convex Functions (planned)

- `scenarios.create/get/list/update`
- `runs.create/start/updateStatus/appendTelemetry/finalize`
- `metrics.record/getByRun`
- `artifacts.register/getByRun`

### 6.3 Frontend Contract

TypeScript types mirror `schemas/` payloads (generated or manually synced in v1). UI renders:
- scenario editor (JSON form)
- run timeline (ego, tracks, predictions, risk)
- safety status and fallback reason
- metric summary charts/tables

## 7. Daytona / Revyl / Sentry Contracts

### 7.1 Daytona
- Input: git ref, scenario config path/blob, seed, run id, Convex endpoint/token.
- Output: exit code + uploaded metrics/telemetry/artifacts.
- Job command (planned): `python -m mosaic_eval.run_experiment --config ... --run-id ... --upload`

### 7.2 Revyl
- E2E flows: create scenario -> start local-simulated run -> view telemetry -> view metrics.
- Runs against web app + Convex dev deployment; uses deterministic fixture scenario.

### 7.3 Sentry
- Python: init in runner only when `SENTRY_DSN` set; tags include run/scenario/module.
- Web: init in app entry; capture UI/runtime errors and Convex call failures.
- No PII; no secrets in events.

## 8. Test Contracts

- Unit tests per module validate interface behavior and math invariants.
- Integration tests validate `sim -> sensor -> perception -> fusion -> tracking -> world model -> prediction -> planning -> control`.
- Determinism test: same config+seed => identical metrics hash.
- Safety test: forced sensor dropout/stale data triggers fallback.
- Schema test: sample payloads validate against `schemas/`.

## 9. Implementation Order (Dependency-Aware)

1. `mosaic_common` types + schemas + RNG/clock.
2. `mosaic_sim` deterministic world + simple agent scripts.
3. Sensor models + perception baselines.
4. Fusion + tracking + state estimation.
5. World model + memory + occlusion.
6. Prediction + uncertainty + risk.
7. Decision + planning + control.
8. Safety monitor + fallback.
9. Evaluation + Convex/web integration + Daytona/Revyl/Sentry wiring.

## 10. Binding Amendments (Day 1)

### 10.1 Learned Model Interfaces (PyTorch Optional)

PyTorch is reserved for learned perception/prediction behind interfaces that share contracts with the classical baselines:

```python
class LearnedDetectionModel(Protocol):
    modality: str
    def load(self, checkpoint_path: str) -> None: ...
    def detect(self, frame: SensorFrame) -> DetectionSet: ...   # same contract as PerceptionModule

class LearnedPredictor(Protocol):
    def load(self, checkpoint_path: str) -> None: ...
    def predict(self, world: WorldModelSnapshot, horizon_s: float) -> PredictionSet: ...  # same as Predictor
```

Default configuration uses classical baselines only; PyTorch is never imported on the baseline path. Learned models must be evaluated against baselines on the same suite.

### 10.2 Heterogeneous Sensor Contracts

Every `SensorFrame` carries: `sensor_id`, `modality`, `mount_pose` (sensor->world transform), `timestamp_s` (independent), `noise_model` (covariance), `degraded` flag, and `measurements` in sensor frame. Fusion aligns to a common `world_enu` frame using `mount_pose`, gates by per-sensor Mahalanobis distance, and excludes degraded/failed sensors.

### 10.3 Temporal Memory Toggle

`ScenarioConfig.memory_enabled: bool` controls temporal memory in world-model experiments. Both modes share identical seeds and sensor inputs for controlled ablation.

### 10.4 Independent Safety Monitor

`SafetyMonitor` is instantiated separately from the planner and receives `SafetyContext` (sensor health, tracker diagnostics, staleness, ego state, plan/command validity). It can override any command via `SafetyDecision(override_command, level, reason_codes)`. The planner cannot mutate safety state.

### 10.5 Diagnostics Contract

Every module returns a `Diagnostics` structure (or populates one on its output): `module_name`, `latency_ms`, `counts`, `warnings`, `health` (`OK|DEGRADED|FAILED`), `numeric_metrics`. Diagnostics are aggregated per tick in run logs.

### 10.6 Ground-Truth Isolation Boundary

Type-level: `GroundTruthState` is defined in `mosaic_common` but only `mosaic_sim` (world + sensor models) and `mosaic_eval` import it. Runtime: the vertical-slice runner passes only `SensorFrame`s into perception/tracking; a guard asserts no `GroundTruthState` instance crosses into those modules (enforced by test `tests/integration/test_ground_truth_isolation.py`).
