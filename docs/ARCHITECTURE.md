# MOSAIC Architecture

## 1. Purpose

This document defines the complete architecture for MOSAIC: a lightweight, deterministic, CPU-first autonomous-driving research prototype. It specifies subsystem boundaries, data flow, runtime modes, and integration points so implementation can proceed in parallel against stable contracts.

## 2. Architecture Principles

- **Modular monolith for autonomy logic**: separate modules with explicit interfaces, single process by default for local CPU development.
- **Deterministic simulation**: fixed timestep, seeded randomness, reproducible scenario configs.
- **Separation of state domains**: `GroundTruthState` != `SensorObservation` != `EstimatedState` != `PredictedState`.
- **Uncertainty-first**: every estimated/predicted object carries uncertainty metadata.
- **Baseline-first**: measurable classical baselines before learned components.
- **Integration discipline**: Convex/Daytona/Revyl/Sentry used for real product workflows (config, telemetry, remote runs, testing, diagnostics), not decorative integrations.

## 3. High-Level Component Diagram

```mermaid
flowchart LR
    subgraph Authoring[Authoring & Application Layer]
        UI[TypeScript Web App\nScenario Builder / Run Viewer]
        CVX[Convex Backend\nScenarios, Runs, Telemetry, Metrics]
    end

    subgraph Exec[Execution Layer]
        LOCAL[Local Runner\nPython CLI]
        DAY[Daytona Workspace/Job\nIsolated sim execution]
    end

    subgraph Core[MOSAIC Autonomy Core]
        SIM[Simulation & Environment\nGround Truth World]
        SENS[Sensor Models\nCamera/Lidar/Radar-like]
        PERC[Perception\nDetection/Measurement Extraction]
        FUSE[Multi-Sensor Fusion]
        TRACK[Object Tracking]
        WORLD[Persistent World Model\nTemporal Memory + Occlusion]
        PRED[Behavior Prediction\n+ Uncertainty]
        RISK[Risk Assessment]
        PLAN[Decision & Motion Planning]
        CTRL[Vehicle Control]
        SAFE[Safety Monitor & Fallback]
        EVAL[Experiment Evaluation]
    end

    subgraph Native[Optional C++ Performance Core]
        CPP[cpp/mosaic_sim_core\nDynamics, Geometry, Collision, Fast Raycast]
    end

    UI <--> CVX
    UI -->|start run| CVX
    CVX -->|local run config| LOCAL
    CVX -->|remote run request| DAY
    DAY -->|status/metrics/artifacts| CVX
    LOCAL -->|status/metrics/artifacts| CVX

    SIM --> SENS --> PERC --> FUSE --> TRACK --> WORLD --> PRED --> RISK --> PLAN --> CTRL
    CTRL --> SIM
    SAFE --> PLAN
    SAFE --> CTRL
    SAFE --> SIM
    WORLD --> SAFE
    PRED --> SAFE
    SIM --> EVAL
    TRACK --> EVAL
    PRED --> EVAL
    PLAN --> EVAL
    CPP <--> SIM
    CPP <--> CTRL
```

## 4. Runtime Modes

### 4.1 Local Development (Default, CPU-only)
- Python runs simulation loop and all autonomy modules.
- C++ core is optional; Python reference implementations used if C++ not built.
- Convex stores scenario/run metadata and telemetry (can be pointed to dev deployment).
- Frontend reads Convex state and displays timeline/metrics.

### 4.2 Remote Experiment (Daytona)
- Daytona job receives a scenario config + seed + git revision.
- Runs headless Python evaluation/simulation.
- Uploads metrics, summary, and sampled telemetry to Convex (or artifact store referenced by Convex).
- Used for repeatable experiments and heavier batch sweeps.

### 4.3 CI / Test Mode
- Python unit/integration tests run locally/CI.
- C++ tests run when toolchain available.
- Revyl executes end-to-end UI flows against a running web+Convex dev environment.
- Sentry captures runtime exceptions (disabled or DSN-less in unit tests).

## 5. Subsystem Responsibilities (Summary)

| # | Subsystem | Primary Responsibility | Inputs | Outputs |
|---|---|---|---|---|
| 1 | Simulation & Environment | Deterministic world step, agent motion, ground truth | Scenario config, control command | `GroundTruthState`, events |
| 2 | Sensor Modelling | Generate noisy/occluded sensor observations | Ground truth, sensor config, RNG | `SensorFrame` (camera/lidar/radar) |
| 3 | Perception | Convert raw sensor frames to detections/measurements | `SensorFrame` | `DetectionSet` |
| 4 | Multi-Sensor Fusion | Associate and fuse detections across sensors | `DetectionSet`s, sync time | `FusedMeasurementSet` |
| 5 | Detection & Tracking | Maintain identities and filtered states over time | Fused measurements, prior tracks | `TrackSet` |
| 6 | State Estimation | Estimate kinematic state and covariance | Measurements, motion model | `StateEstimate` per track |
| 7 | Persistent World Model | Canonical world representation for consumers | Tracks, map/context, time | `WorldModelSnapshot` |
| 8 | Temporal Scene Memory | Retain recently unseen objects with decay | Track history, occlusion status | Memory entries / ghost objects |
| 9 | Occlusion Reasoning | Infer visibility/occlusion and confidence decay | Ray/geometry checks, detections | Occlusion flags, visibility prob |
| 10 | Behaviour Prediction | Predict future trajectories/intents | World model history | `PredictionSet` |
| 11 | Uncertainty Estimation | Quantify state/prediction/planning uncertainty | Covariances, residuals, NIS | Uncertainty metrics |
| 12 | Risk Assessment | Compute collision/time-gap risk | Ego plan, predictions | `RiskAssessment` |
| 13 | Decision-Making | Select maneuver/policy under constraints | World model, risk, rules | `BehaviorDecision` |
| 14 | Motion Planning | Generate feasible safe trajectory | Decision, map, predictions | `Trajectory` |
| 15 | Vehicle Control | Track trajectory and output actuation | Trajectory, ego state | `ControlCommand` |
| 16 | Safety Monitoring & Fallback | Detect unsafe/invalid states; override | All key module outputs/health | `SafetyStatus`, fallback command |
| 17 | Evaluation & Benchmarking | Compute metrics and compare baselines | Logs, GT, estimates, plans | `ExperimentReport` |

## 6. End-to-End Data Flow

```mermaid
sequenceDiagram
    autonumber
    participant C as Convex/UI
    participant R as Runner (Local/Daytona)
    participant S as Sim+Sensors
    participant P as Perception/Fusion/Tracking
    participant W as World Model/Memory
    participant Pr as Prediction/Risk/Planning
    participant K as Control/Safety
    participant E as Eval

    C->>R: Start run (scenario_id, seed, config_hash)
    R->>S: Initialize scenario (fixed dt, seed)
    loop Every tick (dt)
        S->>P: SensorFrames + timestamps
        P->>P: Detect -> Fuse -> Track
        P->>W: TrackSet
        W->>W: Update memory + occlusion reasoning
        W->>Pr: WorldModelSnapshot
        Pr->>Pr: Predict -> Assess risk -> Choose decision -> Plan trajectory
        Pr->>K: Trajectory + RiskAssessment
        K->>K: Safety checks + control compute (fallback if needed)
        K->>S: ControlCommand
        S->>S: Step dynamics/world
        R->>C: Telemetry batch (state, tracks, risk, safety)
    end
    R->>E: Full run log (GT + estimates + actions)
    E->>C: Metrics/report artifact
```

## 7. Data Contracts (Canonical)

All cross-module payloads are versioned, timestamped, and use SI units (m, m/s, m/s^2, rad, s). Coordinates are in a deterministic world frame (`ENU`: x east, y north, yaw CCW from +x) unless a sensor frame is explicitly declared.

### 7.1 Core Envelopes

```json
{
  "schema_version": "1.0.0",
  "run_id": "uuid",
  "frame_id": 142,
  "timestamp_s": 7.1,
  "source": "tracking",
  "coordinate_frame": "world_enu"
}
```

### 7.2 Key Message Types

- `ScenarioConfig`: map, agents, ego, sensors, seed, timestep, horizon, evaluation options.
- `GroundTruthObject`: id, class, pose, twist, accel, shape, visible flag (sim-only).
- `GroundTruthState`: all objects + ego + signals + sim metadata (never consumed by perception as input except simulation/sensor internals).
- `SensorFrame`: sensor_id, modality, mount pose, raw measurements, measurement noise params.
- `Detection`: sensor_id, time, position/bearing-range, size, class prob, detection confidence, covariance.
- `Track`: track_id, class, state mean, covariance, velocity, yaw, age, hits, misses, occlusion state.
- `WorldModelSnapshot`: ego state, active tracks, occluded-memory objects, map constraints, timestamp.
- `Prediction`: track_id, mode probabilities, trajectory hypotheses, per-step covariance/confidence.
- `RiskAssessment`: TTC, min distance, collision probability, risk level, contributing objects.
- `Trajectory`: ordered poses/velocities/accelerations with timestamps and validity envelope.
- `ControlCommand`: steering, accel/brake, jerk limits flags, source (planner/fallback).
- `SafetyStatus`: ODD OK, sensor health, tracker health, planner health, fallback level, reason codes.

Canonical JSON schemas live in `schemas/` (source of truth for Python/TS; C++ uses compatible structs and JSON serialization).

## 8. Python / C++ / TypeScript / Convex Boundaries

### 8.1 Python (Autonomy & Evaluation)
- Owns perception, fusion, tracking, world model, prediction, planning, safety logic, evaluation.
- Owns scenario orchestration and experiment CLI.
- Provides reference implementations for all algorithms.

### 8.2 C++ (Performance-Critical, Optional but Real)
- `SimCore`: fixed-step world stepping, agent kinematic updates, deterministic RNG bridge.
- `Dynamics`: bicycle-model propagation and control application.
- `Geometry`: raycasting, polygon/AABB checks, distance queries, collision checks.
- `Bindings`: pybind11 module `mosaic_core_native` (planned) exposing deterministic functions.
- Python falls back to pure-Python equivalents when native module is unavailable (same interface, same tests).

### 8.3 TypeScript (Web)
- No autonomy logic. Only visualization, scenario editing, run control, and result inspection.
- Consumes Convex data and typed API payloads generated from schemas/contracts.

### 8.4 Convex (Application Backend)
- Stores user-facing application state: scenarios, runs, telemetry chunks, metrics, reports.
- Handles run lifecycle and realtime UI updates.
- Does **not** run the simulation loop; it coordinates and records.

## 9. Integration Architecture

```mermaid
flowchart TB
    subgraph Web[TypeScript App]
        UI[UI]
        SENTRYFE[Sentry Browser SDK]
    end
    subgraph Backend[Convex]
        SC[scenarios table]
        RU[runs table]
        TE[telemetry chunks]
        ME[metrics/reports]
        ACT[actions/mutations]
    end
    subgraph Runner[Python Runner]
        SIMRUN[Simulation/Experiment]
        SENTRYPY[Sentry Python SDK]
        UP[Convex client uploader]
    end
    subgraph Remote[Daytona]
        JOB[Isolated Job Runner]
    end
    subgraph QA[Revyl]
        E2E[E2E UI Tests]
    end

    UI <--> ACT
    ACT <--> SC
    ACT <--> RU
    ACT <--> TE
    ACT <--> ME
    UI -->|request remote run| ACT
    ACT -->|start job| JOB
    JOB --> SIMRUN
    SIMRUN --> UP --> ACT
    SIMRUN --> SENTRYPY
    UI --> SENTRYFE
    E2E --> UI
```

## 10. Observability and Safety

- **Sentry**: frontend errors, Python runner exceptions, run failure tags (`run_id`, `scenario_id`, `git_sha`).
- **Structured logs**: JSONL per run with frame index and module timings.
- **Safety monitor**: hard gate before command emission; can force fallback trajectory/stop.
- **Fail-closed policy**: invalid planner output, stale world model, or sensor timeout => controlled deceleration / stop.

## 11. Hardware Feasibility (CPU-first)

- 2D simulation, fixed timestep (10-20 Hz), small agent counts (<= 20) for local runs.
- No 3D rendering; optional lightweight 2D canvas in web.
- Python baseline algorithms (KF, Hungarian, simple trajectory rollouts) run on CPU.
- PyTorch limited to optional small models; default path uses classical/NumPy-compatible implementations.
- C++ optional acceleration for geometry/dynamics hotspots.

## 12. Key Risks and Mitigations

- **Interface drift**: mitigate with `schemas/` as contract source + validation tests.
- **Hidden coupling to ground truth**: enforce type separation and runtime assertions.
- **Nondeterminism**: single RNG seed, fixed dt, deterministic ordering.
- **Over-scope for 3 days**: implement vertical slice first (sim -> track -> plan -> control -> eval).
- **C++ build friction on Windows**: Python reference path mandatory; C++ behind feature flag.
- **False safety claims**: explicit documentation and UI labels ("simulation only").

## 13. Deliverable for Next Phase

Implementation may begin only after:
1. Schema files created for core messages.
2. Module interfaces stubbed.
3. Baseline scenario + deterministic sim loop passing tests.
4. Evaluation metrics runnable on baseline.

## 14. Additional Architectural Requirements (Day 1 Amendment)

These requirements refine the approved design and are binding for all implementation.

1. **PyTorch role & learned interfaces.** PyTorch is reserved for optional learned perception (e.g. image->detection) and learned prediction (e.g. trajectory/intent regression) models behind extensible `LearnedDetectionModel` / `LearnedPredictor` interfaces. These consume the same normalized `SensorFrame`/`WorldModelSnapshot` inputs and emit the same `DetectionSet`/`PredictionSet` contracts as baselines. Classical deterministic methods remain the default and mandatory path; a learned model is never introduced where a classical method is more appropriate, and every learned model must be compared against the classical baseline in `EXPERIMENT_PROTOCOL.md`. PyTorch is an optional dependency; the core must run without it.
2. **Heterogeneous fusion.** Fusion must handle sensors with different noise covariance, coordinate frames, timestamps, and independent failure/degradation modes. Per-sensor transforms to a common frame, per-sensor health flags, and time-buffered alignment are mandatory interfaces (implemented in full in Day 2; sensor models in Day 1 already emit distinct timestamps, frames, covariances, and `degraded` status).
3. **Controlled temporal memory.** Temporal memory must be togglable (`memory_enabled: bool`) so memory-enabled vs memory-disabled runs are directly comparable under identical seeds/configs. Memory objects are explicitly flagged `source="memory"`.
4. **Independent safety monitor.** The safety monitor is a separate module that never trusts the planner: it receives raw health/timestamp/state evidence, runs independent feasibility checks, and can override any planned command with a fallback (`docs/SYSTEM_DESIGN.md` §4.16).
5. **Measurable outputs & diagnostics.** Every algorithm emits structured diagnostics (counts, residuals, latencies, health flags, uncertainty) alongside its output payload; all are logged per tick for evaluation.
6. **Ground-truth isolation.** `GroundTruthState` may be produced only by simulation/scenario generation and consumed only by simulation internals (sensor modelling) and evaluation. A runtime boundary enforces that perception, tracking, prediction, and planning receive no ground-truth reference; tests assert this isolation.
