# MOSAIC Experiment Protocol

## 1. Purpose

This protocol defines how MOSAIC experiments are configured, executed, measured, and reported. It ensures reproducibility, fair baseline comparison, and honest interpretation of simulation results.

## 2. Experiment Principles

- **Reproducible**: same code + config + seed => same outputs.
- **Measurable**: every claim backed by logged metrics.
- **Comparable**: baselines run under identical scenarios and budgets.
- **Safe-by-construction (sim-only)**: safety behavior is evaluated in simulation only.
- **No truth leakage**: autonomy stack consumes observations/estimates, not ground truth.

## 3. Experiment Types

1. **Unit/Module Validation**: verifies a single subsystem (e.g., KF update, TTC computation).
2. **Integration Scenario Run**: closed-loop run on one scenario.
3. **Baseline Comparison**: multiple algorithms on same scenario suite.
4. **Robustness/Stress Test**: occlusion, sensor dropout, dense traffic, noise sweeps.
5. **Regression Benchmark**: fixed suite run on each change to detect metric regressions.

## 4. Scenario Suite (Initial)

| ID | Name | Purpose | Key Conditions |
|---|---|---|---|
| S1 | straight_clear | sanity baseline | no occlusion, light traffic |
| S2 | lead_vehicle_brake | longitudinal safety | lead decelerates abruptly |
| S3 | occluded_pedestrian_proxy | memory/occlusion | object hidden behind obstacle |
| S4 | intersection_crossing | prediction/risk | crossing agent with yield requirement |
| S5 | dense_multi_agent | tracking robustness | 10-20 agents, clutter |
| S6 | sensor_dropout | fallback safety | camera/lidar timeout mid-run |

All scenarios are 2D, CPU-light, fixed timestep (`dt=0.1s` default), duration 10-30s.

## 5. Configuration and Versioning

Each run records:

- `scenario_id`, `scenario_version`
- `config_hash` (canonical JSON hash)
- `seed`
- `git_sha`
- `module_versions` / schema versions
- `runner_mode` (`local` or `daytona`)
- `platform` (OS, Python version, CPU info)

Configs live in `configs/scenarios/*.yaml` and are validated against `schemas/scenario.schema.json`.

## 6. Execution Procedure

### 6.1 Pre-Run Checklist

- Clean working tree or record git SHA + diff status.
- Dependencies installed; tests pass for touched modules.
- Scenario schema validation passes.
- Output directory/run ID allocated.

### 6.2 Run Command (planned)

```powershell
python -m mosaic_eval.run_experiment `
  --config configs/scenarios/S2_lead_vehicle_brake.yaml `
  --seed 42 `
  --mode local `
  --out artifacts/runs/
```

### 6.3 Runtime Loop (per tick)

1. Sim steps ground truth.
2. Sensors generate observations.
3. Perception/fusion/tracking updates estimates.
4. World model/memory/occlusion updates snapshot.
5. Prediction/risk/planning/control produces command.
6. Safety monitor validates/overrides.
7. Command applied; telemetry/log row written.

### 6.4 Post-Run

- Compute metrics.
- Store report (JSON + Markdown summary).
- Upload summary/metrics to Convex.
- Tag Sentry events with `run_id`.

## 7. Metrics

### 7.1 Tracking / State Estimation

- **Position RMSE** (m): per track and mean.
- **ID switches** (count).
- **Track completeness** (% of GT lifetime covered).
- **False tracks / missed tracks** (count).
- **NIS consistency** (% within chi-square bounds).

### 7.2 Prediction

- **ADE@H** / **FDE@H** (m) for H = 1s, 2s, 3s.
- **Miss rate** (% FDE above threshold).
- **Mode accuracy** (for scripted maneuvers, if labeled).

### 7.3 Planning / Control / Safety

- **Collision count** (must be 0 in baseline safety scenarios).
- **Min TTC** (s).
- **Min distance** (m).
- **Lane/road boundary violations** (count).
- **Fallback activations** (count, level, reason).
- **Goal completion** (% / success flag).

### 7.4 Comfort / Efficiency

- **Mean / max acceleration** (m/s^2).
- **Mean / max jerk** (m/s^3).
- **Travel time / average speed**.

### 7.5 Runtime (CPU Feasibility)

- **Mean / P95 tick time** (ms).
- **Peak memory** (MB, if measured).
- **Realtime factor** (sim time / wall time).

## 8. Baselines and Ablations

### 8.1 Required Baselines

- **Tracking**: CV-KF + NN association (baseline).
- **Prediction**: constant velocity.
- **Planning**: rule-based speed planner with collision check.
- **Control**: PID + pure pursuit.
- **Memory**: off vs on (ablation for occlusion scenarios).

### 8.2 Ablation Studies

- Remove temporal memory (S3 should degrade).
- Remove occlusion reasoning (false disappearance / unsafe behavior risk increases).
- Remove uncertainty-aware risk scaling (more aggressive plans).
- Disable fusion (single-sensor degradation).

## 9. Acceptance Criteria (Initial)

### Determinism
- 3 repeated runs (same config/seed) produce identical metric summary hash.

### Safety (Simulation)
- S2: no collision; fallback or safe deceleration engaged.
- S6: sensor dropout triggers `DEGRADED` or `EMERGENCY_STOP` within timeout threshold.

### Tracking
- S1: stable tracks, no ID switches for primary interacting agents.
- S5: ID switches below agreed baseline threshold (to be set after first baseline measurement).

### Prediction
- CV baseline ADE/FDE reported for all moving-agent scenarios; no missing metrics.

### Runtime
- S1-S4 run within CPU budget on local laptop (target < 50 ms/tick mean).

## 10. Reporting Format

Each run produces:

- `report.json` (machine-readable metrics)
- `report.md` (human summary)
- `run_log.jsonl` (sampled/full events)
- `config.resolved.json` (exact config used)

Minimum report fields:
- run metadata (IDs, seed, git SHA, mode)
- scenario description
- metric table
- baseline comparison table
- failures/fallbacks
- known limitations
- pass/fail against acceptance criteria

## 11. Failure Handling

- If a run fails, record exception, last tick, module states, and Sentry event ID.
- Mark run `failed` in Convex; do not discard partial logs.
- Flaky/non-deterministic result => block benchmark claims until resolved.

## 12. Interpretation Rules

- Report absolute numbers and deltas vs baseline.
- Do not average away safety-critical failures.
- Do not claim generalization beyond tested scenarios.
- Do not claim real-world safety, legality, or production readiness.
- Any learned model result must include baseline comparison and compute cost.

## 13. Initial Benchmark Matrix (Day 3)

| Scenario | Seeds | Modes | Baselines | Required |
|---|---:|---|---|---:|
| S1 straight_clear | 5 | local | tracker+CV+planner | yes |
| S2 lead_vehicle_brake | 5 | local | planner vs reactive brake | yes |
| S3 occluded_pedestrian_proxy | 5 | local | memory on/off | yes |
| S6 sensor_dropout | 5 | local/daytona | fallback on/off (test only) | yes |

Total initial runs: 20-40 (CPU-feasible). Increase only after baseline stability.

## Collision semantics (Day 2.1 / Day 2.2)
- `collision_count` is geometry-aware (`collision_aabb`): yaw-aware OBB overlap plus swept pose sampling between frames (12 samples between frames since Day 2.2).
- Historical Day 1/Day 2 evidence used a center-distance proxy; those outputs remain preserved under `outputs/historical/` and are not overwritten. Day 2.1 geometry-aware baseline is preserved under `outputs/baselines/geometry_aware_v1/`; Day 2.2 avoidance results are under `outputs/baselines/day22_collision_avoidance_v2/`.
- `min_predicted_separation_m` is risk/prediction separation (can be 0 without a geometry collision); `min_ego_gt_clearance_m` is geometry clearance (0 means overlap).
- Distinct collision metrics: `collision_count` (event count), `collision_frames` (frames with >=1 event), `collision_episodes` (contiguous collision-frame groups), `first_collision_time_s`, `min_center_distance_m` (reference-point distance), `min_ego_gt_clearance_m` (OBB clearance), `geometry_near_miss_frames` (positive clearance < 2.0m on non-collision frames). Overlapping geometry is never counted as a near miss.
- Ego and agent dimensions are parameterized and validated in `EgoConfig`/`AgentConfig`; sim/metrics/planning/risk/safety share `mosaic_common.geometry` OBB helpers.
- S2 remains an open-loop baseline (`autonomy.mode=open_loop`, zero command, no active planner/controller/safety); its geometry collisions are inherent to that unmodified baseline and are documented, not hidden by weakening the detector.
- Day 2.2 false-braking investigation is versioned under `outputs/baselines/day22_false_braking_v2/` with `comparison.json` against `outputs/baselines/day22_collision_avoidance_v2/`. Interventions are classified using ground-truth clearance and closing TTC into genuine collision risk, conservative threshold, uncertain predictions/sensor degradation, missing/invalid trajectory, tracking instability, and planner/controller disagreement; only confident non-dangerous cases are labeled suspected false, others remain uncertain.
