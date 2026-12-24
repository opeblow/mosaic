# MOSAIC Full-System Integration Audit

Audit date: 2026-12-24  
Repository: `C:\Users\USER\Documents\mosaic`  
Scope: source and contract review, one controlled local D1 run, installed native extension, test suite, local Convex availability, Sentry instrumentation, and Daytona fake transport. No frontend work, cloud deployment, external service call, or historical output modification was performed.

## 1. Executive summary

**Day 4A update (2026-12-24):** The AUD-001 and AUD-002 findings below describe the original audit state and were resolved in source with local regression verification. See Sections 13-15 and `docs/REMEDIATION_DAY4A.md` for current status. A live Convex backend remains unavailable.

The **local closed-loop autonomous pipeline is genuinely connected** from scenario loading through simulation, synthetic sensors, perception, fusion, tracking, world model, prediction, risk, decision, planning, control, safety override, simulation dynamics, evaluation, and artifact generation. A controlled local D1 run completed with native extension available and `execution_mode=native`; the output is in `outputs/audits/full_system_integration_controlled_D1/`.

At the time of the original audit, the repository was **not ready to make native/Python comparative evaluation claims or rely on Convex terminal-state integrity** until two high-severity contract defects were fixed:

1. `--native-mode` is metadata only. It does not configure `TrajectoryPlanner`; `python` can still execute native code, and `native` does not fail when native code is unavailable or falls back after an error.
2. Convex `publishMetrics` rejects `failed` experiments but does not reject `interrupted`; a late metrics mutation can change an interrupted experiment to `completed`.

The Day 4A local suite passes. Convex could not be live-verified because no local listener was running. Daytona remains fake-transport verified only. Sentry instrumentation is locally verified; remote Sentry delivery is not.

## 2. Audit scope and environment

- Python 3.14.10, pytest 9.2.0, Windows.
- `mosaic_native` imports from the workspace build and reports version `0.1.0`.
- Local Convex port 3210: no listener. Convex integration tests therefore skipped the live-backend case.
- Daytona credentials: absent; no sandbox was created.
- Sentry: no valid `SENTRY_DSN` was established in this audit; no network event was sent.
- Protected historical and baseline outputs were not written or regenerated. The controlled run used a new path under `outputs/audits/`.

## 3. Repository and subsystem inventory

The machine-readable matrix at `outputs/audits/full_system_integration_matrix.json` lists subsystem files, contracts, consumers, tests, status, and limitations. The source layout contains the Python packages `mosaic_common`, `mosaic_sim`, `mosaic_perception`, `mosaic_fusion`, `mosaic_tracking`, `mosaic_world_model`, `mosaic_prediction`, `mosaic_risk`, `mosaic_planning`, `mosaic_control`, `mosaic_safety`, and `mosaic_eval`; C++ headers/sources/bindings under `cpp/`; Convex schema/functions under `convex/`; scenario YAML under `configs/scenarios/`; JSON contracts under `schemas/`; and tests under `tests/python/` and `tests/integration/`.

| Area | Implementation and public boundary | Downstream use / evidence | Status and limits |
|---|---|---|---|
| Shared types/config | `python/mosaic_common/{types,config,geometry,clock,rng}.py`; Pydantic models including `ScenarioConfig`, `GroundTruthState`, `SensorFrame`, `DetectionSet`, `TrackSet`, `WorldState`, `PredictionSet`, `RiskAssessment`, `Decision`, `Plan`, `ControlCommand`, `SafetyVerdict`, `ExperimentReport` | All Python modules; `tests/python/test_common.py` and subsystem tests | VERIFIED LOCALLY. Units and frame names are explicit in many models; JSON schemas are separately maintained and C++ mirrors are hand-authored, so drift remains possible. |
| Simulation/environment | `python/mosaic_sim/{engine,environment,dynamics}.py`; `SimulationEngine.reset/get_state/step` | Produces ground truth; consumes the applied `ControlCommand`; `tests/python/test_sim.py`, integration test | VERIFIED END-TO-END in controlled D1. Deterministic 2D scripted agents, not a high-fidelity vehicle simulator. |
| Sensor models | `python/mosaic_sim/sensors.py`; `SensorSuite.observe` and camera/LiDAR synthetic models | Ground truth -> timestamped sensor frames -> perception; `tests/python/test_sensors.py` | VERIFIED END-TO-END. These are synthetic range/bearing observation models, not camera image/CV or physical LiDAR. Class labels are copied from simulated object class, so the observation model has an oracle semantic class channel. |
| Perception | `python/mosaic_perception/{base,pipeline}.py`; `DetectionPipeline.process` | Sensor frames -> `DetectionSet` -> fusion; `tests/python/test_perception_tracking.py` | VERIFIED LOCALLY. Baseline normalization/projection from synthetic observations, not trained or image-based perception. |
| Fusion | `python/mosaic_fusion/fusion.py`; `HeterogeneousFusionBaseline.fuse` | DetectionSet -> fused DetectionSet -> tracker; `tests/python/test_perception_tracking.py` | VERIFIED LOCALLY. Covariance-gated cluster fusion; covariance inversion errors are skipped for association, while singular covariance during fusion add is not separately caught. Configurable gate is constructor-level. |
| Tracking/state estimation | `python/mosaic_tracking/{tracker,association,kalman}.py`; `MultiObjectTracker.update/get_tracks` | Fused detections -> CV-KF/Hungarian tracks -> world model/evaluator; unit and integration tests | VERIFIED END-TO-END. Missed updates coast tracks; tracker receives fixed scenario `dt_s`, while sensor frame timestamps can differ. |
| World model, memory, occlusion | `python/mosaic_world_model/{world_model,object_state,memory,occlusion}.py`; `WorldModel.update` | TrackSet + sensor frames + ego odometry -> `WorldState` -> prediction/risk; tests in `test_day2_hardening.py`, integration suite | VERIFIED END-TO-END. Tracks carry estimated state; memory is based on track freshness/occlusion logic and static obstacles. It is not a learned scene representation. |
| Prediction/uncertainty | `python/mosaic_prediction/{models,uncertainty,evaluation,learned}.py`; `PredictionEngine.predict` | WorldState -> predicted trajectories/covariance -> risk/planner; native parity and integration tests | VERIFIED END-TO-END for CV/CTRV/lane-following baselines. `learned.py` is not selected by `PredictionEngine`; learned prediction is NOT IMPLEMENTED as an integrated runtime mode. |
| Risk and decisions | `python/mosaic_risk/{assessment,decision}.py`; `RiskAssessor.assess`, `DecisionStateMachine.step` | Prediction and WorldState -> risk -> behavior/target speed -> planner/controller; scenario tests | VERIFIED END-TO-END. Risk outputs feed decisions and planner inputs. Decision hysteresis is stateful per runner. |
| Planning | `python/mosaic_planning/{costs,trajectory}.py`; `TrajectoryPlanner.plan` | WorldState + PredictionSet + Decision -> Plan -> controller/safety; `test_native_parity.py` and integration | VERIFIED END-TO-END. Native path can run; CLI mode control defect below. |
| Control | `python/mosaic_control/{controller,pid,pure_pursuit}.py`; `VehicleController.compute` | Decision + selected plan + ego odometry -> proposed ControlCommand | VERIFIED END-TO-END in controlled D1. Selected planned path is passed to pure pursuit; speed target is capped by decision. |
| Safety | `python/mosaic_safety/{monitor,fallback}.py`; `SafetyMonitor.evaluate` | Proposed command/plan/risk/world/sensor health -> SafetyVerdict and applied command | VERIFIED END-TO-END. Runner replaces the proposed command with verdict command, then simulation consumes it on the next step. Fail-closed tests exist. |
| Evaluation/artifacts | `python/mosaic_eval/{metrics,runner}.py`; `EvalAccumulator`, `VerticalSliceRunner.run` | Ground truth + tracks for scoring; writes JSONL, metadata, reports | VERIFIED END-TO-END. Evaluation intentionally consumes GT. Logs include GT and must be treated as evaluation artifacts, not autonomy inputs. |
| Native C++ | `cpp/{include/mosaic,src,tests}`, `python/mosaic_common/native.py` | pybind batch planning kernel called by `TrajectoryPlanner`; CTest + `test_native_parity.py` | VERIFIED LOCALLY and exercised in controlled D1. Python fallback exists. Explicit required/disabled CLI mode is broken (see defect register). |
| Convex | `convex/schema.ts`, `convex/experiments.ts`, `python/mosaic_common/convex_client.py` | Register/config/status/artifact/metrics/failure mutations and reads | IMPLEMENTED BUT NOT LIVE-VERIFIED IN THIS AUDIT. Live integration test skipped because no local backend. Terminal race defect found. |
| Sentry/structured events | `python/mosaic_common/observability.py`, CLI lifecycle in `run_experiment.py` | Safe stderr JSON events; best-effort exception capture | VERIFIED LOCALLY for instrumentation and no-DSN inert behavior. Remote delivery not verified. Sentry captures unexpected exceptions, while normal lifecycle events are stderr/Convex rather than Sentry events. |
| Daytona | `python/mosaic_eval/daytona_runner.py`, optional SDK `daytona==2.19.0` | Upload allowlist, install declared project, execute, download/hash artifacts, delete sandbox; `test_daytona_runner.py` | VERIFIED WITH MOCK TRANSPORT. No real SDK install/sandbox/metrics/Convex delivery/native compilation. |

## 4. Actual end-to-end data flow

```mermaid
flowchart TD
  A[CLI: load and validate ScenarioConfig] --> B[SimulationEngine: GroundTruthState]
  B --> C[SensorSuite: synthetic SensorFrame list]
  C --> D[DetectionPipeline: DetectionSet]
  D --> E[HeterogeneousFusionBaseline: fused DetectionSet]
  E --> F[MultiObjectTracker: TrackSet]
  F --> G[WorldModel + memory: WorldState]
  G --> H[PredictionEngine: PredictionSet]
  H --> I[RiskAssessor: RiskAssessment]
  I --> J[DecisionStateMachine: Decision]
  G --> K[TrajectoryPlanner: Plan]
  H --> K
  J --> K
  J --> L[VehicleController: proposed ControlCommand]
  K --> L
  L --> M[SafetyMonitor: SafetyVerdict / applied command]
  M --> B
  B --> N[EvalAccumulator: GT vs tracks and predictions]
  F --> N
  N --> O[JSONL, metadata, report]
  O --> P[ExperimentRecorder -> Convex when configured]
  A --> Q[Lifecycle + stderr structured events / optional Sentry exception capture]
  A -. optional runner .-> R[Daytona sandbox adapter]
  R -. report downloaded locally .-> O
```

The actual implementation is in `VerticalSliceRunner._process_frame`: sensor observations are made from the current `GroundTruthState`; perception, fusion, tracking, world model, prediction, risk, decision, planner, controller, and safety follow in that order. The applied safety command is stored as `_last_command`; `SimulationEngine.step` consumes it on the following tick. The one-step command/application ordering is real and logged as proposed/applied command.

## 5. Interface, coordinate, and temporal findings

- Positions are meters in `world_enu`; yaw/angles are radians; velocities are m/s and accelerations m/s². Sensor raw observations are range/bearing relative to sensor mount; perception projects them into world XY. OBB dimensions are length/width in meters.
- A scenario clock provides `frame_id`, `timestamp_s`, and fixed `dt_s`. Track/KF advancement uses scenario `dt_s`. Sensor frames can carry `time_offset_s`, but fusion combines detections without motion-compensating their individual timestamps and stamps fused detections with the set reference timestamp. This is a known asynchronous-sensor approximation, not a fully time-aligned fusion implementation.
- Sensor rate skips produce empty frames with a skip diagnostic; the tracker still updates with fixed `dt_s`. Missing sensor frames are marked failed by perception, while a configured but skipped sensor is not necessarily treated as failed. Downstream risk gets sensor health and world freshness.
- Geometry semantics are shared in `mosaic_common.geometry` for OBB/SAT and swept checks. Simulation collision, evaluator, risk/planner, and safety all use footprint-aware geometry, although swept sample counts differ by context (simulation/planner default 12, safety call uses 8). This is a resolution difference, not different OBB dimensions or coordinate frames.
- `assert_no_ground_truth` is called at autonomy boundaries. It detects direct GroundTruthState and walks lists/tuples/dicts, but does not recursively inspect arbitrary Pydantic model fields. Source-level typed boundaries and call graph show no GT passed into runtime autonomy; the guard itself is not a complete recursive object-graph taint checker.
- Evaluation and run logs intentionally contain GT (`ego_gt`, objects, events) for metrics and analysis. GT-derived memory false-persistence metrics are computed only in evaluation. Synthetic sensors also copy semantic class from GT, so this is a simulated observation assumption rather than a perception result.

## 6. Native/Python findings

- Import check: `native_available() == True`, `native_version() == "0.1.0"`; module loads from `cpp/build/mosaic_native.cp314-win_amd64.pyd`.
- The default `TrajectoryPlanner(use_native=None)` checks availability and calls `evaluate_candidates_native`; it catches `ValueError`/`RuntimeError`, writes a planner diagnostic warning, then runs Python candidate evaluation. Python remains the reference fallback.
- The controlled D1 CLI emitted `execution_mode=native`; it wrote actual report artifacts at the audit path. Existing parity suite covers D1-D6 closed loop and randomized geometry/uncertainty/batch cases; CTest is 1/1.
- **Original AUD-001 finding, resolved in Day 4A:** CLI mode is now wired through `VerticalSliceRunner` into `TrajectoryPlanner`. Python bypasses native; required native fails on absence/call failure; auto fallback carries a reason. Reports and final CLI event record measured planner operation counts and actual execution mode. Controlled runs exercised both modes with the real extension.
- Native benchmarking evidence exists in `docs/NATIVE_BENCHMARK_RESULTS.md`; this audit did not rewrite or regenerate those baselines. CTest does not independently test all pybind trajectory semantics; Python/native parity tests supply that coverage.

## 7. Convex findings

- Schema has experiment/config/scenario/status/metrics/artifact/error tables; functions include register/config/status/metrics/failure/artifact mutations and experiment/metrics/list queries plus upload URL action. Python client calls Convex HTTP public query/mutation/action endpoints, computes stable IDs from run ID/scenario/seed/config hash/native-mode, hashes metric payloads and artifact bytes, and uses best-effort retries/timeouts.
- Local persistence is optional. If no URL is configured or backend unavailable, the recorder returns a not-configured/failure result and local artifacts remain. Existing test `test_convex_integration.py` passed 10 tests and skipped the single live-backend test in this audit (`no live Convex backend available`). A historical live local backend verification exists in project notes, but it is not current-audit evidence.
- **Original AUD-002 finding, resolved in Day 4A:** `publishMetrics` now accepts only running experiments and never changes lifecycle state. Explicit completion requires metrics, copies their frame count/duration, and cannot transition from terminal states. `convex-test` covers late publication, idempotent retries, invalid transitions, and competing terminal transitions. No live backend was available for this run.
- Artifact references store SHA-256 and size, but not artifact contents in Convex storage in the current normal recorder path; paths are local relative references. `registerArtifact` treats same kind/path as idempotent without comparing hashes. This is reference persistence, not remote artifact archival.

## 8. Sentry and lifecycle findings

- `init_sentry` is inert if DSN absent/disabled/invalid and catches SDK init exceptions. `capture_exception` catches Sentry failures and returns `None`, so instrumentation does not block experiment execution. `before_send` scrubs sensitive keys and drops breadcrumbs.
- CLI lifecycle transitions pending -> running -> completed/failed/interrupted; SIGINT/SIGTERM raises an interruption and returns 130, then attempts Convex interrupted status. The original `publishMetrics` terminal-state hole was closed in Day 4A (see Section 13).
- Operational lifecycle messages are JSON to stderr. Sentry is used for exceptions, not for every lifecycle event. No outbound event or remote delivery was observed in this audit.

## 9. Daytona findings

- Adapter uses the pinned optional SDK 2.19.0 v2 client surface, explicit resources, allowlisted source/config upload, fixed argv for dependency installation and experiment invocation, bounded `process.run`, stdout/stderr extraction, expected artifact download, report validation, local source/artifact hashes, and sandbox delete in `finally`.
- Fake transport tests passed 6/6. They verify configuration/credential rules, upload filtering, execution and download wiring, cleanup on nonzero/missing-report result, and CLI provider metadata. These are not real remote integration evidence.
- Retry sandbox idempotency is weak: `idempotency_key` includes current milliseconds and PID, so retried CLI invocations create distinct sandboxes even when stable experiment ID is the same. Convex experiment identity remains stable, but remote compute can duplicate.
- Timeout is passed as both SDK caller timeout and server-side `execution_timeout`; interruption relies on process exception/timeout plus `finally` sandbox deletion. There is no separate process handle/status-poll/cancel interface. SDK failure paths are mocked, not exercised against service.
- No pinned Daytona image, no project dependency lockfile, and no remote compiler or native extension build are provided. `pip install .` uses dependency ranges from `pyproject.toml`; source snapshot hash covers allowlisted files only, not the entire repository or untracked state. It is not a full repository revision identity.
- No real remote sandbox, artifacts, remote resource metrics, Convex persistence, or native execution were verified. No credentials were requested.

## 10. Failure and recovery review

| Failure | Observed/implemented response | Finding |
|---|---|---|
| Missing observations | Empty frame/detection path remains typed; sensor health and diagnostics flow to risk/safety; tracker can coast/miss | Graceful path exists; rate-skipped sensor is distinct from failed sensor. |
| Invalid config | Pydantic/config load error escapes before simulation; CLI catches, emits failed event, attempts failure persistence | Fail-fast; no successful report is generated. |
| Tracker/prediction/risk/controller exception | Propagates to CLI exception handler; lifecycle becomes failed; optional Sentry capture is best effort; failure persistence attempted | No continuation with invalid stage output. |
| Planner no valid candidate / unsafe output | Controller can produce empty-path command; safety checks plan validity and returns fallback | Safety override is applied before next simulation step; covered by safety tests. |
| Safety intervention | Verdict command replaces proposed command; both are logged; simulation consumes applied command | Connected end-to-end. |
| Convex unavailable | Recorder returns not persisted/error while local report remains | Graceful local operation; current live backend unavailable. |
| Sentry unavailable | Init/capture exceptions caught; local structured logs remain | Instrumentation failure does not interrupt run. |
| Daytona failure/timeout | Adapter raises on nonzero/missing report; `finally` attempts sandbox deletion | Fake tested; real process cancellation and service failure behavior remain unverified. |
| Interrupted run race | Python lifecycle marks interrupted and Convex failure/status guards generally preserve terminal state | `publishMetrics` can still incorrectly complete it; high severity. |

## 11. Verification commands and results

Commands executed in this audit:

```powershell
python -m pytest -o addopts= --basetemp=.pytest-audit-final --disable-warnings
python -m ruff check .
.\node_modules\.bin\tsc.cmd --noEmit -p convex/tsconfig.json
ctest --test-dir cpp/build --output-on-failure
python -m pytest tests/python/test_convex_integration.py -rs --basetemp=.pytest-audit-convex
python -m mosaic_eval.run_experiment --config configs/scenarios/D1_bus_occluded_pedestrian.yaml --out outputs/audits/full_system_integration_controlled_D1 --runner local --no-convex --native-mode auto
```

Results:

- Full suite: **96 passed, 3 skipped, 1 warning** in 75.49s. The 3 skips are two open-loop native-planner scenario cases and the live Convex case (no backend).
- Ruff: `All checks passed!`
- Convex TypeScript: `tsc --noEmit` exit 0.
- CTest: 1/1 passed.
- Convex focused: 10 passed, 1 skipped because no live Convex backend was available.
- Native import: available, version `0.1.0`.
- Controlled D1 CLI: exit 0, 121 frames, native-availability event label `native`, `collision_count=0`, `safety_interventions=1`, `route_completion=0.829809...`; frame 14 logs an unapproved verdict and applied command source `fallback`. Convex reason `not_configured`. The CLI event label is an availability check, not proof of per-run native calls. These are this controlled run’s actual outputs, not a remote run or new baseline claim.
- Daytona fake adapter: 6 tests passed as part of full suite.
- No protected baseline comparisons were regenerated. Existing parity tests are part of the full suite; D1-D6 parity coverage passed.

The test run emitted a pytest cache warning about a pre-existing Windows cache path collision (`WinError 183`); test execution still completed with exit 0.

## 12. Defect register

| ID | Severity | Evidence | Consequence |
|---|---|---|---|
| AUD-001 | **High; resolved Day 4A** | Runner/planner now enforce mode; real-extension controlled Python/native CLI runs and regressions verify provenance. | Resolved in source and local checks. |
| AUD-002 | **High; resolved Day 4A** | `publishMetrics` only accepts running; completion is explicit and transition-validated; seven Convex function tests pass. | Terminal state is protected in local function tests; live backend not verified. |
| AUD-003 | Medium | Daytona idempotency key at `python/mosaic_eval/daytona_runner.py:382` adds timestamp and PID to stable ID prefix. | Retries can allocate/run duplicate sandboxes and compute, even though Convex stable ID deduplicates experiment records. |
| AUD-004 | Medium | Sensor timestamp offsets are retained at raw detection level but fusion does not compensate position to common time; result is stamped at maximum set timestamp. | Asynchronous sensor timing is approximated; evaluation should not assume timestamp-aligned fusion accuracy beyond this simulator. |
| AUD-005 | Low | `assert_no_ground_truth` recursively walks only list/tuple/dict, not Pydantic model fields. | Guard is not a general taint checker; typed call graph currently maintains separation, but future nested-object leaks may evade it. |
| AUD-006 | Low | Daytona source digest covers uploaded allowlisted files only; no lockfile or pinned image. | Digest identifies uploaded payload subset, not whole repository/revision; environment is not bit-for-bit reproducible. |

## 13. Day 4A remediation status

Both high-severity defects have been corrected and covered by regression tests. The native CLI now enforces Python/native/auto selection and stores measured execution provenance. Convex metric publication is restricted to running experiments; completion is an explicit transition that requires metrics, and terminal transitions are rejected. See `docs/REMEDIATION_DAY4A.md` for the file list and evidence. Synthetic sensor and class-label limitations remain; no perception architecture was changed.

## 14. Outstanding limitations and next steps

1. Keep Daytona retry idempotency, asynchronous sensor compensation, the recursive GT guard, and remote dependency/image pinning as separate follow-up work.
2. Re-run live Convex persistence when a backend is available; Day 4A verified function behavior with `convex-test` only.
3. Continue to treat synthetic observations and GT-derived labels as simulation assumptions, not real perception validation.

## 15. Integration readiness

- **Local D1-D6 autonomous pipeline:** VERIFIED END-TO-END in tests; one controlled D1 CLI run was observed in this audit.
- **Ground-truth isolation:** runtime call graph is separated; evaluation and sensor simulation receive GT by design. Synthetic sensors expose GT-derived class labels. The recursive guard is partial.
- **Safety command override:** VERIFIED END-TO-END; verdict command reaches simulation dynamics.
- **Native code:** Python and native CLI modes were separately exercised with the real local extension; per-run provenance showed 42 Python operations and 42 native operations respectively. See Day 4A evidence.
- **Convex:** IMPLEMENTED; historical local live verification exists; this audit’s live backend check was unavailable. AUD-002 means interrupted terminal integrity is not fully reliable.
- **Sentry:** local instrumentation VERIFIED; remote delivery unverified.
- **Daytona:** VERIFIED WITH MOCK TRANSPORT only; no real execution.

**Final assessment: PARTIALLY INTEGRATED. AUD-001 and AUD-002 are resolved in source and local regression checks.** MOSAIC remains a simulation research prototype; its synthetic observations and GT-derived labels do not validate real-world camera or LiDAR perception.
