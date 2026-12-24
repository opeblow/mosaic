# MOSAIC Implementation Plan

## 1. Objective

Deliver a working, testable MOSAIC vertical slice in three days on a Windows 11 CPU-only laptop, then expand to the full subsystem set. The plan prioritizes deterministic simulation, measurable baselines, and real integrations.

## 2. Environment Assumptions (Current)

- OS: Windows 11
- Python: 3.14.10 available (target project runtime 3.11+; prefer 3.11/3.12 venv for dependency stability)
- Node/npm: v26.13.0 / 11.20.0
- C++ toolchain: not detected (`g++`/`cmake` absent in PATH)
- GPU: none required/assumed

## 3. Dependency and Installation Plan

### 3.1 Python (Required)

Create isolated venv and install minimal CPU dependencies.

```powershell
py -3.12 -m venv .venv   # fallback: python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install numpy scipy pydantic pytest pytest-cov ruff mypy loguru rich pyyaml
pip install matplotlib pandas
pip install sentry-sdk
# Optional (only if needed, CPU): torch --index-url https://download.pytorch.org/whl/cpu
```

**Notes**
- Avoid heavy sim/ML packages.
- PyTorch is optional; baseline algorithms must not depend on it.
- Pin versions in `pyproject.toml` during implementation.

### 3.2 C++ (Optional, Phase 2)

Needed only for native acceleration module.

```powershell
# Install (one-time): Visual Studio Build Tools (C++), CMake, Ninja
cmake -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build
ctest --test-dir cpp/build --output-on-failure
```

**Fallback**: use pure-Python reference implementations (mandatory path).

### 3.3 Web / Convex (Required for app layer)

```powershell
npm create vite@latest web -- --template react-ts   # or manual scaffold
cd web
npm install
npm install convex @sentry/react
npx convex dev
```

### 3.4 Daytona (Remote runs)

- Install Daytona CLI and authenticate.
- Add a job template that checks out repo, installs Python deps, runs experiment.
- Store Convex endpoint/token as Daytona secrets.

### 3.5 Revyl (E2E)

- Install/configure Revyl per project account.
- Point to local/staging web URL.
- Add flows for scenario creation, run start, telemetry view, metrics view.

### 3.6 Sentry

- Create Sentry projects (web, python-runner) or one project with tags.
- Configure DSNs via env vars: `SENTRY_DSN_PYTHON`, `VITE_SENTRY_DSN`.
- Disable in tests by default.

## 4. Integration Plan (Real Usage)

| Integration | Real use | When |
|---|---|---|
| Convex | Scenario CRUD, run lifecycle, telemetry chunks, metrics storage, realtime UI | Day 2-3 |
| Daytona | Isolated headless experiment execution and batch sweeps | Day 3+ (after local runner works) |
| Revyl | E2E tests for web workflows | Day 3+ (after UI flows exist) |
| Sentry | Exception capture in runner and web app with run tags | Day 2 |

No integration is considered "done" until it performs a real workflow in the system.

## 5. Testing and Evaluation Strategy

### 5.1 Test Layers

- **Schema/contract tests**: JSON payloads validate against `schemas/`.
- **Unit tests (Python)**: math/utilities, sensor models, KF, association, prediction, risk, control, safety.
- **C++ unit tests**: dynamics step, collision/geometry, deterministic behavior (when built).
- **Integration tests**: full tick loop `sim -> sensors -> perception -> fusion -> tracking -> world model -> prediction -> planning -> control -> safety`.
- **Determinism tests**: same config+seed => identical output hash/metrics.
- **Regression tests**: baseline scenario metrics within tolerance.
- **Web tests**: component tests + Revyl E2E flows.

### 5.2 Evaluation Metrics (Baseline)

- Tracking: ID switches, track purity proxy, missed/false tracks, RMSE.
- Prediction: ADE/FDE at 1s/2s/3s horizons.
- Safety: min TTC, min distance, collision count, fallback count.
- Comfort: max/mean longitudinal jerk.
- Performance: mean/P95 tick runtime on CPU.

### 5.3 Baselines for Comparison

- Tracking: nearest-neighbor + CV-KF (baseline) vs no-tracking raw detections.
- Prediction: constant velocity vs stationary.
- Planning: reactive brake-only vs sampled trajectory planner.
- Control: PID+pure pursuit vs naive waypoint follower.

## 6. Hardware Feasibility Analysis

### 6.1 Constraints
- Limited RAM, no dedicated GPU, Windows 11 laptop.

### 6.2 Feasibility Decisions
- **2D top-down simulation** (no 3D assets/physics engine).
- **Small scenarios**: <= 20 agents, <= 200 lidar rays, 10 Hz tick.
- **No mandatory deep learning**: classical baselines default.
- **Batch telemetry downsampling** for UI (not every internal value).
- **Headless mode** for experiments; UI optional.
- **C++ optional**: compile only hotspot kernels if toolchain installed.

### 6.3 Expected Local Budget (Target)
- Sim+baseline autonomy: < 50 ms/tick average on CPU for small scenario.
- Memory: < 500 MB for typical run.
- Artifact logs: JSONL with sampling/compression for long runs.

If budgets are exceeded: reduce agent count/rays/horizon, disable optional visualizations, run batches in Daytona.

## 7. Integration Risks

| Risk | Impact | Mitigation |
|---|---|---|
| Python 3.14 package compatibility | Install/runtime failures | Use Python 3.11/3.12 venv; pin deps; CI matrix |
| No C++ toolchain on Windows | Native core unavailable | Pure-Python reference path required; C++ feature-flagged |
| Interface drift across Python/TS/C++ | Integration bugs | JSON schemas as source of truth; contract tests |
| Nondeterminism leaks | Unreproducible experiments | Central seeded RNG, fixed dt, stable sort/order |
| Convex telemetry volume | Slow UI/high storage | Downsample, chunk, store summaries + sampled frames |
| Daytona environment mismatch | Remote run failures | pinned deps, lockfile, explicit job command |
| Revyl flakiness | False E2E failures | deterministic fixtures, stable selectors, retry policy |
| Sentry noise/misconfig | Missing or noisy diagnostics | env-gated init, tags, sampling, scrub PII |
| Over-scoped autonomy claims | Credibility/safety risk | explicit simulation-only labels and docs |

## 8. Three-Day Initial Implementation Roadmap

### Day 1 — Contracts, Sim, Baseline Perception/Tracking (Vertical Slice Foundation)

**Goal**: deterministic simulation + sensor observations + baseline tracking running locally.

Deliverables:
- `schemas/` for ScenarioConfig, SensorFrame, Detection, Track, ControlCommand, SafetyStatus.
- `mosaic_common` types/loaders/RNG/clock.
- `mosaic_sim` 2D world, ego/agent kinematics, scenario loader, fixed-step runner.
- Camera/lidar sensor models (noise + FOV + simple occlusion).
- Perception normalization + CV-KF tracker (Hungarian/NN).
- Unit tests + one integration test (`sim -> track`).
- CLI: run scenario and emit JSONL log.

Exit criteria:
- Same seed/config produces identical log hash.
- Track IDs stable on simple overtaking scenario.

### Day 2 — World Model, Prediction, Planning/Control, Safety, Eval

**Goal**: closed-loop autonomous behavior with safety fallback and metrics.

Deliverables:
- World model snapshot + temporal memory + occlusion flags.
- CV multi-step predictor + uncertainty metrics.
- Rule-based decision + sampled trajectory planner + PID/pure pursuit control.
- Safety monitor (stale sensor/tracker loss/planner invalid => decel/stop).
- Evaluator with baseline metrics and report JSON/Markdown.
- Sentry instrumentation in Python runner.
- Convex schema/functions for scenarios/runs/metrics (minimal).

Exit criteria:
- Closed-loop run completes without collision in baseline scenario.
- Forced sensor dropout triggers fallback and is recorded in report.

### Day 3 — App Integration, Remote Run, E2E, Hardening

**Goal**: visible end-to-end product workflow with real integrations.

Deliverables:
- TypeScript web app: scenario list/editor, run view, timeline, metrics panel.
- Convex realtime telemetry ingestion/display (downsampled).
- Daytona job script for headless experiment run.
- Revyl E2E flow for core UI path.
- CI/dev scripts, lint/type/test commands documented.
- C++ scaffold compiled if toolchain available; otherwise documented fallback.

Exit criteria:
- User can configure scenario in UI, run locally, see telemetry + metrics.
- Remote Daytona run uploads result to Convex.
- Revyl flow passes on deterministic fixture.
- Sentry captures an intentional test error in dev.

## 9. Definition of Done (Initial Prototype)

- All required docs present and consistent.
- Schemas and interfaces implemented for core modules.
- Deterministic closed-loop baseline works on CPU.
- Metrics generated and stored.
- Safety fallback demonstrably triggers.
- Convex/Daytona/Revyl/Sentry each used for a real, documented workflow.
- No unsubstantiated real-world safety claims.

## 10. Day 3A — Performance Baseline & C++ Readiness (completed design phase)
- Day 2.2 approved; closed-loop collision-free baseline preserved in `outputs/baselines/day22_false_braking_v2/`.
- Added `scripts/benchmark_day3a.py` and serial Python-only results in `outputs/baselines/day3a_python_performance/`.
- Docs: `docs/PERFORMANCE_BASELINE.md`, `docs/CPP_TOOLCHAIN_READINESS.md`, `docs/NATIVE_ACCELERATION_DESIGN.md`.
- Measured hot path: planning candidate evaluation (80%+ closed-loop component time) and OBB geometry/SAT kernels (1.07M–1.97M calls/run); secondary: repeated 2x2 covariance eigenvalue calls via NumPy.
- Top 3 C++ first targets: (1) geometry/collision kernel, (2) batch candidate evaluation core, (3) uncertainty-radius helper; high-level policy/prediction/world model stay in Python.
- Toolchain audit: Windows 11 / Python 3.14.10 MSVC v.1944; no `cl/cmake/ninja/vswhere/pybind11`; no installs performed; Python remains complete reference/fallback.
- Day 3B (completed): C++17 + pybind11 `mosaic_native` built and verified against Python across D1-D6; see `docs/CPP_IMPLEMENTATION.md`, `docs/NATIVE_EQUIVALENCE.md`, `docs/NATIVE_BENCHMARK_RESULTS.md`.

## 11. Day 3C - Convex Backend Integration (completed locally)
- 7-table Convex schema and validated functions in `convex/schema.ts`, `convex/experiments.ts`; stdlib-only Python client `python/mosaic_common/convex_client.py`; optional CLI flags in `python/mosaic_eval/run_experiment.py`.
- Verified against a real local anonymous Convex deployment (D1-D6 real CLI metrics + artifact references persisted/retrieved, idempotent duplicates, backend-unavailable fallback); see `docs/CONVEX_INTEGRATION.md`.
- Cloud deployment/auth remains pending user credentials and explicit approval.

## 12. Day 3D - Observability and Experiment Reliability (SDK verified, remote delivery pending)
- Optional official Sentry SDK integration (`python/mosaic_common/observability.py`, `sentry-sdk>=2.0,<4.0` in `pyproject.toml` obs extra); DSN validation via `sentry_sdk.utils.Dsn`, `before_send` redaction, safe `ObservabilityContext` tags/extra, `stderr` JSON operational logs.
- Explicit experiment lifecycle (`python/mosaic_eval/lifecycle.py`) with `pending`, `running`, `completed`, `failed`, `interrupted`; Convex status unions and terminal guards updated in `convex/schema.ts`, `convex/experiments.ts`, `python/mosaic_common/convex_client.py`.
- CLI signal handling (`SIGINT`/`SIGTERM`) records `interrupted` and returns exit 130; unexpected exceptions capture once via Sentry and record failure in Convex.
- Tests: `tests/python/test_observability.py`, `tests/python/test_experiment_lifecycle.py`, `tests/python/test_run_experiment_observability.py`, expanded `tests/python/test_convex_integration.py`; docs: `docs/OBSERVABILITY.md`, `docs/EXPERIMENT_RELIABILITY.md`.
- Verified: pytest 87 passed / 2 skipped, Ruff clean, tsc clean, CTest 1/1, live local Convex interrupted-state verification, D1-D6 CLI metrics identical to Day 2.2 protected baseline.
- Not verified: remote Sentry delivery (no valid `SENTRY_DSN`); automatic `SIGKILL`/power-loss recovery not implemented.

## 13. Day 3E - Daytona remote execution (adapter + fake-transport verified; real remote pending)
- Official Daytona v2 Python SDK docs audited (`https://www.daytona.com/llms.txt`, Python SDK config/filesystem/process/types, limits, pricing); v2 namespace, `Resources` fixed-shape fields, absolute sandbox paths, `process.run` timeout rounds, `SystemMetrics`, limits and pricing recorded in `docs/DAYTONA_INTEGRATION.md`.
- Optional adapter `python/mosaic_eval/daytona_runner.py` (`DaytonaRunConfig`, `DaytonaTransport` Protocol, `SdkDaytonaTransport`, injectable transport, allowlisted upload, remote declared-dependency install, artifact download, `finally` delete, no credential leakage); official Daytona v2 SDK pinned to `2.19.0`; CLI `--runner {local,daytona}` default `local`; `experiment_configs.host` optionally records `executionProvider`/`sandboxId`.
- Tests `tests/python/test_daytona_runner.py` (6 fake-transport tests); docs `docs/DAYTONA_INTEGRATION.md`, `docs/REMOTE_EXECUTION_ARCHITECTURE.md`.
- Verified 2026-12-24: full pytest `96 passed, 3 skipped`; Daytona fake-transport tests `6 passed`; Ruff clean; Convex `tsc --noEmit` clean; CTest `1/1`. Native parity tests for all configured D1-D6/S1-S2 scenarios are included in pytest. Local execution behavior and protected outputs were not modified.
- Not verified: `daytona` SDK installed, real sandbox creation/execution/artifact retrieval, native C++ build inside Daytona, real cost. Blocked by missing `DAYTONA_API_KEY`/`DAYTONA_JWT_TOKEN`/`DAYTONA_PROJECT_ID` and SDK not installed.
