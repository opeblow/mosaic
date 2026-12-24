# Day 4A high-severity audit remediation

Date: 2026-12-24  
Repository: `C:\Users\USER\Documents\mosaic`

## Outcome

Both audit high-severity defects are resolved in source and covered by local regression checks. No autonomous-system evaluation was started, no scenario was added, and no protected baseline was modified. The perception architecture was not changed.

## Defects and root causes

- **AUD-001, native mode was not enforced.** The CLI previously used the flag for labels/identity while the runner created an auto-selecting planner. That planner could dispatch native work in Python mode and silently fall back after native errors in native mode. Requested mode could therefore disagree with actual work.
- **AUD-002, metrics could complete an interrupted run.** `publishMetrics` inserted metrics and directly changed experiment state to completed. It did not protect all terminal states, and success was not a separate validated lifecycle transition.

## Changes

- Python mode now bypasses native availability checks and native calls. Native mode requires a loadable extension and raises on native call failure. Auto mode retains fallback and records its reason.
- Runner reports separate requested and actual mode, extension loaded/version, native and Python operation counts, and fallback details. The CLI lifecycle event uses measured report provenance. Benchmark run summaries include each run's planner provenance.
- Convex allows registered -> running/failed/interrupted and running -> completed/failed/interrupted only. `publishMetrics` accepts running state only and never changes status; an identical completed metrics replay is idempotent. Explicit completion requires metrics and copies their `numFrames`/`durationS`. Terminal updates are rejected; duplicate exact status requests are idempotent. `recordFailure` accepts only failed/interrupted.
- Audit and subsystem matrix updated. README, native execution, and Convex lifecycle docs now state the relevant contracts. Synthetic sensor and ground-truth-derived label limitations are explicit.

## Exact files modified

- `python/mosaic_common/native.py`
- `python/mosaic_planning/trajectory.py`
- `python/mosaic_eval/runner.py`
- `python/mosaic_eval/run_experiment.py`
- `python/mosaic_common/convex_client.py`
- `scripts/benchmark_day3b.py`
- `convex/experiments.ts`
- `convex/schema.ts`
- `tests/python/test_native_execution_mode.py` (new)
- `tests/python/test_convex_integration.py`
- `convex/experiments.test.ts` (new)
- `vitest.config.mts` (new)
- `package.json`, `package-lock.json` (local Convex function test tooling)
- `docs/FULL_SYSTEM_INTEGRATION_AUDIT.md`
- `outputs/audits/full_system_integration_matrix.json`
- `docs/EXPERIMENT_RELIABILITY.md`
- `docs/CONVEX_INTEGRATION.md`
- `docs/NATIVE_ACCELERATION_DESIGN.md`
- `README.md`
- `docs/REMEDIATION_DAY4A.md` (this report)

## Verification evidence

- Focused Python regression command: `python -m pytest tests/python/test_native_execution_mode.py tests/python/test_convex_integration.py -o addopts= --basetemp=.pytest-day4a-focused --disable-warnings`: **24 passed, 1 skipped**. The skipped case requires a live Convex backend.
- Focused Ruff command over changed Python files: **passed**.
- ` .\node_modules\.bin\tsc.cmd --noEmit -p convex/tsconfig.json`: **passed**.
- `npm.cmd run test:convex`: **7 passed** using `convex-test` local function tests.
- Real local native extension controlled CLI runs, using a short 0.2-second D1 configuration in `outputs/audits/day4a_native_mode/controlled_D1_short.yaml`:
  - Python mode completed with actual mode `python`, extension not loaded, **0 native / 42 Python** planner operations, no fallback.
  - Native mode completed with actual mode `native`, extension `0.1.0` loaded, **42 native / 0 Python** planner operations, no fallback.
  - These short runs validate dispatch/provenance only and are not comparative performance or safety evaluation. Reports are in `outputs/audits/day4a_native_mode/{python,native}/report.json`.
- Full suite: `python -m pytest -o addopts= --basetemp=.pytest-day4a-full --disable-warnings`: **110 passed, 3 skipped, 0 failed** (one pytest cache warning).
- Full Ruff: `python -m ruff check .`: **passed**.
- CTest: `ctest --test-dir cpp/build --output-on-failure`: **1/1 passed**.
- Convex TypeScript: ` .\node_modules\.bin\tsc.cmd --noEmit -p convex/tsconfig.json`: **passed**.

## Convex verification level

`convex-test` exercised the actual Convex mutation functions against its local test database, including publication without completion, rejection after failure/interruption, metrics-required completion, duplicate completion, terminal transition rejection, retry safety, and competing completion/interruption. This verifies function-level transactional behavior in the test harness. No live Convex listener was available on `127.0.0.1:3210`; no real backend push or deployment was performed, so live backend verification is **not claimed**.

## Perception evidence limitation

Sensors produce simulated noisy range/bearing observations. The sensor model carries semantic class labels derived from simulation ground truth. Such labels are not independent camera/LiDAR classifications. Ground truth is used by simulation internals and isolated evaluation instrumentation, but this evaluation cannot establish real-world camera or LiDAR perception accuracy. Future work must independently generate sensor observations and evaluate perception without runtime truth leakage.

## Remaining limits and resolution assessment

AUD-001 and AUD-002 are **genuinely resolved in the implementation and local regression checks**. Live Convex operation remains unverified. Daytona still has mock-transport-only verification. Existing known work on remote retry idempotency, asynchronous sensor compensation, full recursive ground-truth taint checks, and fully pinned remote builds remains outside this remediation. No protected historical output was regenerated or edited.
