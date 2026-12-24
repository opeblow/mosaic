# Experiment Reliability (Day 3D)

## Lifecycle state machine

`python/mosaic_eval/lifecycle.py` defines `ExperimentState(enum.StrEnum)`:

- `pending`, `running`, `completed`, `failed`, `interrupted`.
- Terminal states: `completed`, `failed`, `interrupted`.
- Legal transitions: `pending -> running|failed|interrupted`, `running -> completed|failed|interrupted`, terminal -> none.
- `InvalidStateTransition` subclasses `MosaicError`.
- `ExperimentLifecycle` records each transition (`state`, `stage`, `reason`) in `history` and exposes `is_terminal` and `convex_status()`.

## Convex consistency

- `convex/schema.ts` and `convex/experiments.ts` accept `interrupted` in experiment status, `updateStatus`, `recordFailure`, and `listExperiments`.
- `updateStatus` allows only registered -> running/failed/interrupted and running -> completed/failed/interrupted. Terminal transitions are rejected; an exact duplicate state request is idempotent. Completion requires published metrics and copies `numFrames`/`durationS` from that metric record.
- `publishMetrics` accepts only running experiments, never changes lifecycle state, rejects late metrics after failed/interrupted, and permits only an identical hash replay after completion.
- `recordFailure` accepts only `failed` or `interrupted` and returns `{created: false, reason: "already_terminal"}` when the experiment is terminal.
- `python/mosaic_common/convex_client.py`:
  - `record_experiment()` treats `completed`, `failed`, and `interrupted` as terminal short-circuits via `alreadyTerminal`/`existingStatus`; never overwrites a terminal experiment to `completed`.
  - `record_experiment_failure()` checks current status first, returns `not_registered` or `already_terminal` when appropriate, and supports `status="interrupted"` so signal interruptions are not relabeled `failed`.
  - All Convex calls remain best-effort; logging failures to `stderr` never blocks simulation.
- `tests/python/test_convex_integration.py` includes `FakeConvexBackend` enforcement of terminal guards plus a live-backend-if-available test.

## Signal interruption

`python/mosaic_eval/run_experiment.py` installs `SIGINT`/`SIGTERM` handlers around `VerticalSliceRunner.run()` and restores prior handlers in `finally`.

- On `SIGINT`/`SIGTERM`, the lifecycle moves to `interrupted`, the CLI emits `simulation_interrupted` (warning), records `interrupted` in Convex (when enabled), and returns exit code `130`.
- `SIGKILL` or power loss cannot be detected in-process; automatic recovery of abruptly killed processes is NOT implemented and must not be claimed.

## Verification

- `python -m pytest -q`: 87 passed, 2 skipped (2 intentional open-loop S1/S2 planner-parity skips from Day 3B).
- `python -m ruff check .`: clean.
- `npx tsc --noEmit -p convex/tsconfig.json`: clean.
- `ctest --test-dir cpp/build --output-on-failure`: 1/1 passed.
- Live local Convex backend: registered -> running -> interrupted verified (`mosaic_9936a35ce8becae3657aa4b5`), late failure blocked (`already_terminal`), replay blocked (`alreadyTerminal`).
- D1–D6 CLI regression in a temporary output directory: all 6 exit `0`, emit `simulation_completed`, and `report.json` metrics are identical to the Day 2.2 protected baseline (`outputs/baselines/day22_false_braking_v2/`).
- No protected historical or baseline outputs were modified.

## Day 4A verification

- `convex/experiments.test.ts` verifies seven lifecycle cases with `convex-test`, including terminal races and retries. This is local function-level verification, not a live Convex backend check.
- Native CLI provenance is defined by measured planner operation counts in `report.json` and the final lifecycle event. See `docs/REMEDIATION_DAY4A.md`.
