# Day 3B Independent Verification & Performance Audit

Audit date: 2026-12-24. Scope: read-only engineering audit of the Day 3B native C++ implementation, Python fallback, equivalence tests, benchmark methodology, and historical baseline integrity. No architecture changes, optimizations, threshold changes, or repairs were made. One new benchmark result directory and this report were created.

## 1. Executive verdict

**PASS WITH LIMITATIONS**

The native extension is real, loads successfully, and is demonstrably executed in both differential tests and benchmarks. Behavioral equivalence on D1–D6 is exact across all reported metrics, with zero collision-classification mismatches across 400 additional randomized OBB pairs and seven boundary configurations. Independently measured speedups confirm the reported order of magnitude (scalar 9.1–53.7x, batch 68.8–72.7x, planning 28.9–36.5x, end-to-end 2.52–2.81x).

Limitations preventing an unconditional PASS:
1. The benchmark harness has **no explicit warmup exclusion**: every timed call, including the first, enters the measured sample set (mitigated by 200 micro / 20 batch samples; first end-to-end run is cold for both paths).
2. `run_log_identical` is `False` for closed-loop scenarios because raw SHA-256 includes timing/latency fields and ~5e-16 `cost_total` summation-order differences; semantic determinism is verified separately by parity tests, not by the benchmark's `deterministic` column.
3. Two parity tests are skipped (open-loop S1/S2), so native planner parity is not exercised on those two scenarios.
4. Day 3B docs `docs/CPP_IMPLEMENTATION.md`, `docs/NATIVE_EQUIVALENCE.md`, and `hackathon.md` state `54 passed, 2 skipped`; actual full pytest result is **65 passed, 2 skipped** (documentation undercount, no behavioral impact).
5. Individual C++ test executables were blocked by Windows WDAC Code Integrity (`{0283AC0F-FFF1-49AE-ADA1-8A933130CAD6}`, events 3077/3033) during development; verification uses the single consolidated `mosaic_core_tests.exe`.

## 2. Native extension verification

- Compiled artifact present: `cpp/build/mosaic_native.cp314-win_amd64.pyd` (plus `.exp`, `.lib`); `cpp/build/mosaic_core_tests.exe`.
- Direct import succeeded via `python/mosaic_common/native.py`:
  - `native_available() == True`, `native_version() == "0.1.0"`, `native_load_error() is None`.
  - `native_module().__file__ == C:\Users\USER\Documents\mosaic\cpp\build\mosaic_native.cp314-win_amd64.pyd`.
  - Exports: `BatchEvalSpec`, `CandidateEvalResult`, `OBB`, `Pose2`, `VehicleDimensions`, `evaluate_candidates_batch`, `obb_clearance`, `obb_corners`, `obb_overlap`, `obb_projected_clearance`, `swept_obb_overlap`, `uncertainty_radius`.
  - Direct call `m.obb_clearance(0,0,0,4.5,2.0,10,0,0,4.5,2.0) == 5.5`; `m.uncertainty_radius(1.2,0.4,2.5,2.0) == 4.0`.
- Loading mechanism (`python/mosaic_common/native.py:31-78`): lazy cached `_load_native()` tries `importlib.import_module("mosaic_native")`, then `MOSAIC_NATIVE_PATH`, then `cpp/build/mosaic_native*.pyd` / `.so` via `importlib.util.spec_from_file_location`; `ImportError`/`OSError` are captured in `_LOAD_ERROR` and exposed via `native_load_error()`.
- Explicit native exercise: `scripts/benchmark_day3b.py:73,104,106,116,118,185` calls `mod.obb_clearance`, `mod.obb_overlap`, `mod.swept_obb_overlap`, `mod.uncertainty_radius`, and `evaluate_candidates_native` (which calls `mod.evaluate_candidates_batch`) directly. `python/mosaic_planning/trajectory.py:134-155` calls `evaluate_candidates_native` when `use_native=True` or auto-enabled.
- No silent native fallback observed: running D1–D6 with `runner.planner.use_native = True` produced **0** `"native evaluation fallback"` warnings in every frame; `tests/python/test_native_parity.py` explicitly asserts no fallback warning on D1–D6.

## 3. Python fallback verification

- `python/mosaic_planning/trajectory.py:113-155`: `use_native=None` auto-selects `native_available()`; `use_native=False` forces unchanged Python `evaluate_candidate`; `use_native=True` calls `evaluate_candidates_native` inside `try/except (ValueError, RuntimeError)`, appends `"native evaluation fallback: ..."` to `diag.warnings`, and re-evaluates via Python `evaluate_candidate`.
- `python/mosaic_common/native.py:90-92,211-213` raises `RuntimeError("mosaic_native extension is not available")` if loading fails; `cpp/src/bindings.cpp` raises `ValueError` for invalid specs — these are distinguishable from successful native execution by `native_available()` / `native_load_error()` and the diagnostic warning string.
- Fallback benchmark path (`scripts/benchmark_day3b.py:103,105,107,117,177-184,219`) calls `mosaic_common.geometry.obb_clearance`, `obb_overlap`, `swept_obb_overlap`, `mosaic_planning.costs._uncertainty_radius`, and `evaluate_candidate` directly; `end_to_end` uses `runner.planner.use_native = False`.
- Failure-mode check (simulated missing native): `evaluate_candidates_native` with monkeypatched `_load_native() -> None` raises `RuntimeError` as expected (verified by inspection and adapter contract).

## 4. Benchmark methodology audit

- Warmup: **not explicitly excluded**. `time_call` (`scripts/benchmark_day3b.py:63-69`) measures all `runs` invocations with `time.perf_counter()`. Microbenchmarks use `max(runs*40,200)=200` samples, batch uses `max(runs*4,20)=20`, end-to-end uses `runs=5`; cold import/startup amortizes across samples, but the first sample is included.
- Repeated measurements: yes — 200 micro, 20 batch, 5 full end-to-end per scenario, alternating Python/native (`one(False)`, `one(True)`).
- Median calculation: `statistics.median` in `stats()` (`:37-46`), correct.
- Equivalent inputs: microbenchmarks use fixed seeded `obb_args`, `pose_args`, `cov` passed to both implementations; batch builds one `BatchEvalSpec` from a captured real frame and runs identical `args` for `py_loop`, `evaluate_candidates_native`, and `build_batch_spec`; end-to-end constructs fresh `VerticalSliceRunner` with identical `config` for both modes.
- Setup/data generation: random data generated once outside timed loops; `capture_frame` is outside batch timing; config load is outside `one()` timer; tempdir creation, runner construction, `run()`, and SHA-256 computation are inside `one()` for both modes equally (conservative, dilutes speedup).
- Boundary overhead: included in native batch timings (`build_batch_spec` inside `evaluate_candidates_native`), and separately measured (median `0.171–0.230 ms`). Python-to-native pybind11 argument conversion for scalar kernels is included in native scalar timings.
- No cached/precomputed results: each `fn()` recomputes from immutable inputs; no memoization in C++ or Python kernels.
- End-to-end includes actual `VerticalSliceRunner.run()` pipeline (simulation→sensors→perception→fusion→tracking→world_model→prediction→risk→decision→planning→control→safety).
- Measured runs ≥5: yes — original 5 end-to-end, 20 batch, 200 micro; independent audit rerun also 5/20/200.

## 5. Original versus independently measured performance

Original: `outputs/baselines/day3b_native_cpp/benchmark_summary.json` / `.md` (5 end-to-end runs).
Independent fresh rerun: `outputs/baselines/day3b_native_cpp_audit/benchmark_summary.json` / `.md` (5 end-to-end runs; originals untouched).

| Metric | Original reported | Independent audit |
|---|---:|---:|
| Scalar kernels (median speedup) | 12.88x / 13.00x / 17.08x / 26.92x | 11.67x / 9.12x / 16.36x / 53.67x |
| Batch evaluator (D1/D5/D6) | 61.13x / 57.19x / 65.48x | 68.78x / 72.39x / 72.69x |
| Planning (D1/D5/D6) | 35.84x / 29.32x / 27.53x | 36.52x / 29.43x / 28.94x |
| End-to-end (D1/D5/D6) | 2.55x / 2.70x / 2.74x | 2.52x / 2.59x / 2.81x |
| S2 (open-loop, planner unused) | 0.96x | 1.05x |

Verdict: all reported speedup bands are independently reproduced within normal machine variance; scalar individual values vary more (9.1–53.7x) due to sub-millisecond timer noise, so the reported "12.9–26.9x" band should be read as approximate for individual microbenchmarks. No evidence of fabricated measurements.

## 6. Numerical equivalence findings

- Configuration: identical world ENU frame (`x_m,y_m,yaw_rad`), vehicle dimensions `(4.5, 2.0)`, `obb_clearance = max(0, max SAT gap)`, `obb_overlap = clearance <= 1e-9`, swept sampling `12` (and `8` in candidate eval), `uncertainty_radius = 2.0 * sqrt(max(lambda_max,0))`.
- Core geometry (`cpp/src/geometry.cpp`, `collision.cpp`, `uncertainty.cpp`) mirrors `python/mosaic_common/geometry.py` and `python/mosaic_planning/costs.py::_uncertainty_radius` including the closed-form 2x2 max eigenvalue.
- Batch evaluation (`cpp/src/trajectory.cpp`) matches `evaluate_candidate`: time-aligned hypotheses, pedestrian margin `3.0` vs `2.5`, swept overlap, TTC `<0.8`, `max_accel > 6.5`, cost weights and fixed iteration order.
- Deterministic audit checks: 7 named boundary cases and 400 randomized OBB pairs gave `0.0` clearance difference and `0` overlap mismatches; swept and zero-uncertainty checks matched. `tests/python/test_native_parity.py` passes 900 randomized OBB + 160 swept/uncertainty + full D1–D6 candidate-by-candidate parity.
- Floating-point differences: only observed in `cost_total` summation order in `run_log.jsonl` (max observed ~5e-16), well below the `1e-6` declared tolerance and never altering decisions. No defect found.

## 7. Boundary-case results

All checked cases matched exactly (clearance diff `0.0`, overlap classification identical): touching (`10` vs `9`), nearly touching (`9.999999`), clearly separated (`12`), 45-degree rotated, perpendicular orientation, tiny `(1e-4)`, large `(1e4)`, zero-velocity swept `True/True`, zero-uncertainty `0.0/0.0`. Candidate cost ties and invalid-input rejection are covered by `test_native_parity.py` (empty spec, NaN covariance, zero-length OBB -> `ValueError`). No collision false negatives observed.

## 8. Test coverage and skipped-test analysis

- CMake configure + build: success (pybind11 3.1.0 found; `ninja: no work to do`).
- CTest: `1/1 mosaic_core_tests Passed`.
- Full pytest: **65 passed, 2 skipped, 0 failed**.
- Ruff: `All checks passed!`.
- Skipped tests: both are parametrizations of `tests/python/test_native_parity.py:131` (`test_scenario_native_planner_parity`) for `S1` and `S2`, skipped `native planner acceleration applies to closed-loop scenarios`. They are skipped because those scenarios are open-loop (planner not invoked), so native planner acceleration does not execute; they do not cover native code. This is intentional and not an unresolved gap — native planner parity is exercised on all six closed-loop D1–D6 scenarios.
- Native-specific paths are genuinely tested (not merely fallback): `test_native_parity.py` forces native mode and asserts absence of fallback warnings.

## 9. Historical baseline integrity

- Directory contents unchanged: `outputs/historical/day2_gate_d`, `day2_1_gate_d21_pre_geometry`, `outputs/baselines/geometry_aware_v1`, `day22_collision_avoidance_v2`, `day22_false_braking_v2`, `day3a_python_performance`, and original `day3b_native_cpp` (2 files: `benchmark_summary.json`, `benchmark_summary.md`).
- File mtime scan of `outputs/` after 2026-12-24 02:00 shows only the two original Day 3B files plus the new `day3b_native_cpp_audit/` directory; no historical file was written.
- Fresh D1–D6 runs (temp dirs, historical outputs untouched) with native vs Python fallback produced **identical metrics on all 12 audited keys**: `collision_count`, `collision_frames`, `collision_episodes`, `min_ego_gt_clearance_m`, `min_separation_m`, `route_completion`, `safety_interventions`, `false_brake_count`, `pos_rmse_m`, `id_switches`, `ade_m`, `fde_m`, `uncertainty_coverage_95`. Zero collision episodes across D1–D6 in both modes.
- Note: exact byte-for-byte equivalence to pre-session historical snapshots was not independently proven (no external reference hashes were available), but no historical file was modified during Day 3B or this audit.

## 10. Known limitations

1. No explicit warmup exclusion in `scripts/benchmark_day3b.py`.
2. Benchmark `deterministic` column reflects raw SHA-256 including timing fields and ~5e-16 `cost_total` rounding; semantic determinism is proven by parity tests instead.
3. S1/S2 native planner parity skipped by design (open-loop).
4. Documentation miscount: three Day 3B docs state `54 passed, 2 skipped`; actual is `65 passed, 2 skipped`.
5. Windows WDAC prevents running individually built C++ test executables; single consolidated `mosaic_core_tests.exe` is used.
6. `pyproject.toml` remains pure-Python; native build is manual via CMake/Ninja + `vcvars64.bat`.

## 11. Final recommendation

**PASS WITH LIMITATIONS — proceed to Day 3C.** Native execution, Python fallback, numerical/behavioral equivalence, benchmark evidence, and historical baseline integrity are substantiated. Before publishing external claims, correct the `54` -> `65` pytest count in the three Day 3B docs, describe scalar microbenchmark speedups as approximate (9–54x observed across independent runs), and avoid describing raw `run_log.jsonl` hashes as identical for closed-loop scenarios. None of these are blockers to engineering correctness.
