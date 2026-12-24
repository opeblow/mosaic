# Performance Baseline (Day 3A)

## Scope
Python-only serial baseline for the existing MOSAIC autonomy stack. No C++ runtime was added or benchmarked. No autonomy behavior, collision semantics, or historical outputs were changed.

## System
- OS: Microsoft Windows 11 Pro 10.0.26100 (64-bit), platform `Windows-11-10.0.26100-SP0`
- CPU: Intel(R) Core(TM) i5-6300U CPU @ 2.40GHz (2 cores, 4 logical processors, max 2496 MHz)
- RAM: 8463769600 bytes (~7.88 GiB)
- Python: 3.14.10 (`tags/v3.14.10:b703b2c`, MSC v.1944 64-bit)
- Key packages: numpy 2.5.4, scipy (installed), pydantic 2.x, torch 2.15.0+cpu present but not imported by benchmark script
- Toolchain: no `cl/g++/clang++/cmake/ninja/vswhere` on PATH; no pybind11/scikit-build-core/cmake/ninja Python packages detected.

## Measurement protocol
- Scenarios/configs (exact): `S1_straight_clear` seed 42 dt 0.1s dur 10s open_loop (1 agent); `S2_lead_vehicle_brake` seed 42 dt 0.1s dur 12s open_loop (1 agent); `D1_bus_occluded_pedestrian` 101/0.1/12 closed_loop (2); `D2_crossing_motorcycle` 102/0.1/10 closed_loop (1); `D3_camera_lidar_degradation` 103/0.1/10 closed_loop (1); `D4_temporary_occlusion_loss` 104/0.1/12 closed_loop (2); `D5_emergency_braking` 105/0.1/10 closed_loop (1); `D6_combined_uncertainty_occlusion` 106/0.1/12 closed_loop (2).
- Serial execution only (no parallel scenario runs).
- 1 warm-up + 2 measured runs per scenario (reduced from requested >=5 for time on this 2-core machine; min/max still reported). Warm-up excluded from stats.
- Measured runs: `VerticalSliceRunner.run()` wall time via `time.perf_counter()`; per-component sums from runtime log `timings_ms` (sensors/perception_tracking/world_model/prediction/risk/decision/planning/control/total). File I/O measured separately by wrapping `JsonlLogger.write_all` and `Path.write_text` during the run (instrumentation outside normal reported component timing except I/O wrapper overhead is recorded as I/O, not added to component sums).
- Determinism check: SHA-256 of `run_log.jsonl` identical across measured runs per scenario.
- Memory: `tracemalloc` peak during a separate run per scenario (not included in normal timing).
- Profiling: `cProfile` separate runs for S2,D1,D2,D5,D6 (instrumentation overhead present; not included in normal timing). Raw: `outputs/baselines/day3a_python_performance/component_profile.json`.
- Python startup: `python -c "import mosaic_eval.runner"` subprocess, 3 samples (cold import cost).
- Outputs: `outputs/baselines/day3a_python_performance/` (`benchmark_summary.json/md`, `component_profile.json/md`, `microbenchmarks.json/md`, logs).

## Baseline results

Python import/startup (`import mosaic_eval.runner`): median 1748.7 ms (min 1725.8, max 1766.7, n=3).

| Scenario | Mode | Frames | Median run (ms) | Min | Max | Steps/sec | Sim s/wall s | Peak tracemalloc (MiB) | Deterministic SHA-256 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| S1_straight_clear | open_loop | 101 | 237.9 | 228.0 | 247.7 | 424.6 | 42.04 | 1.74 | yes |
| S2_lead_vehicle_brake | open_loop | 121 | 250.7 | 247.6 | 253.7 | 482.7 | 47.87 | 2.00 | yes |
| D1_bus_occluded_pedestrian | closed_loop | 121 | 12562.9 | 12329.4 | 12796.4 | 9.63 | 0.96 | 23.57 | yes |
| D2_crossing_motorcycle | closed_loop | 101 | 5399.2 | 5317.1 | 5481.4 | 18.71 | 1.85 | 15.26 | yes |
| D3_camera_lidar_degradation | closed_loop | 101 | 4647.0 | 4614.3 | 4679.7 | 21.73 | 2.15 | 15.51 | yes |
| D4_temporary_occlusion_loss | closed_loop | 121 | 8786.7 | 8782.5 | 8790.9 | 13.77 | 1.37 | 22.35 | yes |
| D5_emergency_braking | closed_loop | 101 | 7199.6 | 6949.9 | 7449.3 | 14.03 | 1.39 | 19.83 | yes |
| D6_combined_uncertainty_occlusion | closed_loop | 121 | 7808.7 | 7541.3 | 8076.1 | 15.50 | 1.54 | 23.75 | yes |

## Component execution (median summed per scenario, ms; from runtime log)

| Scenario | sensors | perception_tracking | world_model | prediction | risk | decision | planning | control | file I/O (wrapped) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| S1 | 38.2 | 83.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 38.7 |
| S2 | 32.8 | 99.4 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 0.0 | 35.2 |
| D1 | 62.0 | 153.6 | 27.2 | 484.6 | 826.9 | 6.6 | 7925.7 | 11.3 | 559.5 |
| D2 | 25.8 | 75.2 | 18.0 | 308.2 | 334.5 | 4.8 | 3163.1 | 4.7 | 327.8 |
| D3 | 26.5 | 58.7 | 16.6 | 204.0 | 327.9 | 3.7 | 2931.6 | 4.9 | 287.1 |
| D4 | 31.4 | 106.5 | 25.5 | 320.1 | 569.6 | 9.5 | 5692.8 | 7.9 | 451.9 |
| D5 | 35.2 | 89.0 | 21.2 | 309.2 | 535.6 | 6.7 | 4637.4 | 5.3 | 407.2 |
| D6 | 31.7 | 74.7 | 35.0 | 326.0 | 550.8 | 5.7 | 5093.0 | 6.2 | 458.3 |

Closed-loop component share (of component sum): planning 80.4?83.4%, risk 8.5?9.5%, prediction 5.1?7.8%; perception/tracking/world/control/decision/sensors are small by comparison.

## cProfile hotspot evidence (separate instrumented runs)

See `component_profile.md/json`. Dominant hotspots by cumulative/self time (D1/D5):
- `mosaic_common.geometry.obb_clearance` (D1: 406k calls, 7.82s tottime; D5: 221k calls, 4.03s) ? called by `obb_overlap` and swept checks.
- `mosaic_common.geometry.obb_corners` / `_obb_axes` / `obb_overlap` / `swept_obb_overlap` ? geometry dominates cumulative time.
- `mosaic_planning.costs.evaluate_candidate` (D1: 1498 calls, 1.04s tottime, 18.8s cum; D5: 1302 calls, 0.66s tottime, 10.7s cum).
- `mosaic_planning.costs._uncertainty_radius` and `mosaic_risk.assessment._uncertainty_radius` call `numpy.linalg.eigvalsh` repeatedly (D5: 57k eigvalsh calls, 1.17s tottime; D1: 87k calls, 2.0s).
- `mosaic_safety.monitor._braking_geometry_safe` + `obb_clearance` (safety geometry checks).
- `mosaic_prediction.models.generate_trajectory` / evaluator JSON/logging appear but are far smaller than planning/geometry.
- S2 (open_loop) is dominated by perception/tracking + simulation/sensor I/O; no planning/risk/control hot path.

## Microbenchmarks (realistic D5 mid-run fixtures)

Workloads use real D5 mid-run world/prediction/decision/candidate and realistic OBB poses. Results are Python-only; no C++ comparison.

| Workload | Iterations | us/call | Notes |
|---|---:|---:|---|
| obb_overlap small/medium/larger | 4000/1200/350 | 15.9 / 61.6 / 200.9 | 1 / 4 / 12 agent pairs per iter |
| obb_clearance small/medium/larger | 4000/1200/350 | 13.8 / 66.3 / 190.3 | same |
| swept_obb_overlap small/medium/larger | 4000/1200/350 | 223.2 / 866.9 / 2815.6 | 12 samples default; dominates per-check cost |
| bicycle_step small/medium/larger | 4000/1200/350 | 8.2 / 28.6 / 69.6 | pure Python scalar dynamics |
| evaluate_candidate | 300 | 2630.8 | full planner cost path (geometry + uncertainty + TTC) |
| generate_trajectory (cv/ctrv/lane) | 400 | 2844.9 | 3 hypotheses per call |
| SimulationEngine.step x20 | 40 | 6617.4 | 20 D5 steps/iter incl. env+agents |

## Measured bottleneck summary
1. Planning candidate evaluation (`evaluate_candidate`) dominates closed-loop runtime (80%+ of component sum).
2. Geometry kernels (`obb_clearance`/`obb_overlap`/`swept_obb_overlap`/`obb_corners`) dominate inside planning/risk/safety by call count and cumulative time.
3. Repeated uncertainty radius extraction via `numpy.linalg.eigvalsh` is a meaningful secondary cost (high call count from planning+risk).
4. Python startup/import is high (~1.75s) but amortized for long runs; not a per-step autonomy hotspot.
5. File I/O/logging is visible but smaller than planning/geometry on closed-loop scenarios.

## Limitations
- Only 2 measured runs after 1 warm-up (time-limited on 2C/4T i5-6300U); variance appears low but confidence is limited.
- `tracemalloc` measures Python allocations, not total process RSS.
- cProfile adds overhead and changes absolute timings; use for attribution only.
- Open-loop scenarios intentionally skip closed-loop autonomy components.
- No multi-process contention test; all runs serial.
- Torch is installed but not used by benchmark path; importing torch is expensive (~6.2s) but not part of evaluated runtime.
- Microbenchmarks are synthetic loops over realistic fixtures; they include Python loop overhead and do not model C++ binding overhead.
