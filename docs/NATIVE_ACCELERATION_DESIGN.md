# Native Acceleration Design (Day 3A ? design only, no C++ implementation)

## Decision
Do NOT port autonomy policy, world model, prediction engine, risk/decision logic, or high-level orchestration to C++ in Day 3B. Move only measured, deterministic numerical kernels where call counts and per-call cost justify binding overhead. Python stays the complete reference and fallback implementation; native kernels are optional accelerators validated against Python.

## Measured evidence (see PERFORMANCE_BASELINE.md)
- Closed-loop scenarios spend 80.4?83.4% of component time in `mosaic_planning.costs.evaluate_candidate` / trajectory planning, 8.5?9.5% in risk, 5.1?7.8% in prediction.
- cProfile: `mosaic_common.geometry.obb_clearance`, `obb_corners`, `_obb_axes`, `obb_overlap`, `swept_obb_overlap` dominate cumulative time (D1: ~1.97M geometry calls, 18.8s tottime; D5: ~1.07M calls, 9.5s tottime).
- `numpy.linalg.eigvalsh` is called 57k?87k times/run from uncertainty-radius helpers (~1.2?2.0s tottime on D5/D1).
- Microbenchmarks (Python): `obb_clearance` 13.8?190.3 us/call (1?12 agents); `swept_obb_overlap` 223.2?2815.6 us/call; `evaluate_candidate` 2630.8 us/call; `bicycle_step` 8.2?69.6 us/call.
- Python import/startup ~1.75s; file I/O 35?560 ms/run; perception/tracking/world/control/decision are comparatively small.

## Top 3 C++ candidates first (ranked)
1. **Geometry/collision kernel (`mosaic_common.geometry`)**: `obb_clearance`, `obb_overlap`, `swept_obb_overlap`, `obb_corners`, `_obb_axes`. Highest call count and cumulative time; pure floating-point/SAT math with no external dependencies; straightforward byte-for-byte parity within tolerance; largest speedup potential. First target.
2. **Candidate evaluation inner loop (`mosaic_planning.costs.evaluate_candidate` core collision/clearance/TTC accumulation)**: dominated by calls into kernel #1 plus simple loops over candidate states and hypotheses. Expose a native batch evaluator that receives flat arrays of candidate states, world objects, and predicted trajectories; keep cost weights, decision policy, and candidate generation in Python. Second target (depends on #1).
3. **Uncertainty radius helper (`_uncertainty_radius` in `mosaic_planning.costs` and `mosaic_risk.assessment`)**: repeated 2x2 covariance eigenvalue computation; can first be optimized in pure Python via closed-form symmetric 2x2 eigenvalues (avoiding `numpy.linalg.eigvalsh` dispatch overhead), then moved into the native kernel if profiling still justifies it. Third target.

Deferred / kept in Python: dynamics (`bicycle_step`) is small relative to geometry; sensor suite, perception, fusion, tracking, world model/memory, prediction model interfaces/hypotheses, risk/decision state machine, safety monitor policy, evaluation/metrics, logging, and orchestration. `generate_trajectory` aggregate cost is modest; if accelerated later, keep prediction model selection and probability weights in Python.

## C++ interface proposal (C++17, pybind11)
Core value types (plain structs, no hidden allocation):
- `VehicleState { double x_m, y_m, yaw_rad, speed_m_s, accel_m_s2, steer_rad; }`
- `VehicleDimensions { double length_m, width_m, wheelbase_m; }`
- `AgentState { std::string id; double x_m, y_m, yaw_rad, speed_m_s; VehicleDimensions dims; }`
- `OBB { double x_m, y_m, yaw_rad, length_m, width_m; }`
- `CollisionResult { bool overlap; double clearance_m; bool swept_overlap; double min_ttc_s; }`
- `DynamicsParameters { double wheelbase_m, max_accel_m_s2, max_decel_m_s2, max_speed_m_s, max_steer_rad; }`

Abstract interfaces for future extension (not required for first kernels):
- `IDynamicsModel`: `VehicleState step(const VehicleState&, double accel, double steer, double dt, const DynamicsParameters&) const;`
- `IGeometryKernel`: `bool obbOverlap(const OBB&, const OBB&, double tol=1e-9) const; double obbClearance(const OBB&, const OBB&) const; bool sweptObbOverlap(... samples=12) const;`
- `ISpatialIndex`: optional broad-phase candidate pair filter if agent counts grow; must not alter results.

pybind11 boundary design:
- Use buffer protocol / NumPy arrays or `pybind11::array` / `std::vector<double>` flat arrays for batch calls (candidate trajectories, agent states, predicted hypotheses) to avoid thousands of per-object Python?C++ conversions.
- Keep finite checks and explicit `tol`/`samples` arguments matching Python defaults (`tol=1e-9`, `samples=12`).
- Expose one batch function per hotspot plus direct scalar wrappers for parity tests, e.g. `obb_clearance`, `obb_overlap`, `swept_obb_overlap`, `evaluate_candidate_batch`.
- No exceptions across boundary for normal numeric inputs; validate shapes/finiteness and raise clear `ValueError` for invalid inputs; never silently fail closed/open.

## Units, conventions, semantics, determinism
- Units: metres (`x_m`, `y_m`, `length_m`, `width_m`, `wheelbase_m`), metres/second, rad/yaw, seconds (`dt_s`). Pose convention: world ENU fixed frame (`COORDINATE_FRAME = "world_enu"`), yaw counter-clockwise from +X, OBB length along local +X, width along local +Y, corners at `(?l/2, ?w/2)` rotated by yaw then translated.
- Semantics: OBB overlap via SAT with `tol=1e-9`; clearance = maximum positive separating-axis gap (or negative penetration measure consistent with Python reference); swept OBB checks use `samples=12` interpolation; candidate evaluation uses time-aligned hypothesis indexing `i = int(round(t_s / max(hyp.dt_s, 1e-6)))`, 2? uncertainty inflation, swept overlap, 2.0 m planning margin, `min_ttc < 0.8 s`, `max_accel > 6.5 m/s?`, and fail-closed safety checks. Any native implementation must reproduce these semantics exactly.
- Determinism: fixed-order iteration, no unordered parallel reductions without deterministic accumulation, no randomness, no platform-dependent fast-math (`-ffast-math` forbidden), `std::sqrt`/`std::cos`/`std::sin` from `<cmath>`; document permitted tolerance (e.g. `<= 1e-9` for overlap/clearance, `<= 1e-6` for costs) validated by Python reference parity tests.
- Safety: never weaken `SafetyMonitor` fail-closed checks, OBB collision detection, or thresholds. Native extension is opt-in; if unavailable, Python executes unchanged. Approximate/broad-phase collision logic is prohibited unless explicitly justified and tested against exact reference across edge cases.

## Build and packaging integration (planned)
- `CMakeLists.txt` under `cpp/` defines a static `mosaic_core` C++17 library, a `mosaic_native` pybind11 module, and CTest native unit tests.
- Optional scikit-build-core or setuptools command to build the extension when toolchain is present; default `pip install -e .` remains pure Python.
- Native tests (`cpp/tests`) verify geometry functions, swept overlap, uncertainty radius, batch evaluator parity, edge cases; Python tests verify pybind11 module parity and fail-closed behavior.

## Day 3B acceptance criteria (must all pass)
- Identical inputs to Python reference across S1,S2,D1-D6 and generated edge cases; explicit numerical tolerances declared and enforced.
- Edge cases: zero-area/aligned/perpendicular/rotated OBBs, touching within `tol`, overlapping penetration, near-tangent swept paths, missing/invalid/degenerate hypotheses, NaN/inf inputs.
- Collision geometry: no false negatives vs Python reference; any difference must be analyzed, justified, and covered by tests.
- Realistic workloads: run at least S2,D1,D5,D6 through pybind11 path and compare to Python baseline outputs (metrics + key logs).
- Include Python?C++ boundary overhead in speedup measurement (batch calls vs scalar calls); report median/min/max speedup; no speedup claim without measured data.
- Determinism: repeated native runs produce identical results; parity verified on Windows 11 x64 / Python 3.14.10 / MSVC v143.
- Never sacrifice collision correctness; never claim native integration exists before build + tests pass.

## Day 4A execution mode contract

The CLI `--native-mode` selects planner behavior: `python` bypasses native probing and dispatch, `native` requires a loadable extension and aborts on native evaluation failure, and `auto` uses native when available while recording any fallback reason. Reports and benchmark run summaries include requested mode separately from actual mode, extension availability/version, and measured native/Python operation counts. A controlled short D1 CLI run recorded 42 Python operations in Python mode and 42 native operations in native mode with extension version 0.1.0. See `docs/REMEDIATION_DAY4A.md`.
