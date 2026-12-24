# C++ Implementation (Day 3B)

## Scope
Optional native accelerator built with C++17 + pybind11 3.1.0. Python remains the authoritative reference and complete fallback; `mosaic_native` is loaded opportunistically by `python/mosaic_common/native.py`.

## Toolchain (verified on this host)
- Windows 11 Pro 10.0.26100 x64; Intel i5-6300U (2 cores / 4 threads); 7.88 GiB RAM.
- Python 3.14.10, NumPy 2.5.4, PyTorch 2.15.0+cpu.
- MSVC v143 (`19.44.35230`, toolset `14.44.35207`), Windows SDK `10.0.26100.0`, Visual Studio Build Tools `17.14.38010.16`.
- CMake `4.5.1`, Ninja `1.13.2`, scikit-build-core `1.2.1`, pybind11 `3.1.0` (installed via pip).
- `cl`/`cmake`/`ninja` are not on the global PATH; build via `vcvars64.bat` with `C:\Users\USER\AppData\Local\Programs\Python\Python314\Scripts` appended to per-command PATH.

## Build and test commands
```
$env:PATH = "C:\Users\USER\AppData\Local\Programs\Python\Python314\Scripts;$env:PATH"
$vc = "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
cmd /c "`"$vc`" && cmake -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=`"C:\Users\USER\AppData\Local\Programs\Python\Python314\python.exe`" && cmake --build cpp/build --config Release && ctest --test-dir cpp/build --output-on-failure"
```
`cpp/CMakeLists.txt` defines static `mosaic_core`, pybind11 module `mosaic_native`, and `mosaic_core_tests` CTest target. `pip install -e .` stays pure Python; no native build is required.

## Modules
- `cpp/include/mosaic/geometry.hpp`, `cpp/src/geometry.cpp`: `obb_corners`, `obb_clearance` (max separating-axis gap clamped at 0), `obb_overlap` (`clearance <= tol`, default `1e-9`), `obb_projected_clearance`.
- `cpp/include/mosaic/collision.hpp`, `cpp/src/collision.cpp`: `swept_obb_overlap` (linear pose interpolation, default `samples=12`, `tol=1e-9`).
- `cpp/include/mosaic/uncertainty.hpp`, `cpp/src/uncertainty.cpp`: closed-form symmetric 2x2 largest-eigenvalue radius `k * sqrt(max(lambda_max, 0))`.
- `cpp/include/mosaic/trajectory.hpp`, `cpp/src/trajectory.cpp`: `BatchEvalSpec` / `CandidateEvalResult` and `evaluate_candidates_batch`, reproducing `mosaic_planning.costs.evaluate_candidate` (time-aligned hypothesis lookup, 2-sigma uncertainty inflation, 2.0 m planning margin, swept overlap, TTC, comfort/progress/lane costs, `max_accel > 6.5`, `min_ttc < 0.8`, `hard_min_sep = 2.5`/`3.0` pedestrian).
- `cpp/src/bindings.cpp`: pybind11 module `mosaic_native` with flat-array batch input and strict `ValueError` validation for non-finite/non-positive/inconsistent shapes. No `-ffast-math`; deterministic fixed-order iteration.

## Python integration
- `python/mosaic_common/native.py`: locates `mosaic_native` (import, `MOSAIC_NATIVE_PATH`, or `cpp/build`), exposes `native_available()`, `native_version()`, `native_load_error()`, `build_batch_spec()`, `evaluate_candidates_native()`.
- `python/mosaic_planning/trajectory.py`: `TrajectoryPlanner(use_native=None|True|False)`; `None` auto-enables native when available. On `ValueError`/`RuntimeError` from the native path, appends a diagnostic warning and falls back to unchanged Python `evaluate_candidate`.
- `python/mosaic_common/geometry.py`, `python/mosaic_planning/costs.py`, `python/mosaic_risk/assessment.py`, `python/mosaic_safety/monitor.py` are unchanged; fail-closed safety and ground-truth isolation are untouched.

## Verification
- `ctest --test-dir cpp/build --output-on-failure`: 1/1 `mosaic_core_tests` (geometry, collision, uncertainty edge cases) passed.
- `python -m pytest -q`: 65 passed, 2 skipped; `python -m ruff check .`: All checks passed.
