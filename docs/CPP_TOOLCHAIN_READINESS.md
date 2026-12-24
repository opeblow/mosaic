# C++ Toolchain Readiness (Day 3A)

## Status: NOT READY TO COMPILE
No C++ compiler, build system, or Python binding tool is installed on this machine. Nothing was installed and no global environment variables were modified.

## Actual environment audit
- OS: Microsoft Windows 11 Pro 10.0.26100, AMD64, 64-bit.
- Python: 3.14.10 (`tags/v3.14.10:b703b2c`, Oct 25 2026), `[MSC v.1944 64 bit (AMD64)]` ? built with MSVC 19.44 (VS 2022 family). Any native extension must be built with a compatible MSVC toolset (v143 / VS 2022 or later), not MinGW.
- CPU: Intel(R) Core(TM) i5-6300U @ 2.40GHz (2 physical / 4 logical cores, max 2496 MHz).
- RAM: 8463769600 bytes (~7.88 GiB).
- NumPy 2.5.4; PyTorch 2.15.0+cpu (`cuda False`); Node v26.13.0; npm 11.20.0.

### Detectability results (actual)
PATH lookup via `where.exe`: `MISSING cl.exe`, `MISSING g++.exe`, `MISSING clang++.exe`, `MISSING cmake.exe`, `MISSING ninja.exe`, `MISSING vswhere.exe`, `MISSING gcc.exe`, `MISSING c++.exe`.
Standard locations all `False`: `C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe`, `C:\Program Files\Microsoft Visual Studio\Installer\vswhere.exe`, `C:\Program Files (x86)\Microsoft Visual Studio`, `C:\Program Files\Microsoft Visual Studio`, `C:\Program Files (x86)\Windows Kits\10`, `C:\Program Files\Windows Kits\10`, `C:\Program Files\CMake`, `C:\Program Files (x86)\CMake`, `C:\mingw64`.
`C:\msys64` exists but contains no compiler binaries (`clang64/bin`, `ucrt64/bin`, `mingw64/bin`, `usr/bin` have no `g++`, `gcc`, `clang++`, `cmake`, or `ninja`).
Python `importlib.util.find_spec`: `pybind11 False`, `setuptools True`, `scikit_build_core False`, `cmake False`, `ninja False`.

### Existing C++ scaffold
`cpp/README.md` only; `cpp/include/mosaic`, `cpp/src`, `cpp/tests` exist but are empty. No `CMakeLists.txt`, headers, sources, or native tests. `pyproject.toml` uses `setuptools>=68` + `wheel` with `requires-python = ">=3.11"` and no native build configuration. `cpp/README.md` proposes optional C++17 modules: `sim_core`, `dynamics`, `geometry`, `collision`, plus `cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release` / `cmake --build ...` / `ctest --test-dir cpp/build ...`.

## Best supported Windows architecture
- Target: C++17 static library or Python extension module built with MSVC v143 (Visual Studio 2022 toolchain), matching CPython 3.14.10 64-bit ABI (`win_amd64`), exposed via pybind11, built with CMake + Ninja, optional scikit-build-core for `pip install -e .` integration.
- Python remains the complete reference/fallback implementation at all times; native extension is opt-in and cannot weaken safety/fail-closed behavior.
- Avoid MinGW/MSYS2 for CPython extensions on Windows (ABI mismatch with MSVC-built Python 3.14).

## Exact components required (installation NOT performed)
1. Visual Studio Build Tools 2022 (or Visual Studio 2022) with "Desktop development with C++" workload: MSVC v143 C++ x64/x86 build tools, C++ CMake tools for Windows, Windows 11 SDK (10.0.26100), C++ ATL (optional). Must match MSVC v.1944 ABI family used by this Python build.
2. CMake (>=3.26) and Ninja (installed via VS Build Tools components or standalone).
3. Python packages in the active 3.14.10 environment: `pybind11`, `scikit-build-core`, `cmake`, `ninja` (optional helper packages; CMake/Ninja also needed on PATH).

## Recommended install method (pending user approval)
Using winget (Windows Package Manager) and pip ? commands to run ONLY after approval:
```powershell
winget install --id Microsoft.VisualStudio.2022.BuildTools --exact --override "--wait --passive --addProductLang en-US --add Microsoft.VisualStudio.Component.VC.Tools.x86.x64 --add Microsoft.VisualStudio.Component.Windows11SDK.26100 --add Microsoft.VisualStudio.Component.VC.CMake.Project"
winget install --id Kitware.CMake --exact
winget install --id Ninja-build.Ninja --exact
python -m pip install pybind11 scikit-build-core cmake ninja
```
Alternative: install via the Visual Studio Build Tools installer GUI selecting "Desktop development with C++" and "C++ CMake tools for Windows", then `python -m pip install pybind11 scikit-build-core`.

## Verification commands (after installation; not yet runnable)
```powershell
where.exe cl
where.exe cmake
where.exe ninja
& "C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
python -c "import pybind11, scikit_build_core; print(pybind11.__version__, scikit_build_core.__version__)"
cmake --version
ninja --version
```
Minimal compile + Python binding smoke test (to be executed only after toolchain installed and C++ smoke source added): configure with `cmake -S cpp -B cpp/build -G Ninja -DCMAKE_BUILD_TYPE=Release`, build `cmake --build cpp/build --config Release`, run `ctest --test-dir cpp/build --output-on-failure`, then import a tiny pybind11 module from Python and assert its result matches the Python reference.

## Compatibility risks
- Python 3.14 native extension ABI: verify `pybind11` supports CPython 3.14 in the installed wheel; if not, pin a compatible pybind11 release or use the stable Python ABI where possible.
- MSVC build tools + Windows SDK version must match the Python build's MSVC 19.44 family; older VS 2019 toolsets may be incompatible with CPython 3.14.
- If winget is unavailable, use the Visual Studio Build Tools offline installer plus `python -m pip install pybind11 scikit-build-core`.

## What remains unverified
No minimal C++ smoke test has been compiled or linked; no CMake configuration exists; no pybind11 module has been built or imported; native speedup claims cannot be made until build + tests pass.
