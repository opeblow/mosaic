# Reproducing MOSAIC results

This guide reproduces local simulation and native checks. It does not require Daytona, hosted Convex, or Sentry credentials.

## 1. Environment

Requirements:

- Python 3.11 or newer.
- C++17 compiler and CMake only when building the optional extension.
- Node.js and npm only for Convex tests/type checking.

Create an isolated Python environment and install the project:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e ".[dev]"
```

macOS/Linux:

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -e '.[dev]'
```

## 2. Run one deterministic scenario

```bash
python -m mosaic_eval.run_experiment \
  --config configs/scenarios/D1_bus_occluded_pedestrian.yaml \
  --out outputs/reproduction/d1-seed-101 \
  --seed 101
```

The runner writes a report, resolved configuration/metadata, and JSONL runtime artifacts. Names and optional files depend on the selected scenario and enabled modules. `outputs/` is intentionally ignored by Git.

## 3. Run tests and lint

```bash
python -m ruff check .
python -m pytest
```

## 4. Build and test C++ acceleration

```bash
python -m pip install pybind11
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build --config Release
ctest --test-dir cpp/build -C Release --output-on-failure
```

Run `python -m pytest tests/python/test_native_parity.py` after the extension is importable to compare covered Python/native behavior. The Python implementation remains the reference path and fallback.

## 5. Inspect evaluation evidence

The checked local campaign is described in [`AUTONOMOUS_SYSTEM_EVALUATION.md`](AUTONOMOUS_SYSTEM_EVALUATION.md). Its 65 run directories and historical baselines are workstation artifacts and are not committed in this source release because they total roughly 600 MB. The summary document includes the scenario scope, treatment design, metrics, and known limitations. Re-running an evaluation creates new output; it does not overwrite or recreate the original evidence automatically.

## 6. Run the browser replay

```bash
python -m web.server --port 8000
```

Open `http://127.0.0.1:8000`. The server reads `outputs/evaluations/autonomous_system_v1/`. It displays an unavailable state when those local artifacts are absent; it does not synthesize a demo campaign.

Browser unit checks:

```bash
npm --prefix web test
node --check web/src/app.js
```

## 7. Check Convex functions

```bash
npm ci
npm run typecheck
npm run test:convex
```

Optional local anonymous backend setup is documented in [`CONVEX_INTEGRATION.md`](CONVEX_INTEGRATION.md). The repository's functions are not authenticated for production multi-user exposure.

## 8. Optional integrations

- **Sentry:** `python -m pip install -e '.[obs]'`; set `SENTRY_DSN` only when you intend to send events. Without it, Sentry remains inactive. Remote delivery has not been verified.
- **Daytona:** `python -m pip install -e '.[daytona]'`; set `DAYTONA_API_KEY` in the process environment. Use a small fixed-seed D1 run only after a read-only authentication check succeeds. Current real authentication returned `unauthorized`; see [`DAYTONA_ACTIVATION_ATTEMPT.md`](DAYTONA_ACTIVATION_ATTEMPT.md).
- **Convex:** configure a local or hosted URL only when persistence is intended. Hosted deployment requires a separately reviewed authenticated setup.

Do not put credentials in command-line arguments, source files, generated artifacts, or committed environment files.
