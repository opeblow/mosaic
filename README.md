# <img src="web/assets/favicon.svg" alt="MOSAIC logo" width="40" height="40" align="middle" /> MOSAIC

> **Live site:** [https://useful-marlin-50.convex.site/](https://useful-marlin-50.convex.site/)

**Multidimensional Autonomous Systems for Intelligent Control**  
A simulation-first engineering research platform for making autonomous-system decisions inspectable.

<p align="center">
  <img src="web/assets/autonomy-car.svg" alt="Blue and white MOSAIC autonomous vehicle illustration" width="100%" />
</p>

<p align="center">
  <a href="https://github.com/opeblow/mosaic/actions/workflows/python.yml"><img alt="Python CI" src="https://github.com/opeblow/mosaic/actions/workflows/python.yml/badge.svg?branch=main"></a>
  <a href="https://github.com/opeblow/mosaic/actions/workflows/native.yml"><img alt="Native C++ CI" src="https://github.com/opeblow/mosaic/actions/workflows/native.yml/badge.svg?branch=main"></a>
  <a href="https://github.com/opeblow/mosaic/actions/workflows/frontend.yml"><img alt="Frontend and Convex CI" src="https://github.com/opeblow/mosaic/actions/workflows/frontend.yml/badge.svg?branch=main"></a>
  <a href="LICENSE"><img alt="MIT License" src="https://img.shields.io/badge/license-MIT-1769df.svg"></a>
  <img alt="Python 3.11+" src="https://img.shields.io/badge/python-3.11%2B-1769df.svg">
</p>

MOSAIC studies how a small autonomous-driving stack moves from synthetic sensor observations to tracked objects, predictions, risk, a selected motion plan, vehicle commands, and an independent safety verdict. It is built to make that loop repeatable and reviewable in deterministic 2D scenarios.

> **Research software:** MOSAIC is not a production vehicle controller. All reported driving results come from scripted simulation scenarios with synthetic sensors. They do not establish public-road performance or safety.

## Demo video

[![MOSAIC product reveal demo](https://img.youtube.com/vi/fDmquBuUEvU/maxresdefault.jpg)](https://youtu.be/fDmquBuUEvU)

https://youtu.be/fDmquBuUEvU

## Submission tour

- **Live Convex site:** [https://useful-marlin-50.convex.site/](https://useful-marlin-50.convex.site/) — full MOSAIC frontend served by Convex HTTP actions (landing, `/simulator`, `/experiments`, `/method`), with the live backend ledger at `/ledger` and `/api/ledger`.
- **Static replay mirror:** [https://opeblow.github.io/mosaic/](https://opeblow.github.io/mosaic/) — same 65 recorded runs on GitHub Pages.
- **Build log:** [`hackathon.md`](hackathon.md) — chronological, evidence-based development log and partner stack.
- **Evaluation campaign:** [`docs/AUTONOMOUS_SYSTEM_EVALUATION.md`](docs/AUTONOMOUS_SYSTEM_EVALUATION.md) and [`docs/NATIVE_EQUIVALENCE.md`](docs/NATIVE_EQUIVALENCE.md).
- **Partner code:** Convex (`convex/schema.ts`, `convex/experiments.ts`, `python/mosaic_common/convex_client.py`), Daytona (`python/mosaic_eval/daytona_runner.py`), Sentry (`python/mosaic_common/observability.py`).
- **Verification:** `python -m pytest`, `python -m ruff check .`, `npm run typecheck`, and `ctest --test-dir cpp/build -C Release --output-on-failure`.

## Table of contents

- [Submission tour](#submission-tour)
- [At a glance](#at-a-glance)
- [What MOSAIC investigates](#what-mosaic-investigates)
- [Architecture](#architecture)
- [Evaluation evidence](#evaluation-evidence)
- [Integrations and their verification](#integrations-and-their-verification)
- [Repository tree](#repository-tree)
- [Quick start](#quick-start)
- [Run the web replay](#run-the-web-replay)
- [Build the native extension](#build-the-native-extension)
- [Optional services](#optional-services)
- [Development and tests](#development-and-tests)
- [Documentation](#documentation)
- [Limitations](#limitations)
- [Contributing](#contributing)
- [Security and privacy](#security-and-privacy)
- [License](#license)

## At a glance

- Deterministic, seeded, fixed-timestep 2D simulation with scripted road users.
- Synthetic camera and LiDAR-style detections, sensor fusion, multi-object tracking, a persistent world model, temporal memory, and occlusion reasoning.
- Motion hypotheses with uncertainty, risk assessment, behavior selection, sampled trajectory planning, vehicle control, and safety fallback.
- Python reference implementation with optional C++17/pybind11 geometry, collision, uncertainty, and planning-evaluation acceleration.
- JSONL run artifacts, versioned data contracts, evaluation summaries, and timestamped browser replay.
- Optional Convex persistence, Daytona execution, and Sentry diagnostics. Each integration has a distinct verification status below.

## What MOSAIC investigates

Autonomous-system decisions are difficult to review when sensor observations, state estimates, predictions, risk calculations, plans, and final commands are inspected separately. MOSAIC puts those stages in one simulation and records their outputs against a common frame timeline.

The current project focuses on:

1. Keeping simulation truth separate from runtime observations and estimates.
2. Carrying uncertainty through tracking, prediction, and risk assessment.
3. Exposing the chosen plan and the safety monitor's verdict for each saved frame.
4. Comparing deterministic scenario seeds and controlled ablations.
5. Checking native acceleration against the Python reference implementation.

## Architecture

```mermaid
flowchart LR
    SIM[Deterministic 2D simulation] --> SENS[Synthetic sensor models]
    SENS --> P[Perception]
    P --> F[Multi-sensor fusion]
    F --> T[Tracking]
    T --> W[World model, memory, occlusion]
    W --> B[Behavior prediction and uncertainty]
    B --> R[Risk assessment and decision]
    R --> PLAN[Candidate planning]
    PLAN --> CTRL[Vehicle control]
    CTRL --> SAFE[Independent safety monitor]
    SAFE --> SIM
    SIM -. ground truth for evaluation only .-> EVAL[Metrics and artifacts]
    W -. recorded estimates .-> LOG[Timestamped replay]
    B -. recorded predictions .-> LOG
    SAFE -. verdict and applied command .-> LOG
```

Python is the reference path. The optional native extension accelerates selected deterministic kernels; it is not a separate autonomy stack. The evaluator may use simulation ground truth, while runtime modules consume typed observations and estimates.

## Evaluation evidence

The saved local campaign contains 65 runs: five seeds for eight scenario baselines and five paired seeds for each of five treatments. The artifacts and protocol are described in [`docs/AUTONOMOUS_SYSTEM_EVALUATION.md`](docs/AUTONOMOUS_SYSTEM_EVALUATION.md).

| Evidence | Recorded result | Scope |
|---|---:|---|
| Closed-loop full-system baseline | 0 geometric collision events across 30 runs | Six scripted D1–D6 scenarios, five seeds each |
| Open-loop S2 lead braking | 5 of 5 runs collided | Open-loop baseline; it does not run the planner, controller, or safety response |
| D5 safety-monitor ablation | 5 of 5 safety-disabled runs collided; mean 20.4 collision events/run | One controlled simulation scenario and five paired seeds |
| Python/native paired D5 runs | Identical reported metric dictionaries across five seeds | Local experiment evidence; see evaluation docs for timing limits |

These results are bounded simulation observations. They do not validate camera or LiDAR perception: sensor observations are synthetic, and semantic labels are derived from simulation truth. D3 and D6 show degraded-sensing limitations, while D5 and D6 have low route completion and substantial interventions.

## Integrations and their verification

| Integration | How MOSAIC uses it | Verification status |
|---|---|---|
| C++17 / pybind11 | Optional acceleration for geometry, collision, uncertainty, and batch candidate evaluation; Python remains the fallback/reference | Local build, CTest, and Python/native parity are documented in [`docs/CPP_IMPLEMENTATION.md`](docs/CPP_IMPLEMENTATION.md) and [`docs/NATIVE_EQUIVALENCE.md`](docs/NATIVE_EQUIVALENCE.md) |
| Convex | Experiment metadata, status, metrics, artifact references, failure persistence, and HTTP actions serving the frontend and live ledger | Hosted cloud dev deployment `https://useful-marlin-50.convex.cloud` verified with real D1 and D5 runs; full frontend at `https://useful-marlin-50.convex.site/` and live ledger at `/ledger` (`convex/http.ts`, `convex/site_assets.ts`); see [`docs/CONVEX_INTEGRATION.md`](docs/CONVEX_INTEGRATION.md). |
| Daytona | Optional isolated remote experiment runner; artifacts are downloaded and validated locally before the result is finalized | Adapter and fake-transport tests pass. A real API check returned `AuthenticationError: unauthorized`; no real sandbox or remote experiment is claimed. See [`docs/DAYTONA_ACTIVATION_ATTEMPT.md`](docs/DAYTONA_ACTIVATION_ATTEMPT.md). |
| Sentry | Optional Python CLI exception reporting and structured operational events. Sensitive fields are scrubbed; no DSN means no SDK initialization or outbound event. | SDK behavior is tested locally and remote delivery is verified with `sentry-sdk 3.1.0` (`event_id daeed2a807544299af611ce0ab8448e3`, flushed without transport errors). |
| Browser replay | Local read-only pages for campaign evidence and timestamped experiment inspection | Serves saved files from `outputs/evaluations/autonomous_system_v1/`; it does not start a live vehicle or cloud simulation. |
| Revyl | Not integrated in the current repository | No workflow or usage is claimed. |

## Repository tree

This tree describes maintained source and documentation. Generated build output, caches, secrets, and large local experiment artifacts are excluded by `.gitignore` and remain untouched on the workstation.

```text
mosaic/
├── .github/
│   ├── ISSUE_TEMPLATE/
│   ├── workflows/
│   │   ├── python.yml
│   │   ├── native.yml
│   │   ├── frontend.yml
│   │   ├── pages.yml               # Builds and deploys the static recorded replay
│   └── PULL_REQUEST_TEMPLATE.md
├── configs/scenarios/             # D1–D6 and S1–S2 YAML scenarios
├── convex/
│   ├── _generated/                # Checked-in Convex TypeScript bindings
│   ├── experiments.ts             # Experiment functions and validators
│   └── schema.ts                  # Convex table definitions
├── cpp/
│   ├── include/mosaic/            # Public C++ interfaces
│   ├── src/                       # Geometry, collision, uncertainty, bindings
│   └── tests/                     # C++ unit tests
├── docs/                          # Architecture, evaluation, integrations, guides
├── deploy/
│   └── evaluation-data.tar.gz     # Compressed real evaluation artifacts for Pages
├── python/
│   ├── mosaic_common/             # Contracts, geometry, logging, Convex, observability
│   ├── mosaic_sim/                # Simulation, dynamics, sensors
│   ├── mosaic_perception/         # Detection pipeline
│   ├── mosaic_fusion/             # Multi-sensor fusion
│   ├── mosaic_tracking/           # Association and Kalman tracking
│   ├── mosaic_world_model/        # State, memory, occlusion
│   ├── mosaic_prediction/         # Motion hypotheses and uncertainty
│   ├── mosaic_risk/               # Risk assessment and decisions
│   ├── mosaic_planning/           # Candidate trajectories and costs
│   ├── mosaic_control/            # PID and pure-pursuit control
│   ├── mosaic_safety/             # Monitor and fallback
│   └── mosaic_eval/               # Metrics, CLI, lifecycle, Daytona adapter
├── schemas/                       # JSON contracts
├── scripts/                       # Evaluation, schema, benchmark, and Pages export tools
├── tests/
│   ├── fixtures/                  # Small checked-in test data
│   ├── python/                    # Unit and integration-level Python tests
│   └── integration/               # Vertical-slice tests
├── web/
│   ├── assets/                    # MOSAIC vehicle illustration and favicon
│   ├── src/                       # Browser app, replay interpolation, styles
│   ├── tests/                     # Browser-side replay tests
│   └── server.py                  # Local read-only artifact/API server
├── .env.example                   # Placeholders only
├── .gitignore
├── LICENSE
├── README.md
└── pyproject.toml
```

The complete documentation index is in [`docs/README.md`](docs/README.md). The output campaign is intentionally local because it is roughly 600 MB; reproduce it with the documented scripts rather than adding generated logs to normal Git history.

## Quick start

### Windows PowerShell

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -e ".[dev]"
python -m pytest
```

### macOS or Linux

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -e '.[dev]'
python -m pytest
```

Run one deterministic scenario:

```bash
python -m mosaic_eval.run_experiment \
  --config configs/scenarios/D1_bus_occluded_pedestrian.yaml \
  --out outputs/local/d1-seed-101 \
  --seed 101
```

A run writes a report, resolved metadata/configuration, JSONL subsystem logs, and runtime information into the chosen output directory. `outputs/` is ignored by Git to keep large generated data out of the source release.

## Run the web replay

The browser UI is dependency-free. It reads saved campaign artifacts through a local read-only Python server:

```powershell
python -m web.server --port 8000
```

Open `http://127.0.0.1:8000`. The campaign views require `outputs/evaluations/autonomous_system_v1/`; without it, they report that evidence is unavailable rather than showing invented demo data. The server binds to loopback and does not expose a write endpoint.

## Build the native extension

Install a C++17 toolchain, CMake, Python development headers, and pybind11:

```bash
python -m pip install pybind11
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build --config Release
ctest --test-dir cpp/build -C Release --output-on-failure
```

The extension is optional. Python remains the reference/fallback implementation. See [`docs/CPP_TOOLCHAIN_READINESS.md`](docs/CPP_TOOLCHAIN_READINESS.md) for platform notes and [`docs/NATIVE_BENCHMARK_RESULTS.md`](docs/NATIVE_BENCHMARK_RESULTS.md) for benchmark method and limitations.

## Optional services

Copy `.env.example` to `.env` and set only the services you intend to use. `.env` is ignored by Git. The current CLI reads credentials from process environment variables; load them into your shell before launching the CLI.

### Sentry

Install the optional SDK and configure `SENTRY_DSN` to send unexpected top-level CLI exceptions to a Sentry project:

```bash
python -m pip install -e '.[obs]'
```

MOSAIC emits structured JSON operational logs to `stderr`. Sentry context is allowlisted and sensitive keys are scrubbed. Tracing defaults to a zero sample rate. Local event construction is tested and external delivery is verified (`sentry-sdk 3.1.0`, `event_id daeed2a807544299af611ce0ab8448e3`).

### Convex

Convex is optional and is not needed for local simulations. For local development, install the Node dependencies and start the anonymous local backend as described in [`docs/CONVEX_INTEGRATION.md`](docs/CONVEX_INTEGRATION.md). Do not expose the current unauthenticated functions as a production multi-user backend. Hosted deployment is not claimed.

### Daytona

Install the optional pinned SDK with `python -m pip install -e '.[daytona]'`, then configure `DAYTONA_API_KEY` in the process environment. The current adapter uses the environment variable and never uploads `.env` files. The provided credential was rejected during the latest read-only API check, so real remote execution remains unverified; see [`docs/DAYTONA_INTEGRATION.md`](docs/DAYTONA_INTEGRATION.md).

## Development and tests

| Area | Command |
|---|---|
| Python tests | `python -m pytest` |
| Python lint | `python -m ruff check .` |
| C++ tests | `ctest --test-dir cpp/build -C Release --output-on-failure` |
| Convex TypeScript | `npm run typecheck` |
| Convex function tests | `npm run test:convex` |
| Browser replay tests | `npm --prefix web test` |
| Browser JavaScript syntax | `node --check web/src/app.js` |

Pull-request CI runs Python, C++ and frontend/Convex checks without Daytona credentials, Convex production secrets, or Sentry DSNs.

## Documentation

- [Documentation index](docs/README.md)
- [Repository tree](docs/REPOSITORY_TREE.md)
- [Reproduction guide](docs/REPRODUCING_RESULTS.md)
- [Architecture](docs/ARCHITECTURE.md) and [system design](docs/SYSTEM_DESIGN.md)
- [Mathematical foundations](docs/MATHEMATICAL_FOUNDATIONS.md)
- [Evaluation protocol](docs/EXPERIMENT_PROTOCOL.md) and [results](docs/AUTONOMOUS_SYSTEM_EVALUATION.md)
- [C++ implementation](docs/CPP_IMPLEMENTATION.md), [equivalence](docs/NATIVE_EQUIVALENCE.md), and [benchmark results](docs/NATIVE_BENCHMARK_RESULTS.md)
- [Convex integration](docs/CONVEX_INTEGRATION.md)
- [Daytona integration](docs/DAYTONA_INTEGRATION.md) and [activation report](docs/DAYTONA_ACTIVATION_ATTEMPT.md)
- [Observability](docs/OBSERVABILITY.md) and [experiment reliability](docs/EXPERIMENT_RELIABILITY.md)
- [Frontend architecture](docs/FRONTEND_ARCHITECTURE.md)

## Limitations

- Scripted agents, small 2D worlds, and synthetic observations; no real vehicle, public-road, or production deployment validation.
- Semantic labels are derived from simulation ground truth. This is not evidence of camera/LiDAR perception accuracy.
- The campaign has limited scenario diversity. Traffic lights/signs, dense traffic, lane changes/merging, delayed observations, and broad false-positive robustness are not evaluated.
- D3/D6 degraded sensing produces low tracking recall and many interventions; D5/D6 route completion is limited.
- Local experiment artifacts are not included in the GitHub source tree. Follow the reproduction guide and evaluation protocol to generate them.
- Daytona authentication and remote execution are unverified with the currently supplied key; Convex hosted persistence and Sentry event delivery are verified.

## Contributing

Read [`CONTRIBUTING.md`](CONTRIBUTING.md) before opening a pull request. Changes should include focused tests, preserve ground-truth isolation, and distinguish measured results from planned capabilities.

## Security and privacy

See [`SECURITY.md`](SECURITY.md) and [`PRIVACY.md`](PRIVACY.md). Keep API keys and DSNs in local environment variables or secret stores; never commit `.env`, Convex deployment credentials, run-specific private data, or Sentry secrets.

## License

MOSAIC is released under the [MIT License](LICENSE).
