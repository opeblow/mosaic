# Contributing to MOSAIC

Thanks for helping improve MOSAIC. Contributions should keep the project simulation-first, reproducible, and explicit about evidence limits.

## Before you start

1. Read the [README](README.md), [architecture](docs/ARCHITECTURE.md), and relevant subsystem documents.
2. Check open issues and avoid overlapping work.
3. Create a focused branch from `main`.
4. Do not include generated `outputs/`, build products, `.env` files, keys, DSNs, or deployment credentials.

## Development setup

```bash
python -m venv .venv
python -m pip install -e '.[dev]'
python -m pytest
```

Optional tools and services:

- Native extension: install a C++17 compiler, CMake, and `pybind11`; follow [CPP_IMPLEMENTATION.md](docs/CPP_IMPLEMENTATION.md).
- Convex: follow [CONVEX_INTEGRATION.md](docs/CONVEX_INTEGRATION.md). Tests must remain runnable without a hosted deployment.
- Daytona: install `.[daytona]` and provide a local environment variable. Never add credentials to fixtures or logs.
- Sentry: install `.[obs]`; tests must not require a real DSN or send events to a project.

## Checks

Run the checks relevant to your change:

```bash
python -m ruff check .
python -m pytest
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build --config Release
ctest --test-dir cpp/build -C Release --output-on-failure
npm ci
npm run typecheck
npm run test:convex
npm --prefix web test
node --check web/src/app.js
```

Do not report a check as passing unless you ran it. External integrations should be mocked in ordinary CI and described separately when real verification is available.

## Change expectations

- Keep simulation truth out of runtime perception, prediction, planning, and control inputs.
- Preserve deterministic seeds and existing historical result files.
- Add focused tests for behavior changes and regressions.
- Keep Python contracts and JSON schemas synchronized when changing serialized data.
- For C++ changes, maintain Python/native parity where the API is shared.
- Document new environment variables and use placeholders in examples.
- Report synthetic results as simulation results; do not imply road validation.
- Update docs and the changelog when interfaces or user workflows change.

## Pull requests

Use the pull-request template. Keep each change reviewable, describe its motivation and evidence, identify limitations, and link related issues. Maintainers may request revisions or decline changes that weaken determinism, safety boundaries, credential handling, or evidence quality.

## Conduct

All contributors are expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).
