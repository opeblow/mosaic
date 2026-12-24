# MOSAIC documentation

This index points to documentation for the implementation that exists in this repository. Optional integrations and research limits are labeled explicitly.

## Getting started and reproducibility

- [Root README](../README.md) — project overview, quick start, evidence, integrations, and source tree.
- [Reproduce local experiments](REPRODUCING_RESULTS.md) — environment, scenario runs, evaluation campaign, artifacts, and checks.
- [Experiment protocol](EXPERIMENT_PROTOCOL.md) — scenarios, seeds, metrics, and comparison rules.

## System design

- [Architecture](ARCHITECTURE.md) — component boundaries and system data flow.
- [System design](SYSTEM_DESIGN.md) — module responsibilities and runtime contracts.
- [Mathematical foundations](MATHEMATICAL_FOUNDATIONS.md) — geometry, estimation, prediction, and risk concepts used in the implementation.
- [Repository tree](REPOSITORY_TREE.md) — maintained source and documentation layout.

## Simulation, perception, and autonomy

- [Autonomous-system evaluation](AUTONOMOUS_SYSTEM_EVALUATION.md) — current campaign method, results, ablations, and limitations.
- [Experiment reliability](EXPERIMENT_RELIABILITY.md) — lifecycle states, interruption handling, and persistence protections.
- Python source packages: `mosaic_sim`, `mosaic_perception`, `mosaic_fusion`, `mosaic_tracking`, `mosaic_world_model`, `mosaic_prediction`, `mosaic_risk`, `mosaic_planning`, `mosaic_control`, and `mosaic_safety` under [`python/`](../python/).
- [JSON schemas](../schemas/README.md) — serialized subsystem contracts.

## Native acceleration

- [C++ implementation](CPP_IMPLEMENTATION.md)
- [C++ toolchain readiness](CPP_TOOLCHAIN_READINESS.md)
- [Native equivalence](NATIVE_EQUIVALENCE.md)
- [Native benchmark results](NATIVE_BENCHMARK_RESULTS.md)
- [Native acceleration design](NATIVE_ACCELERATION_DESIGN.md)
- [Independent benchmark audit](DAY3B_INDEPENDENT_AUDIT.md)
- [Performance baseline](PERFORMANCE_BASELINE.md)

## Integrations and operations

- [Convex integration](CONVEX_INTEGRATION.md) — optional experiment persistence; current functions are not authenticated for public multi-user use.
- [Daytona integration](DAYTONA_INTEGRATION.md) — adapter, environment variables, fake-transport tests, and current real-auth status.
- [Daytona activation attempt](DAYTONA_ACTIVATION_ATTEMPT.md) — latest verified authentication and Convex availability results.
- [Remote execution architecture](REMOTE_EXECUTION_ARCHITECTURE.md) — local-to-Daytona flow and artifacts.
- [Observability](OBSERVABILITY.md) — structured stderr logs, Sentry configuration, redaction, and verification limits.

## Browser application

- [Frontend architecture](FRONTEND_ARCHITECTURE.md) — local routes, data API, replay timing, and limitations.
- Run `python -m web.server --port 8000` from the repository root. Campaign views require local artifacts under `outputs/evaluations/autonomous_system_v1/`.

## Project governance

- [Contribution guide](../CONTRIBUTING.md)
- [Code of Conduct](../CODE_OF_CONDUCT.md)
- [Security policy](../SECURITY.md)
- [Privacy notice](../PRIVACY.md)
- [Changelog](../CHANGELOG.md)
- [MIT License](../LICENSE)
