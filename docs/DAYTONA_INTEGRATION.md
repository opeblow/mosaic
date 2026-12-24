# Daytona integration (Day 3E)

Status: optional adapter implemented and verified with an injectable fake transport. A real API check on 2026-12-24 failed with `AuthenticationError: unauthorized`; no remote sandbox was created. See [the activation attempt report](DAYTONA_ACTIVATION_ATTEMPT.md).

## Official API surface verified

- Docs index: `https://www.daytona.com/llms.txt`
- Python SDK: `https://www.daytona.com/docs/python-sdk`, auth: `https://www.daytona.com/docs/authentication`
- Config: `https://www.daytona.com/docs/python-sdk/daytona.md`
- Filesystem: `https://www.daytona.com/docs/python-sdk/file-system.md`
- Process: `https://www.daytona.com/docs/python-sdk/process.md`
- Types: `https://www.daytona.com/docs/python-sdk/types.md`
- Limits: `https://www.daytona.com/docs/limits.md`, pricing: `https://www.daytona.com/pricing.md`

Key facts for the v2 namespace:

- Audited against Daytona Python SDK `2.19.0` (docs v2.19, reviewed 2026-12-24); `pyproject.toml` pins the optional SDK dependency to `daytona==2.19.0`. Install optional extra with `pip install ".[daytona]"`. SDK requires Python `3.10+`; MOSAIC itself requires Python `3.11+`. Host Python is `3.14.10`, compatible but SDK not installed here.
- One credential serves both namespaces: `DAYTONA_API_KEY` or `DAYTONA_JWT_TOKEN` + `DAYTONA_PROJECT_ID`; `DAYTONA_V2_API_URL` selects a v2 endpoint; `DAYTONA_API_URL` is legacy v0 and ignored by 2.x with a warning.
- `DaytonaConfig` supports `api_key`, `jwt_token`, `project_id`, `request_timeout`, `max_response_bytes`, `connection_pool_maxsize`, `otel_enabled`; region is passed to `v2.create(region=...)`.
- `daytona.v2.Resources` uses CPU in cores (`1 core = 2 vCPUs`) and integer MiB sizes; request fields (`cpu`, `memory_mib`, `disk_mib`) are the reserved and billed floor, and max fields (`cpu_max`, `memory_max_mib`, `disk_max_mib`) are the cap. The adapter sets max equal to request for a fixed shape.
- Sandbox filesystem paths must be absolute strings starting `/`; relative paths are refused with `BadRequestError`. `download_file` streams to a unique temp file then renames on success.
- `sandbox.process.run` waits up to 30 seconds (or shorter `timeout`) inline, then continues in further rounds until `timeout`; the start request is never retried because a failed start may still have started the process.
- `sandbox.metrics()` returns `SystemMetrics` (`timestamp`, `cpu_count`, `cpu_utilization`, `memory_usage_bytes`, `memory_total_bytes`, `disk_usage_bytes`, `disk_total_bytes`).
- Starter/Team/Enterprise sandbox caps: CPU cores `64/64/Custom`, memory `128 GiB/128 GiB/Custom`, ephemeral disk `512 GiB/1 TiB/3 TiB`, session length `24 hours/48 hours/Custom`, org concurrent sandboxes `100/5,000/Custom`; `daytona.v2.get_limits()` reports usage/caps.
- Pricing: up to `$200` free compute for personal orgs, billed per second; Starter `$0 + compute/month`, Team `$250 + compute/month` with `$100/month` free credits. Compute per core/hour Preemptible/On-demand: `$0.0706/$0.101` (Zen3/Ice Lake/Graviton4/Arm Cortex/M4), `$0.118/$0.168` (Zen4/Rapids/Graviton5/M4 Pro), `$0.164/$0.235` (Zen5/M5 Pro); RAM `$0.0113/$0.0162` per GiB/hour. Disk rate table was truncated in fetched docs; no cost claim beyond visible rates.

## Integration

- Adapter: `python/mosaic_eval/daytona_runner.py` (`run_remote_experiment`, `DaytonaRunConfig`, `DaytonaTransport` protocol, `SdkDaytonaTransport`).
- CLI: `python -m mosaic_eval.run_experiment --config configs/scenarios/D1_bus_occluded_pedestrian.yaml --out <dir> --runner daytona --no-convex`.
- Default `--runner local` is unchanged; remote mode is strictly opt-in.
- Remote command: `python -m mosaic_eval.run_experiment --config /mosaic/<scenario.yaml> --out /mosaic/artifacts/daytona_run <forwarded flags> --no-convex`; the local process downloads real `report.json`, validates it as `ExperimentReport`, and performs Convex persistence once from the downloaded report.
- Before the experiment, the sandbox runs the fixed argv `python -m pip install --disable-pip-version-check .` from `/mosaic`, using the project's declared `pyproject.toml` dependencies. Installation and run each use the configured execution timeout.
- Local `execution_metadata.json` records SDK version, sandbox ID, requested resource shape, duration, a SHA-256 source snapshot digest, and SHA-256 hashes of downloaded artifacts.
- `pyproject.toml` optional extra pins `daytona==2.19.0`; SDK import is lazy so local runs require nothing new.
- Convex `experiment_configs.host` now optionally records `executionProvider` (`local` or `daytona`) and `sandboxId` without changing `stable_experiment_id` idempotency.

## Environment variables

| Variable | Purpose |
| --- | --- |
| `DAYTONA_API_KEY` | API-key auth; set only this or `DAYTONA_JWT_TOKEN` |
| `DAYTONA_JWT_TOKEN` | JWT auth; requires `DAYTONA_PROJECT_ID` |
| `DAYTONA_PROJECT_ID` | Project scope for JWT auth |
| `DAYTONA_V2_API_URL` | Optional v2 endpoint override |
| `MOSAIC_DAYTONA_REGION` / `DAYTONA_REGION` | Optional region for `v2.create` |
| `MOSAIC_DAYTONA_IMAGE` | Optional sandbox image override |
| `MOSAIC_DAYTONA_CPU` | Reserved CPU cores (default `1.0`, `cpu_max` equal) |
| `MOSAIC_DAYTONA_MEMORY_MIB` | Reserved memory MiB (default `2048`, `memory_max_mib` equal) |
| `MOSAIC_DAYTONA_DISK_MIB` | Reserved disk MiB (default `10240`, `disk_max_mib` equal) |
| `MOSAIC_DAYTONA_SPOT` | Optional spot/preemptible toggle |
| `MOSAIC_DAYTONA_WAIT_S`, `MOSAIC_DAYTONA_CREATE_TIMEOUT_S` | Sandbox creation timeouts (defaults `60`, `120`) |
| `MOSAIC_DAYTONA_EXECUTION_TIMEOUT_S`, `MOSAIC_DAYTONA_DELETE_TIMEOUT_S`, `MOSAIC_DAYTONA_REQUEST_TIMEOUT_S` | Execution/delete/request timeouts (defaults `600`, `60`, `60`) |

Credentials are `repr=False` in `DaytonaRunConfig` and never sent into sandbox `env`, `labels`, structured events, or uploaded files.

## Security and hygiene

- Upload allowlist: `python/` (`*.py`), `configs/` (`*.yaml`, `*.yml`, `*.json`), `schemas/` (if present, same suffixes), `pyproject.toml`, and the selected scenario config.
- Rejects files larger than `5 MiB`; never uploads `.env*`, credentials, `outputs/`, or `node_modules/`.
- Uses `PYTHONPATH=/mosaic/python`, `MPLBACKEND=Agg`, `PYTHONDONTWRITEBYTECODE=1`, and optional local `MOSAIC_CONVEX_URL`.
- Deletes the sandbox in `finally` on success, execution failure, or missing artifacts; delete failure emits a `daytona_sandbox_delete_failed` warning.

## Verification and blocker

- Verified 2026-12-24: `tests/python/test_daytona_runner.py` (6 tests) with a fake transport covering config validation, upload filtering, dependency install + artifact download, non-zero exit cleanup, missing-report cleanup, and CLI provider metadata; full pytest `96 passed, 3 skipped`, Ruff clean, Convex `tsc --noEmit` clean, CTest 1/1. Native parity tests cover D1-D6 as part of the pytest run.
- NOT verified: real sandbox creation, remote process execution, artifact retrieval, native C++ build inside a Daytona image, hosted Convex/remote Sentry delivery. The SDK `2.19.0` installed into a temporary directory for an API check, which returned `AuthenticationError: unauthorized`.
- Reproducibility limit: MOSAIC's declared dependencies are lower-bounded rather than fully locked, and the selected Daytona image is account/default-image managed. `pip install .` enforces the project's Python requirement and installs declared dependencies, but it does not make transitive versions or the interpreter patch version bit-for-bit reproducible. A lockfile and pinned Daytona image are still needed for that guarantee. The C++ extension is optional; no compiler or native module is assumed remotely, so Python fallback is supported.
- Current blocker: the supplied API key was rejected by Daytona as unauthorized. Convex has a URL configured in `.env.local`, but its read-only availability query was refused because the local deployment listener was unavailable. Retry only after installing a valid Daytona key in the ignored `.env` and starting the configured Convex deployment.
