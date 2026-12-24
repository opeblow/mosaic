# Remote execution architecture (Day 3E)

## Scope

MOSAIC supports two execution providers for headless experiments:

- `local` (default): `VerticalSliceRunner(cfg, out_dir).run()` in-process; unchanged from Day 2.2/Day 3D.
- `daytona` (optional): isolated Daytona v2 Linux sandbox running the same CLI command, with real artifacts downloaded and validated locally.

Remote mode is additive. It does not alter deterministic simulation semantics, ground-truth isolation, collision thresholds, safety behavior, or protected historical/baseline outputs.

## Flow

1. CLI parses `--runner`, config, seed, memory/safety/prediction flags, `--native-mode`, `--convex/--no-convex`.
2. `ExperimentLifecycle` transitions `pending -> running`; `ObservabilityContext` includes `execution_provider`.
3. `ConvexClient.register_experiment()` computes `stable_experiment_id` from `run_id`, `scenario_id`, `seed`, `config_hash`, and `native_mode` (provider-independent).
4. For `--runner daytona`, `run_remote_experiment()`:
   - Validates exactly one Daytona credential (`DAYTONA_API_KEY` or `DAYTONA_JWT_TOKEN` + `DAYTONA_PROJECT_ID`) before SDK import or network calls.
   - Collects allowlisted project files and creates a fixed-shape `daytona.v2.Resources` sandbox (`cpu_max=cpu`, `memory_max_mib=memory_mib`, `disk_max_mib=disk_mib`).
   - Uploads files to `/mosaic/...`, ensuring all sandbox paths are absolute.
   - Installs MOSAIC with `python -m pip install --disable-pip-version-check .` using the uploaded `pyproject.toml` before launching the experiment.
   - Runs `python -m mosaic_eval.run_experiment --config /mosaic/<scenario> --out /mosaic/artifacts/daytona_run <forwarded flags> --no-convex` with `cwd=/mosaic`.
   - Downloads `ARTIFACT_KINDS` plus generated logs/reports; requires `report.json`.
   - Writes local `execution_metadata.json` with sandbox/resource metadata, source snapshot digest, and hashes for retrieved artifacts.
   - Deletes the sandbox in `finally`.
5. Local CLI validates downloaded `report.json` as `ExperimentReport`, transitions `running -> completed`, and persists metrics + artifact references to Convex once via `ExperimentRecorder.record_experiment(..., execution_provider="daytona", sandbox_id=...)`.
6. Failures emit structured stderr events, capture once via Sentry (if DSN configured), and call `record_experiment_failure`; signal interruption still maps to `interrupted` + exit `130`.

## Contracts and guarantees

- Artifact contract: `report.json`, `metadata.json`, `report.md`, `run_log.jsonl`, `runtime_log.jsonl`, `tracks.jsonl`, `predictions.jsonl`, `decisions.jsonl`, `safety.jsonl`.
- Provider metadata: `experiment_configs.host.executionProvider` and `experiment_configs.host.sandboxId` are optional Convex fields; no schema/status union change required.
- Idempotency: remote retries reuse the same `stable_experiment_id`; Convex terminal guards prevent overwriting `completed`, `failed`, or `interrupted`.
- Credential safety: secrets are excluded from sandbox `env`, `labels`, uploaded allowlist, structured events, and `DaytonaRunConfig.__repr__`.
- Native acceleration inside Daytona is not assumed; the remote command uses `--native-mode` as forwarded and Python fallback remains authoritative.
- SDK integration is pinned to Daytona Python SDK `2.19.0`. The sandbox image remains account/default-image managed, and project dependency ranges are not fully locked; this provides isolated execution but not bit-for-bit environment reproducibility yet.

## Fake-transport testing vs real verification

`DaytonaTransport` is an injectable Protocol. `tests/python/test_daytona_runner.py` uses a fake transport to prove wiring, cleanup, allowlisting, artifact validation, and event emission without network access. Those tests are unit evidence only and must never be reported as successful remote execution.

Real verification requires installing `daytona>=2,<3` (`pip install ".[daytona]"`), configuring Daytona credentials, running a lightweight scenario such as D1 end-to-end, retrieving real `report.json` from the sandbox, comparing metrics to the protected Day 2.2 baseline, and documenting the real sandbox ID and cost. As of Day 3E, this remains blocked by missing credentials and SDK installation.

### Activation check (2026-12-24)

The pinned SDK `2.19.0` was installed temporarily and a read-only Daytona v2 API check was attempted with the provided credential. The API returned `AuthenticationError: unauthorized`, so no sandbox or remote experiment was created. The configured Convex URL also failed its read-only availability query because the deployment listener refused the connection. See [Daytona activation attempt](DAYTONA_ACTIVATION_ATTEMPT.md). The prior Day 3E status above is historical.

## Known limits

- No `SIGKILL`/power-loss automatic recovery; only `SIGINT`/`SIGTERM` interruption handling.
- Real image compatibility and native C++ availability must be checked during the first credentialed run; the adapter makes no compiler or GPU assumption.
- Session/maximum sandbox limits and optional GPU availability depend on the account plan; default shape is CPU-only.
- Remote Sentry delivery and hosted Convex deployment remain separately unverified.
