# Observability (Day 3D)

## Scope

Day 3D adds optional official Sentry SDK error monitoring and structured operational logging to the headless experiment CLI. Simulation logic, deterministic outputs, native acceleration, and ground-truth isolation are unchanged.

- Code: `python/mosaic_common/observability.py`, wired in `python/mosaic_eval/run_experiment.py` and `python/mosaic_common/convex_client.py`.
- Dependency: `sentry-sdk>=2.0,<4.0` in the `obs` extra of `pyproject.toml`.
- Sentry is optional: no DSN means no SDK initialization and no outbound network calls.
- Operational logs are compact JSON lines written only to `stderr`; never into `report.json`, `metadata.json`, `run_log.jsonl`, `tracks.jsonl`, `predictions.jsonl`, `decisions.jsonl`, `safety.jsonl`, or `runtime_log.jsonl`.

## Configuration

| Env var | Default | Purpose |
|---|---|---|
| `SENTRY_DSN` | unset | Official Sentry DSN; invalid or missing DSN leaves integration inert |
| `SENTRY_ENABLED` | `1` | `0`/`false`/`no`/`off` disables Sentry regardless of DSN |
| `SENTRY_ENVIRONMENT` | `local` | Sentry environment tag |
| `SENTRY_RELEASE` | unset | Sentry release tag |
| `SENTRY_TRACES_SAMPLE_RATE` | `0.0` | Clamped to `[0.0, 1.0]`; no tracing by default |

`SentryConfig.from_env()` parses these values; `validate_dsn()` uses `sentry_sdk.utils.Dsn` and rejects missing public key or host before calling `sentry_sdk.init()`. SDK version verified locally: `3.1.0` (uses `sentry_sdk.new_scope()` and `data_collection={}`; legacy `push_scope` and `send_default_pii` are absent in 3.x).

## Data hygiene

- `before_send()` scrubs any key containing `dsn`, `secret`, `password`, `token`, `api_key`, `apikey`, `authorization`, `credential`, `convex_url`, `convex_deployment`, or `config_hash_payload`, and removes `breadcrumbs`.
- Sentry init disables data collection (`data_collection={}`), sets `max_request_body_size="never"`, `max_breadcrumbs=0`, and `attach_stacktrace=True`.
- `ObservabilityContext` carries only safe fields: `run_id`, `experiment_id`, `scenario_id`, `seed`, `stage`, `native_mode`, `execution_mode`, `error_category`, `status`, `attempts`, `artifact_count`, plus explicit safe tags.
- `capture_exception()` is called only for unexpected top-level CLI exceptions; run_id, experiment_id, scenario, seed, native mode, execution mode, stage, error category, and status are attached as Sentry tags, and the full safe context is attached as `mosaic_context` extra.
- `emit_event()` writes a UTC timestamp, severity, event name, and whitelisted safe context/extra fields to `stderr`.

## Verified behavior

- Tests: `tests/python/test_observability.py`, `tests/python/test_run_experiment_observability.py`, `tests/python/test_experiment_lifecycle.py`, and expanded `tests/python/test_convex_integration.py`.
- SDK-level event construction verified with an in-memory `Transport` subclass implementing `capture_envelope`; no network calls made.
- Invalid/missing DSN verified inert (`initialized=False`, `captured_events=0`).
- CLI verified to emit `cli_started`, `simulation_started`, `simulation_completed`, `convex_persistence_result`, `simulation_failed`, and `simulation_interrupted` JSON lines with correct safe context.
- Remote Sentry delivery is verified with `sentry-sdk 3.1.0` against a configured DSN: envelope delivered to project `4512136300593232` (`event_id daeed2a807544299af611ce0ab8448e3`, flushed without transport errors).
