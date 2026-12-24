from __future__ import annotations

import json

import pytest
from mosaic_common import observability as obs


def _reset_status(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(obs, "_STATUS", obs.ObservabilityStatus())


def test_sentry_config_from_env(monkeypatch: pytest.MonkeyPatch) -> None:
    for key in (
        "SENTRY_DSN",
        "SENTRY_ENABLED",
        "SENTRY_ENVIRONMENT",
        "SENTRY_RELEASE",
        "SENTRY_TRACES_SAMPLE_RATE",
    ):
        monkeypatch.delenv(key, raising=False)
    cfg = obs.SentryConfig.from_env()
    assert cfg.dsn is None
    assert cfg.environment == "local"
    assert cfg.traces_sample_rate == 0.0
    monkeypatch.setenv("SENTRY_DSN", "https://public@example.invalid/1")
    monkeypatch.setenv("SENTRY_ENVIRONMENT", "ci")
    monkeypatch.setenv("SENTRY_RELEASE", "mosaic@0.1.0")
    monkeypatch.setenv("SENTRY_TRACES_SAMPLE_RATE", "2.5")
    cfg = obs.SentryConfig.from_env()
    assert cfg.dsn == "https://public@example.invalid/1"
    assert cfg.environment == "ci"
    assert cfg.release == "mosaic@0.1.0"
    assert cfg.traces_sample_rate == 1.0
    monkeypatch.setenv("SENTRY_ENABLED", "0")
    assert obs.SentryConfig.from_env().dsn is None


def test_validate_dsn() -> None:
    valid, error = obs.validate_dsn(None)
    assert valid is False
    assert error == "SENTRY_DSN not configured"
    valid, error = obs.validate_dsn("not-a-dsn")
    assert valid is False
    assert error is not None
    valid, error = obs.validate_dsn("https://public@example.invalid/1")
    assert valid is True
    assert error is None


def test_init_sentry_inert_without_dsn(monkeypatch: pytest.MonkeyPatch) -> None:
    _reset_status(monkeypatch)
    status = obs.init_sentry(obs.SentryConfig(dsn=None))
    assert status.initialized is False
    assert status.dsn_configured is False
    assert obs.capture_exception(RuntimeError("ignored")) is None
    assert obs.sentry_status().captured_events == 0


def test_init_sentry_invalid_dsn(monkeypatch: pytest.MonkeyPatch) -> None:
    _reset_status(monkeypatch)
    status = obs.init_sentry(obs.SentryConfig(dsn="invalid-dsn"))
    assert status.initialized is False
    assert status.dsn_valid is False
    assert status.init_error is not None


def test_sentry_event_construction_and_redaction(monkeypatch: pytest.MonkeyPatch) -> None:
    from sentry_sdk.transport import Transport

    _reset_status(monkeypatch)
    sent: list[dict[str, object]] = []

    class MemoryTransport(Transport):
        def capture_envelope(self, envelope: object) -> None:
            event = envelope.get_event()
            if event is not None:
                sent.append(event)

    status = obs.init_sentry(
        obs.SentryConfig(
            dsn="https://public@example.invalid/1", environment="test", traces_sample_rate=0.0
        ),
        transport=MemoryTransport,
        default_integrations=False,
    )
    assert status.initialized is True
    assert status.sdk_version is not None
    ctx = obs.ObservabilityContext(
        run_id="run-1",
        experiment_id="mosaic_abc",
        scenario_id="D1_bus_occluded_pedestrian",
        seed=7,
        stage="simulation",
        native_mode="auto",
        execution_mode="native",
        error_category="RuntimeError",
        status="failed",
        tags={"sentry_secret": "ignored"},
    )
    event_id = obs.capture_exception(RuntimeError("boom"), ctx)
    assert event_id is not None
    assert obs.sentry_status().captured_events == 1
    assert len(sent) == 1
    event = sent[0]
    assert event["tags"]["run_id"] == "run-1"
    assert event["tags"]["experiment_id"] == "mosaic_abc"
    assert event["tags"]["scenario"] == "D1_bus_occluded_pedestrian"
    assert event["tags"]["stage"] == "simulation"
    assert "sentry_secret" not in event["tags"]
    assert event["extra"]["mosaic_context"]["seed"] == 7
    assert "breadcrumbs" not in event


def test_before_send_redacts_secrets() -> None:
    event = {
        "message": "failed with SENTRY_DSN=https://secret@example.invalid/1",
        "extra": {
            "api_key": "abc",
            "CONVEX_DEPLOYMENT": "anonymous:dev",
            "safe": "ok",
        },
        "breadcrumbs": [{"message": "crumb"}],
    }
    safe = obs.before_send(event, {})
    assert safe is not None
    assert safe["extra"] == {"safe": "ok"}
    assert "breadcrumbs" not in safe
    assert "https://secret@example.invalid/1" not in safe["message"]


def test_emit_event_writes_safe_json_to_stderr(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    _reset_status(monkeypatch)
    ctx = obs.ObservabilityContext(
        run_id="run-1", experiment_id="mosaic_abc", scenario_id="D1", seed=42, stage="cli_start"
    )
    record = obs.emit_event(
        "simulation_started",
        context=ctx,
        status="running",
        sentry_dsn="https://secret@example.invalid/1",
        dropped_field="ignored",
    )
    captured = capsys.readouterr()
    assert captured.out == ""
    line = json.loads(captured.err.strip())
    assert line == record
    assert line["event"] == "simulation_started"
    assert line["severity"] == "info"
    assert line["run_id"] == "run-1"
    assert line["experiment_id"] == "mosaic_abc"
    assert line["status"] == "running"
    assert "sentry_dsn" not in line
    assert "dropped_field" not in line
    assert line["timestamp"].endswith("+00:00")
