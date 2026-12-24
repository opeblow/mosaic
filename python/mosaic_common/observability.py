"""Optional Sentry error monitoring and structured operational logging for MOSAIC.

Sentry is never required for simulation execution. When SENTRY_DSN is absent or
invalid, the module stays inert and only emits local structured operational logs.
"""

from __future__ import annotations

import datetime as _dt
import json
import os
import sys
from dataclasses import dataclass, field
from typing import Any

_SENSITIVE_KEY_PARTS = (
    "dsn", "secret", "password", "token", "api_key", "apikey", "authorization",
    "credential", "convex_url", "convex_deployment", "config_hash_payload",
)
_ALLOWED_CONTEXT_KEYS = (
    "run_id", "experiment_id", "scenario_id", "seed", "stage", "native_mode",
    "execution_mode", "execution_provider", "error_category", "status",
    "attempts", "artifact_count",
)


@dataclass(frozen=True)
class SentryConfig:
    dsn: str | None
    environment: str = "local"
    release: str | None = None
    traces_sample_rate: float = 0.0
    enabled: bool = True

    @classmethod
    def from_env(cls) -> SentryConfig:
        dsn = os.environ.get("SENTRY_DSN", "").strip() or None
        enabled_flag = os.environ.get("SENTRY_ENABLED", "1").strip().lower()
        enabled = enabled_flag not in ("0", "false", "no", "off")
        environment = os.environ.get("SENTRY_ENVIRONMENT", "local").strip() or "local"
        release = os.environ.get("SENTRY_RELEASE", "").strip() or None
        try:
            rate = float(os.environ.get("SENTRY_TRACES_SAMPLE_RATE", "0.0"))
        except ValueError:
            rate = 0.0
        rate = min(max(rate, 0.0), 1.0)
        return cls(
            dsn=dsn if enabled else None,
            environment=environment,
            release=release,
            traces_sample_rate=rate,
            enabled=enabled,
        )


@dataclass
class ObservabilityStatus:
    enabled: bool = False
    dsn_configured: bool = False
    dsn_valid: bool = False
    initialized: bool = False
    environment: str = "local"
    release: str | None = None
    traces_sample_rate: float = 0.0
    sdk_version: str | None = None
    init_error: str | None = None
    last_event_id: str | None = None
    captured_events: int = 0


_STATUS = ObservabilityStatus()


def sentry_status() -> ObservabilityStatus:
    return _STATUS


def validate_dsn(dsn: str | None) -> tuple[bool, str | None]:
    if not dsn:
        return False, "SENTRY_DSN not configured"
    try:
        from sentry_sdk.utils import Dsn

        parsed = Dsn(dsn)
        if not parsed.public_key or not parsed.host:
            return False, "SENTRY_DSN missing public key or host"
        return True, None
    except Exception as exc:
        return False, f"invalid SENTRY_DSN: {type(exc).__name__}"


def _scrub(value: Any) -> Any:
    if isinstance(value, dict):
        return {
            k: _scrub(v)
            for k, v in value.items()
            if not any(part in str(k).lower() for part in _SENSITIVE_KEY_PARTS)
        }
    if isinstance(value, (list, tuple)):
        return [_scrub(v) for v in value]
    if isinstance(value, str):
        for part in _SENSITIVE_KEY_PARTS:
            if part in value.lower() and ("=" in value or "://" in value or ":" in value):
                return "[redacted]"
        return value
    return value


def before_send(event: dict[str, Any], hint: dict[str, Any]) -> dict[str, Any] | None:
    """Redact sensitive keys before any event leaves the process."""
    safe = _scrub(event)
    safe.pop("breadcrumbs", None)
    return safe


@dataclass(frozen=True)
class ObservabilityContext:
    run_id: str | None = None
    experiment_id: str | None = None
    scenario_id: str | None = None
    seed: int | None = None
    stage: str | None = None
    native_mode: str | None = None
    execution_mode: str | None = None
    execution_provider: str | None = None
    error_category: str | None = None
    status: str | None = None
    attempts: int | None = None
    artifact_count: int | None = None
    tags: dict[str, str] = field(default_factory=dict)

    def as_dict(self) -> dict[str, Any]:
        raw = {
            "run_id": self.run_id,
            "experiment_id": self.experiment_id,
            "scenario_id": self.scenario_id,
            "seed": self.seed,
            "stage": self.stage,
            "native_mode": self.native_mode,
            "execution_mode": self.execution_mode,
            "execution_provider": self.execution_provider,
            "error_category": self.error_category,
            "status": self.status,
            "attempts": self.attempts,
            "artifact_count": self.artifact_count,
        }
        return {k: v for k, v in raw.items() if v is not None}

    def sentry_tags(self) -> dict[str, str]:
        tags = {
            "run_id": self.run_id,
            "experiment_id": self.experiment_id,
            "scenario": self.scenario_id,
            "seed": str(self.seed) if self.seed is not None else None,
            "stage": self.stage,
            "native_mode": self.native_mode,
            "execution_mode": self.execution_mode,
            "execution_provider": self.execution_provider,
            "error_category": self.error_category,
            "status": self.status,
        }
        tags.update(self.tags)
        return {k: str(v) for k, v in tags.items() if v is not None}


def init_sentry(config: SentryConfig | None = None, **init_kwargs: Any) -> ObservabilityStatus:
    """Initialize the official Sentry SDK only when a valid DSN is present."""
    global _STATUS
    cfg = config or SentryConfig.from_env()
    status = ObservabilityStatus(
        enabled=cfg.enabled,
        dsn_configured=bool(cfg.dsn),
        environment=cfg.environment,
        release=cfg.release,
        traces_sample_rate=cfg.traces_sample_rate,
    )
    if not cfg.enabled or not cfg.dsn:
        _STATUS = status
        return status
    valid, error = validate_dsn(cfg.dsn)
    status.dsn_valid = valid
    if not valid:
        status.init_error = error
        _STATUS = status
        return status
    try:
        import sentry_sdk

        options: dict[str, Any] = {
            "dsn": cfg.dsn,
            "environment": cfg.environment,
            "release": cfg.release,
            "traces_sample_rate": cfg.traces_sample_rate,
            "data_collection": {},
            "max_request_body_size": "never",
            "attach_stacktrace": True,
            "max_breadcrumbs": 0,
            "before_send": before_send,
        }
        options.update(init_kwargs)
        sentry_sdk.init(**options)
        status.initialized = True
        status.sdk_version = sentry_sdk.VERSION
    except Exception as exc:
        status.init_error = f"Sentry init failed: {type(exc).__name__}: {exc}"
    _STATUS = status
    return status


def capture_exception(
    exc: BaseException, context: ObservabilityContext | None = None
) -> str | None:
    """Capture an unexpected exception once, enriching it with safe context tags."""
    global _STATUS
    ctx = context or ObservabilityContext()
    if not _STATUS.initialized:
        return None
    try:
        import sentry_sdk

        with sentry_sdk.new_scope() as scope:
            for key, value in ctx.sentry_tags().items():
                scope.set_tag(key, value)
            scope.set_extra("mosaic_context", _scrub(ctx.as_dict()))
            event_id = sentry_sdk.capture_exception(exc)
            if event_id:
                _STATUS.captured_events += 1
                _STATUS.last_event_id = str(event_id)
            return str(event_id) if event_id else None
    except Exception:
        return None


_ALLOWED_EVENT_KEYS = (
    "error", "error_type", "reason", "detail",
    "sandbox_id", "sandbox_state", "region", "cpu", "memory_mib", "disk_mib",
    "uploaded_files", "execution_timeout_s", "exit_code", "duration_s", "artifacts",
)


def emit_event(
    event: str,
    severity: str = "info",
    context: ObservabilityContext | None = None,
    **extra: Any,
) -> dict[str, Any]:
    """Emit a compact structured operational JSON line to stderr (never into experiment outputs)."""
    ctx = context or ObservabilityContext()
    record: dict[str, Any] = {
        "timestamp": _dt.datetime.now(_dt.UTC).isoformat(timespec="milliseconds"),
        "severity": severity,
        "event": event,
        **_scrub(ctx.as_dict()),
    }
    safe_extra = {
        k: _scrub(v)
        for k, v in extra.items()
        if k in _ALLOWED_CONTEXT_KEYS or k in _ALLOWED_EVENT_KEYS
    }
    record.update(safe_extra)
    sys.stderr.write(json.dumps(record, sort_keys=True, default=str) + "\n")
    return record
