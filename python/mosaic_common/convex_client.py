"""Optional Convex backend integration for MOSAIC experiment persistence.

Uses the Convex HTTP API via the Python standard library so the simulation engine
has no hard dependency on any Convex SDK. All network calls are best-effort:
failures are logged and never prevent local simulation from completing.
"""

from __future__ import annotations

import hashlib
import json
import os
import platform
import sys
import traceback
import urllib.error
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from mosaic_common.types import ExperimentReport

ARTIFACT_KINDS = ("report.json", "metadata.json", "run_log.jsonl", "runtime_log.jsonl")


class ConvexError(RuntimeError):
    """Base class for Convex integration errors."""


class ConvexUnavailableError(ConvexError):
    """Raised when no deployment is configured or the backend is unreachable."""


class ConvexValidationError(ConvexError):
    """Raised when a Convex function rejects input data."""


@dataclass(frozen=True)
class ConvexConfig:
    url: str | None
    timeout_s: float = 3.0
    enabled: bool = True

    @classmethod
    def from_env(cls) -> ConvexConfig:
        raw = os.environ.get("MOSAIC_CONVEX_URL") or os.environ.get("CONVEX_URL")
        if not raw:
            env_local = Path(__file__).resolve().parents[2] / ".env.local"
            if env_local.is_file():
                for line in env_local.read_text(encoding="utf-8").splitlines():
                    if line.startswith("CONVEX_URL="):
                        raw = line.split("=", 1)[1].strip().strip('"').strip("'")
                        break
        url = raw.strip().rstrip("/") if raw else None
        enabled_flag = os.environ.get("MOSAIC_CONVEX_ENABLED", "1").strip().lower()
        enabled = enabled_flag not in ("0", "false", "no", "off")
        try:
            timeout_s = float(os.environ.get("MOSAIC_CONVEX_TIMEOUT_S", "3.0"))
        except ValueError:
            timeout_s = 3.0
        return cls(url=url if enabled else None, timeout_s=max(0.1, timeout_s), enabled=enabled)


def _drop_none(args: dict[str, Any]) -> dict[str, Any]:
    return {k: v for k, v in args.items() if v is not None}


def _log_event(event: str, **fields: Any) -> None:
    from mosaic_common.observability import emit_event

    severity = "error" if "error" in fields else "info"
    emit_event(event, severity=severity, **fields)


def stable_experiment_id(
    report: ExperimentReport,
    native_mode: str = "auto",
) -> str:
    payload = "|".join(
        (
            report.run_id,
            report.scenario_id,
            str(report.seed),
            report.config_hash,
            native_mode,
        )
    )
    return "mosaic_" + hashlib.sha256(payload.encode("utf-8")).hexdigest()[:24]


def _metrics_hash(report: ExperimentReport) -> str:
    payload = json.dumps(
        {
            "run_id": report.run_id,
            "scenario_id": report.scenario_id,
            "seed": report.seed,
            "config_hash": report.config_hash,
            "metrics": report.metrics,
        },
        sort_keys=True,
        separators=(",", ":"),
        default=str,
    )
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def _file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


class ConvexClient:
    """Minimal synchronous client for Convex public query/mutation HTTP endpoints."""

    def __init__(self, config: ConvexConfig | None = None) -> None:
        self.config = config or ConvexConfig.from_env()

    @property
    def configured(self) -> bool:
        return bool(self.config.url)

    def call(self, path: str, args: dict[str, Any], kind: str = "mutation") -> Any:
        if kind not in ("query", "mutation", "action"):
            raise ConvexValidationError(f"invalid call kind: {kind}")
        if not self.config.url:
            raise ConvexUnavailableError("no Convex URL configured")
        endpoint = f"{self.config.url}/api/{kind}"
        body = json.dumps({"path": path, "args": args}, default=str).encode("utf-8")
        req = urllib.request.Request(
            endpoint,
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=self.config.timeout_s) as resp:
                payload = json.loads(resp.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            raise ConvexUnavailableError(f"Convex request to {path} failed: {exc}") from exc
        except json.JSONDecodeError as exc:
            raise ConvexUnavailableError(f"invalid JSON from Convex {path}: {exc}") from exc
        status = payload.get("status")
        if status == "success":
            return payload.get("value")
        message = str(payload.get("errorMessage") or payload.get("error") or "unknown error")
        if "Validator error" in message or "ArgumentValidationError" in message:
            raise ConvexValidationError(f"{path}: {message}")
        raise ConvexError(f"{path}: {message}")

    def is_available(self) -> bool:
        if not self.configured:
            return False
        try:
            self.call("experiments:listExperiments", {"limit": 1}, kind="query")
            return True
        except ConvexError as exc:
            _log_event("convex_availability_check", ok=False, error=str(exc))
            return False


class ExperimentRecorder:
    """Best-effort persistence of real MOSAIC experiment reports into Convex."""

    def __init__(self, client: ConvexClient | None = None) -> None:
        self.client = client or ConvexClient()

    def register(
        self,
        report: ExperimentReport,
        native_mode: str = "auto",
        timestamp_ms: int | None = None,
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        return self.client.call(
            "experiments:registerExperiment",
            _drop_none({
                "stableId": stable_experiment_id(report, native_mode),
                "runId": report.run_id,
                "scenarioId": report.scenario_id,
                "scenarioName": report.metadata.get("scenario_name"),
                "seed": report.seed,
                "configHash": report.config_hash,
                "mode": report.metadata.get("autonomy_mode", "closed_loop"),
                "nativeMode": native_mode,
                "timestamp": ts,
            }),
        )

    def record_config(
        self,
        report: ExperimentReport,
        config_dict: dict[str, Any],
        native_mode: str = "auto",
        timestamp_ms: int | None = None,
        execution_provider: str | None = None,
        sandbox_id: str | None = None,
        execution_provenance: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        autonomy = config_dict.get("autonomy", {})
        provenance = execution_provenance or report.metadata.get("execution_provenance", {})
        native_version = provenance.get("native_extension_version")
        has_execution_provenance = (
            execution_provenance is not None or "execution_provenance" in report.metadata
        )
        if native_version is None and not has_execution_provenance:
            try:
                from mosaic_common.native import native_version as _nv

                native_version = _nv()
            except Exception:
                native_version = None
        return self.client.call(
            "experiments:recordConfig",
            _drop_none({
                "stableId": stable_experiment_id(report, native_mode),
                "scenarioId": report.scenario_id,
                "scenarioName": report.metadata.get("scenario_name"),
                "configHash": report.config_hash,
                "seed": report.seed,
                "mode": report.metadata.get("autonomy_mode", "closed_loop"),
                "predictionModel": autonomy.get("prediction_model"),
                "memoryEnabled": report.metadata.get("memory_enabled"),
                "safetyMonitorEnabled": report.metadata.get("safety_monitor_enabled"),
                "desiredSpeedMS": autonomy.get("desired_speed_m_s"),
                "nativeMode": native_mode,
                "config": config_dict,
                "host": _drop_none({
                    "platform": platform.platform(),
                    "pythonVersion": sys.version.split()[0],
                    "nativeVersion": native_version,
                    "executionProvider": execution_provider,
                    "sandboxId": sandbox_id,
                    "requestedNativeMode": provenance.get("requested_native_mode", native_mode),
                    "actualExecutionMode": provenance.get("actual_execution_mode"),
                    "nativeExtensionLoaded": provenance.get("native_extension_loaded"),
                    "nativeOperationsInvoked": provenance.get("native_operations_invoked"),
                    "pythonOperationsInvoked": provenance.get("python_operations_invoked"),
                    "pythonFallbackUsed": provenance.get("python_fallback_used"),
                    "fallbackReason": provenance.get("fallback_reason"),
                }),
                "recordedAt": ts,
            }),
        )

    def upsert_scenario(
        self,
        scenario_id: str,
        config_hash: str,
        scenario_name: str | None = None,
        tags: list[str] | None = None,
        timestamp_ms: int | None = None,
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        return self.client.call(
            "experiments:upsertScenarioMetadata",
            _drop_none({
                "scenarioId": scenario_id,
                "scenarioName": scenario_name,
                "configHash": config_hash,
                "tags": tags or [],
                "timestamp": ts,
            }),
        )

    def update_status(
        self,
        stable_id: str,
        status: str,
        stage: str,
        message: str | None = None,
        timestamp_ms: int | None = None,
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        return self.client.call(
            "experiments:updateStatus",
            _drop_none({
                "stableId": stable_id,
                "status": status,
                "stage": stage,
                "message": message,
                "timestamp": ts,
            }),
        )

    def publish_metrics(
        self,
        report: ExperimentReport,
        native_mode: str = "auto",
        timestamp_ms: int | None = None,
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        runtime = report.diagnostics.get("runtime")
        runtime_arg = None
        if isinstance(runtime, dict):
            keys = ("mean_tick_ms", "p95_tick_ms", "max_tick_ms", "wall_time_ms")
            if all(isinstance(runtime.get(k), (int, float)) for k in keys):
                runtime_arg = {k: float(runtime[k]) for k in keys}
        warnings = [str(w) for w in report.diagnostics.get("warnings", [])]
        return self.client.call(
            "experiments:publishMetrics",
            _drop_none({
                "stableId": stable_experiment_id(report, native_mode),
                "numFrames": report.num_frames,
                "durationS": report.duration_s,
                "metrics": {k: float(v) for k, v in report.metrics.items()},
                "warnings": warnings,
                "runtime": runtime_arg,
                "metricsHash": _metrics_hash(report),
                "timestamp": ts,
            }),
        )

    def record_failure(
        self,
        stable_id: str,
        stage: str,
        exc: BaseException,
        timestamp_ms: int | None = None,
        status: str = "failed",
    ) -> dict[str, Any]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        excerpt = "".join(
            traceback.format_exception(type(exc), exc, exc.__traceback__)
        )[-4000:]
        return self.client.call(
            "experiments:recordFailure",
            _drop_none(
                {
                    "stableId": stable_id,
                    "error": {
                        "stage": stage,
                        "exceptionType": type(exc).__name__,
                        "message": str(exc) or type(exc).__name__,
                        "tracebackExcerpt": excerpt,
                    },
                    "status": status if status != "failed" else None,
                    "timestamp": ts,
                }
            ),
        )

    def register_artifacts(
        self,
        report: ExperimentReport,
        out_dir: Path,
        native_mode: str = "auto",
        timestamp_ms: int | None = None,
    ) -> list[dict[str, Any]]:
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        stable_id = stable_experiment_id(report, native_mode)
        results = []
        for name in ARTIFACT_KINDS:
            path = Path(out_dir) / name
            if not path.is_file():
                continue
            results.append(
                self.client.call(
                    "experiments:registerArtifact",
                    {
                        "stableId": stable_id,
                        "kind": name,
                        "relativePath": name,
                        "sha256": _file_sha256(path),
                        "sizeBytes": path.stat().st_size,
                        "timestamp": ts,
                    },
                )
            )
        return results

    def record_experiment(
        self,
        report: ExperimentReport,
        out_dir: Path,
        config_dict: dict[str, Any],
        native_mode: str = "auto",
        timestamp_ms: int | None = None,
        execution_provider: str | None = None,
        sandbox_id: str | None = None,
        execution_provenance: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        """Best-effort end-to-end persistence. Never raises on backend failure."""
        import time

        ts = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        if not self.client.configured:
            return {"persisted": False, "reason": "not_configured"}
        stable_id = stable_experiment_id(report, native_mode)
        try:
            reg = self.register(report, native_mode=native_mode, timestamp_ms=ts)
            try:
                existing = self.get_experiment(stable_id)
            except ConvexError:
                existing = None
            if existing and existing["experiment"]["status"] in (
                "completed",
                "failed",
                "interrupted",
            ):
                existing_status = existing["experiment"]["status"]
                result = {
                    "persisted": existing_status == "completed",
                    "stableId": stable_id,
                    "created": False,
                    "attempts": reg["attempts"],
                    "experimentId": reg["experimentId"],
                    "alreadyTerminal": True,
                    "existingStatus": existing_status,
                    "artifactCount": len(existing["artifacts"]),
                }
                _log_event("convex_experiment_idempotent", **result)
                return result
            self.upsert_scenario(
                report.scenario_id,
                report.config_hash,
                scenario_name=report.metadata.get("scenario_name"),
                tags=[report.metadata.get("autonomy_mode", "closed_loop")],
                timestamp_ms=ts,
            )
            self.record_config(
                report,
                config_dict,
                native_mode=native_mode,
                timestamp_ms=ts,
                execution_provider=execution_provider,
                sandbox_id=sandbox_id,
                execution_provenance=execution_provenance,
            )
            self.update_status(stable_id, "running", "simulation", timestamp_ms=ts)
            artifacts = self.register_artifacts(
                report, out_dir, native_mode=native_mode, timestamp_ms=ts
            )
            metrics = self.publish_metrics(
                report, native_mode=native_mode, timestamp_ms=ts
            )
            completed = self.update_status(
                stable_id, "completed", "metrics_published", timestamp_ms=ts
            )
            result = {
                "persisted": True,
                "stableId": stable_id,
                "created": reg["created"],
                "attempts": reg["attempts"],
                "experimentId": reg["experimentId"],
                "metricsId": metrics["metricsId"],
                "artifactCount": len(artifacts),
                "completedTransition": completed["transitioned"],
            }
            _log_event("convex_experiment_persisted", **result)
            return result
        except ConvexError as exc:
            _log_event(
                "convex_experiment_failed",
                stableId=stable_id,
                errorType=type(exc).__name__,
                error=str(exc),
            )
            return {"persisted": False, "stableId": stable_id, "error": str(exc)}

    def record_experiment_failure(
        self,
        stable_id: str,
        stage: str,
        exc: BaseException,
        timestamp_ms: int | None = None,
        status: str = "failed",
    ) -> dict[str, Any]:
        if not self.client.configured:
            return {"persisted": False, "reason": "not_configured"}
        try:
            try:
                existing = self.get_experiment(stable_id)
            except ConvexError:
                existing = None
            current_status = existing["experiment"]["status"] if existing else None
            if current_status is None:
                return {"persisted": False, "reason": "not_registered", "stableId": stable_id}
            if current_status in ("completed", "failed", "interrupted"):
                return {
                    "persisted": False,
                    "reason": "already_terminal",
                    "stableId": stable_id,
                    "existingStatus": current_status,
                }
            self.update_status(stable_id, "running", "startup", timestamp_ms=timestamp_ms)
            result = self.record_failure(
                stable_id, stage, exc, timestamp_ms=timestamp_ms, status=status
            )
            return {"persisted": True, **result}
        except ConvexError as err:
            _log_event(
                "convex_failure_record_failed",
                stableId=stable_id,
                errorType=type(err).__name__,
                error=str(err),
            )
            return {"persisted": False, "error": str(err)}

    def get_experiment(self, stable_id: str) -> Any:
        return self.client.call("experiments:getExperiment", {"stableId": stable_id}, "query")

    def get_metrics(self, stable_id: str) -> Any:
        return self.client.call("experiments:getMetrics", {"stableId": stable_id}, "query")

    def list_experiments(
        self,
        scenario_id: str | None = None,
        status: str | None = None,
        limit: int = 25,
    ) -> Any:
        args: dict[str, Any] = {"limit": limit}
        if scenario_id is not None:
            args["scenarioId"] = scenario_id
        if status is not None:
            args["status"] = status
        return self.client.call("experiments:listExperiments", args, "query")

    def list_scenarios(self, limit: int = 50) -> Any:
        return self.client.call("experiments:listScenarioMetadata", {"limit": limit}, "query")
