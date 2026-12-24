"""CLI entry point for headless MOSAIC experiments."""

from __future__ import annotations

import argparse
import json
import signal
from dataclasses import replace
from pathlib import Path
from typing import Any

from mosaic_common import load_scenario
from mosaic_common.convex_client import (
    ARTIFACT_KINDS,
    ConvexClient,
    ConvexConfig,
    ExperimentRecorder,
    stable_experiment_id,
)
from mosaic_common.errors import MosaicError
from mosaic_common.native import native_available, native_load_error
from mosaic_common.observability import (
    ObservabilityContext,
    capture_exception,
    emit_event,
    init_sentry,
)
from mosaic_common.types import ExperimentReport

from mosaic_eval.daytona_runner import run_remote_experiment
from mosaic_eval.lifecycle import ExperimentLifecycle, ExperimentState
from mosaic_eval.runner import VerticalSliceRunner


class ExperimentInterrupted(MosaicError):
    """Raised when a termination signal interrupts an in-flight experiment."""


class NativeExecutionModeError(MosaicError):
    """The requested native execution mode cannot be honored."""


def artifact_manifest(out_dir: Path) -> dict[str, dict[str, Any]]:
    manifest: dict[str, dict[str, Any]] = {}
    for name in ARTIFACT_KINDS:
        path = Path(out_dir) / name
        if path.is_file():
            manifest[name] = {"size_bytes": path.stat().st_size}
    return manifest


def _register_signal_handlers(lifecycle: ExperimentLifecycle) -> Any:
    def handler(signum: int, _frame: Any) -> None:
        if lifecycle.is_terminal:
            return
        lifecycle.transition(ExperimentState.INTERRUPTED, "signal", f"signal_{signum}")
        raise ExperimentInterrupted(f"experiment interrupted by signal {signum}")

    previous: dict[int, Any] = {}
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            previous[sig] = signal.signal(sig, handler)
        except (ValueError, OSError, AttributeError):
            pass
    return previous


def _restore_signal_handlers(previous: dict[int, Any]) -> None:
    for sig, handler in previous.items():
        try:
            signal.signal(sig, handler)
        except (ValueError, OSError, AttributeError):
            pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run a headless MOSAIC experiment")
    parser.add_argument("--config", required=True, help="Path to scenario YAML/JSON")
    parser.add_argument("--out", required=True, help="Output directory for logs and report")
    parser.add_argument("--seed", type=int, default=None, help="Override scenario seed")
    parser.add_argument(
        "--mode", choices=["open_loop", "closed_loop"], default=None, help="Override autonomy mode"
    )
    memory_group = parser.add_mutually_exclusive_group()
    memory_group.add_argument(
        "--memory",
        dest="memory",
        action="store_true",
        default=None,
        help="Enable world-model memory",
    )
    memory_group.add_argument(
        "--no-memory", dest="memory", action="store_false", help="Disable world-model memory"
    )
    safety_group = parser.add_mutually_exclusive_group()
    safety_group.add_argument(
        "--safety-monitor",
        dest="safety_monitor",
        action="store_true",
        default=None,
        help="Enable safety monitor",
    )
    safety_group.add_argument("--no-safety-monitor", dest="safety_monitor", action="store_false")
    parser.add_argument(
        "--prediction-model",
        choices=["cv", "ctrv", "lane_following"],
        default=None,
        help="Override prediction model",
    )
    parser.add_argument(
        "--desired-speed", type=float, default=None, help="Override desired speed (m/s)"
    )
    convex_group = parser.add_mutually_exclusive_group()
    convex_group.add_argument(
        "--convex",
        dest="convex",
        action="store_true",
        default=None,
        help="Enable best-effort Convex persistence if configured",
    )
    convex_group.add_argument(
        "--no-convex", dest="convex", action="store_false", help="Disable Convex persistence"
    )
    parser.add_argument(
        "--native-mode",
        choices=["auto", "native", "python"],
        default="auto",
        help="Native acceleration selection: auto, require native, or force Python",
    )
    parser.add_argument(
        "--runner",
        choices=["local", "daytona"],
        default="local",
        help="Execution provider: local (default) or optional Daytona v2 sandbox",
    )
    args = parser.parse_args(argv)

    init_sentry()
    cfg = load_scenario(args.config)
    updates: dict[str, object] = {}
    if args.seed is not None:
        updates["seed"] = args.seed
    if args.memory is not None:
        updates["memory_enabled"] = args.memory
    autonomy_updates: dict[str, object] = {}
    if args.mode is not None:
        autonomy_updates["mode"] = args.mode
    if args.prediction_model is not None:
        autonomy_updates["prediction_model"] = args.prediction_model
    if args.desired_speed is not None:
        autonomy_updates["desired_speed_m_s"] = args.desired_speed
    if args.safety_monitor is not None:
        autonomy_updates["safety_monitor_enabled"] = args.safety_monitor
    if autonomy_updates:
        updates["autonomy"] = cfg.autonomy.model_copy(update=autonomy_updates)
    if updates:
        cfg = cfg.model_copy(update=updates)

    run_id = f"run_{cfg.scenario_id}_{cfg.seed}"
    report_template = ExperimentReport(
        run_id=run_id,
        scenario_id=cfg.scenario_id,
        seed=cfg.seed,
        config_hash=cfg.config_hash(),
        num_frames=0,
        duration_s=0.0,
    )
    stable_id = stable_experiment_id(report_template, native_mode=args.native_mode)
    lifecycle = ExperimentLifecycle(
        run_id=run_id,
        experiment_id=stable_id,
        scenario_id=cfg.scenario_id,
        seed=cfg.seed,
        native_mode=args.native_mode,
    )
    execution_mode = "not_started"
    ctx = ObservabilityContext(
        run_id=run_id,
        experiment_id=stable_id,
        scenario_id=cfg.scenario_id,
        seed=cfg.seed,
        stage="cli_start",
        native_mode=args.native_mode,
        execution_mode=execution_mode,
        execution_provider=args.runner,
    )
    emit_event(
        "cli_started",
        context=ctx,
        status=lifecycle.state.value,
        execution_provider=args.runner,
    )
    recorder = (
        ExperimentRecorder(ConvexClient(ConvexConfig(url=None, enabled=False)))
        if args.convex is False
        else ExperimentRecorder()
    )
    out_dir = Path(args.out)
    previous_handlers = _register_signal_handlers(lifecycle)
    try:
        lifecycle.transition(ExperimentState.RUNNING, "simulation")
        emit_event(
            "simulation_started",
            context=replace(ctx, stage=lifecycle.stage, status=lifecycle.state.value),
        )
        sandbox_id: str | None = None
        if args.runner == "daytona":
            remote_args = ["--native-mode", args.native_mode, "--no-convex"]
            if args.seed is not None:
                remote_args += ["--seed", str(args.seed)]
            if args.mode is not None:
                remote_args += ["--mode", args.mode]
            if args.memory is not None:
                remote_args += ["--memory" if args.memory else "--no-memory"]
            if args.safety_monitor is not None:
                remote_args += [
                    "--safety-monitor" if args.safety_monitor else "--no-safety-monitor"
                ]
            if args.prediction_model is not None:
                remote_args += ["--prediction-model", args.prediction_model]
            if args.desired_speed is not None:
                remote_args += ["--desired-speed", str(args.desired_speed)]
            remote = run_remote_experiment(
                Path(args.config),
                out_dir,
                remote_args,
                sandbox_id_prefix=stable_id,
            )
            sandbox_id = remote.sandbox_id
            ctx = replace(
                ctx,
                tags={**ctx.tags, "sandbox_id": sandbox_id, "execution_provider": "daytona"},
            )
            report = ExperimentReport.model_validate_json(
                (out_dir / "report.json").read_text(encoding="utf-8")
            )
        else:
            if args.native_mode == "native" and not native_available():
                execution_mode = "unavailable"
                reason = native_load_error() or "native extension is not installed"
                raise NativeExecutionModeError(
                    "--native-mode native requires a loadable mosaic_native extension; "
                    f"{reason}. Build cpp/mosaic_native for this Python/runtime or use "
                    "--native-mode auto/python."
                )
            report = VerticalSliceRunner(cfg, out_dir, native_mode=args.native_mode).run()
        provenance = report.metadata.get("execution_provenance", {})
        execution_mode = str(provenance.get("actual_execution_mode", "not_reported"))
        ctx = replace(ctx, execution_mode=execution_mode)
        lifecycle.transition(ExperimentState.COMPLETED, "simulation")
        emit_event(
            "simulation_completed",
            context=replace(ctx, stage=lifecycle.stage, status=lifecycle.state.value),
            execution_provider=args.runner,
            sandbox_id=sandbox_id,
            execution_provenance=provenance,
        )
        persistence = recorder.record_experiment(
            report,
            out_dir,
            config_dict=cfg.model_dump(mode="json"),
            native_mode=args.native_mode,
            execution_provider=args.runner,
            sandbox_id=sandbox_id,
            execution_provenance=provenance,
        )
        emit_event(
            "convex_persistence_result",
            context=replace(ctx, stage=lifecycle.stage, status=lifecycle.state.value),
            status=lifecycle.state.value,
            persisted=bool(persistence.get("persisted")),
            attempts=persistence.get("attempts"),
            artifact_count=persistence.get("artifactCount"),
            reason=persistence.get("reason"),
        )
        print(json.dumps(report.metrics, indent=2, sort_keys=True))
        return 0
    except ExperimentInterrupted as exc:
        emit_event(
            "simulation_interrupted",
            severity="warning",
            context=replace(ctx, stage=lifecycle.stage, status=lifecycle.state.value),
            status=ExperimentState.INTERRUPTED.value,
            reason=str(exc),
        )
        recorder.record_experiment_failure(
            stable_id, "interrupted", exc, status="interrupted"
        )
        return 130
    except Exception as exc:
        if not lifecycle.is_terminal:
            lifecycle.transition(ExperimentState.FAILED, "simulation", type(exc).__name__)
        failure_ctx = replace(
            ctx,
            stage=lifecycle.stage,
            native_mode=args.native_mode,
            execution_mode=execution_mode,
            error_category=type(exc).__name__,
            status=lifecycle.state.value,
        )
        capture_exception(exc, failure_ctx)
        emit_event(
            "simulation_failed",
            severity="error",
            context=failure_ctx,
            status=lifecycle.state.value,
            error_type=type(exc).__name__,
            error=str(exc)[:500],
            artifact_count=len(artifact_manifest(out_dir)),
        )
        recorder.record_experiment_failure(stable_id, "simulation", exc)
        raise
    finally:
        _restore_signal_handlers(previous_handlers)


if __name__ == "__main__":
    raise SystemExit(main())
