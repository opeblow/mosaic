from __future__ import annotations

from typing import Any

import pytest
from mosaic_common import (
    Decision,
    EgoOdometry,
    Pose2D,
    PredictionSet,
    WorldState,
)
from mosaic_common.config import load_scenario
from mosaic_eval import run_experiment as cli
from mosaic_eval.runner import VerticalSliceRunner
from mosaic_planning import trajectory
from mosaic_planning.costs import evaluate_candidate
from mosaic_planning.trajectory import TrajectoryPlanner


def _inputs() -> tuple[WorldState, PredictionSet, Decision]:
    world = WorldState(
        run_id="native-mode-test",
        frame_id=0,
        timestamp_s=0.0,
        ego=EgoOdometry(
            run_id="native-mode-test",
            frame_id=0,
            timestamp_s=0.0,
            pose=Pose2D(x_m=0.0, y_m=0.0),
            speed_m_s=3.0,
        ),
        objects=[],
    )
    predictions = PredictionSet(
        run_id=world.run_id, frame_id=0, timestamp_s=0.0, predictions=[]
    )
    decision = Decision(
        run_id=world.run_id,
        frame_id=0,
        timestamp_s=0.0,
        state="CRUISE",
        reason="test",
        target_speed_m_s=5.0,
        risk=0.0,
    )
    return world, predictions, decision


def _python_batch(
    candidates: list[Any], world: WorldState, predictions: PredictionSet, decision: Decision,
    lanes: tuple[float, ...], *, ego_dims: tuple[float, float], safety_margin_m: float,
) -> list[dict[str, Any]]:
    return [
        evaluate_candidate(
            candidate,
            world,
            predictions,
            decision,
            lanes,
            ego_dims=ego_dims,
            safety_margin_m=safety_margin_m,
        )
        for candidate in candidates
    ]


def test_python_mode_bypasses_native_dispatch(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        trajectory,
        "native_available",
        lambda: pytest.fail("Python mode must not probe or dispatch to native"),
    )
    monkeypatch.setattr(
        trajectory,
        "evaluate_candidates_native",
        lambda *args, **kwargs: pytest.fail("Python mode invoked native evaluator"),
    )
    planner = TrajectoryPlanner(use_native=False)
    planner.plan(*_inputs())
    provenance = planner.execution_provenance
    assert provenance["requested_native_mode"] == "python"
    assert provenance["actual_execution_mode"] == "python"
    assert provenance["native_operations_invoked"] == 0
    assert provenance["python_fallback_used"] is False


def test_native_mode_invokes_native_batch(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[int] = []
    monkeypatch.setattr(trajectory, "native_available", lambda: True)

    def native_batch(candidates: list[Any], *args: Any, **kwargs: Any) -> list[dict[str, Any]]:
        calls.append(len(candidates))
        return _python_batch(candidates, *args, **kwargs)

    monkeypatch.setattr(trajectory, "evaluate_candidates_native", native_batch)
    planner = TrajectoryPlanner(use_native=True)
    planner.plan(*_inputs())
    assert calls and calls[0] > 0
    provenance = planner.execution_provenance
    assert provenance["actual_execution_mode"] == "native"
    assert provenance["native_operations_invoked"] == calls[0]
    assert provenance["python_operations_invoked"] == 0
    assert provenance["python_fallback_used"] is False


@pytest.mark.parametrize("load_error", [None, "load RuntimeError: ABI initialization failed"])
def test_native_mode_fails_when_extension_unavailable_or_initialization_fails(
    monkeypatch: pytest.MonkeyPatch, load_error: str | None
) -> None:
    monkeypatch.setattr(trajectory, "native_available", lambda: False)
    monkeypatch.setattr(trajectory, "native_load_error", lambda: load_error)
    monkeypatch.setattr(
        trajectory,
        "evaluate_candidate_native",
        lambda *args, **kwargs: pytest.fail("required native mode fell back to Python"),
        raising=False,
    )
    planner = TrajectoryPlanner(use_native=True)
    with pytest.raises(RuntimeError, match="native execution was required"):
        planner.plan(*_inputs())
    assert planner.python_operations_invoked == 0


def test_native_mode_does_not_fallback_after_native_call_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(trajectory, "native_available", lambda: True)
    monkeypatch.setattr(
        trajectory,
        "evaluate_candidates_native",
        lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError("native init failed")),
    )
    planner = TrajectoryPlanner(use_native=True)
    with pytest.raises(RuntimeError, match="candidate evaluation failed"):
        planner.plan(*_inputs())
    assert planner.python_operations_invoked == 0
    assert planner.python_fallback_used is False


def test_auto_mode_records_native_selection(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(trajectory, "native_available", lambda: True)
    monkeypatch.setattr(trajectory, "evaluate_candidates_native", _python_batch)
    planner = TrajectoryPlanner(use_native=None)
    planner.plan(*_inputs())
    assert planner.execution_provenance["requested_native_mode"] == "auto"
    assert planner.execution_provenance["actual_execution_mode"] == "native"


def test_auto_fallback_is_counted_and_has_reason(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(trajectory, "native_available", lambda: False)
    monkeypatch.setattr(trajectory, "native_load_error", lambda: "extension missing")
    planner = TrajectoryPlanner(use_native=None)
    planner.plan(*_inputs())
    provenance = planner.execution_provenance
    assert provenance["actual_execution_mode"] == "python"
    assert provenance["python_fallback_used"] is True
    assert provenance["fallback_reason"] == "extension missing"
    assert provenance["python_operations_invoked"] > 0


def test_auto_native_error_falls_back_with_explicit_provenance(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(trajectory, "native_available", lambda: True)
    monkeypatch.setattr(
        trajectory,
        "evaluate_candidates_native",
        lambda *args, **kwargs: (_ for _ in ()).throw(ValueError("bad native input")),
    )
    planner = TrajectoryPlanner(use_native=None)
    planner.plan(*_inputs())
    provenance = planner.execution_provenance
    assert provenance["actual_execution_mode"] == "python"
    assert provenance["python_fallback_used"] is True
    assert "bad native input" in str(provenance["fallback_reason"])


def test_python_run_metadata_cannot_claim_native(tmp_path: Any) -> None:
    config = load_scenario("configs/scenarios/D1_bus_occluded_pedestrian.yaml")
    config.duration_s = 0.1
    runner = VerticalSliceRunner(config, tmp_path, native_mode="python")
    report = runner.run()
    provenance = report.metadata["execution_provenance"]
    assert provenance["requested_native_mode"] == "python"
    assert provenance["actual_execution_mode"] == "python"
    assert provenance["native_extension_loaded"] is False
    assert provenance["native_operations_invoked"] == 0


def test_cli_native_mode_rejects_missing_extension(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Any
) -> None:
    monkeypatch.setattr(cli, "native_available", lambda: False)
    monkeypatch.setattr(cli, "native_load_error", lambda: "test extension load failure")
    with pytest.raises(cli.NativeExecutionModeError, match="requires a loadable"):
        cli.main(
            [
                "--config",
                "configs/scenarios/D1_bus_occluded_pedestrian.yaml",
                "--out",
                str(tmp_path),
                "--runner",
                "local",
                "--native-mode",
                "native",
                "--no-convex",
            ]
        )

