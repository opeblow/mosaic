from __future__ import annotations

import pytest
from mosaic_common.errors import MosaicError
from mosaic_eval.lifecycle import (
    LEGAL_TRANSITIONS,
    TERMINAL_STATES,
    ExperimentLifecycle,
    ExperimentState,
    InvalidStateTransition,
    validate_transition,
)


def test_legal_transitions() -> None:
    assert set(ExperimentState) == {
        ExperimentState.PENDING,
        ExperimentState.RUNNING,
        ExperimentState.COMPLETED,
        ExperimentState.FAILED,
        ExperimentState.INTERRUPTED,
    }
    assert TERMINAL_STATES == {
        ExperimentState.COMPLETED,
        ExperimentState.FAILED,
        ExperimentState.INTERRUPTED,
    }
    assert LEGAL_TRANSITIONS[ExperimentState.PENDING] == {
        ExperimentState.RUNNING,
        ExperimentState.FAILED,
        ExperimentState.INTERRUPTED,
    }
    assert LEGAL_TRANSITIONS[ExperimentState.RUNNING] == {
        ExperimentState.COMPLETED,
        ExperimentState.FAILED,
        ExperimentState.INTERRUPTED,
    }
    for terminal in TERMINAL_STATES:
        assert LEGAL_TRANSITIONS[terminal] == set()


def test_validate_transition_blocks_illegal_moves() -> None:
    validate_transition(ExperimentState.PENDING, ExperimentState.RUNNING)
    validate_transition(ExperimentState.RUNNING, ExperimentState.COMPLETED)
    with pytest.raises(InvalidStateTransition):
        validate_transition(ExperimentState.PENDING, ExperimentState.COMPLETED)
    with pytest.raises(InvalidStateTransition):
        validate_transition(ExperimentState.RUNNING, ExperimentState.PENDING)
    with pytest.raises(InvalidStateTransition):
        validate_transition(ExperimentState.COMPLETED, ExperimentState.RUNNING)
    assert issubclass(InvalidStateTransition, MosaicError)


def test_experiment_lifecycle_success() -> None:
    lifecycle = ExperimentLifecycle(
        run_id="run-1",
        experiment_id="mosaic_abc",
        scenario_id="D1_bus_occluded_pedestrian",
        seed=7,
        native_mode="auto",
    )
    assert lifecycle.state == ExperimentState.PENDING
    assert lifecycle.convex_status() == "pending"
    assert lifecycle.is_terminal is False
    lifecycle.transition(ExperimentState.RUNNING, "simulation")
    assert lifecycle.is_terminal is False
    lifecycle.transition(ExperimentState.COMPLETED, "persistence")
    assert lifecycle.is_terminal is True
    assert lifecycle.convex_status() == "completed"
    assert [h["state"] for h in lifecycle.history] == ["pending", "running", "completed"]
    with pytest.raises(InvalidStateTransition):
        lifecycle.transition(ExperimentState.FAILED, "late")


@pytest.mark.parametrize(
    "terminal", [ExperimentState.FAILED, ExperimentState.INTERRUPTED]
)
def test_experiment_lifecycle_terminal_reasons(terminal: ExperimentState) -> None:
    lifecycle = ExperimentLifecycle(
        run_id="run-1",
        experiment_id="mosaic_abc",
        scenario_id="D1_bus_occluded_pedestrian",
        seed=7,
        native_mode="auto",
    )
    lifecycle.transition(ExperimentState.RUNNING, "simulation")
    lifecycle.transition(terminal, "signal", "signal_15")
    assert lifecycle.is_terminal is True
    assert lifecycle.convex_status() == terminal.value
    assert lifecycle.history[-1]["reason"] == "signal_15"
