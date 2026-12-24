"""Explicit experiment lifecycle state machine for MOSAIC."""

from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import Any

from mosaic_common.errors import MosaicError


class ExperimentState(enum.StrEnum):
    PENDING = "pending"
    RUNNING = "running"
    COMPLETED = "completed"
    FAILED = "failed"
    INTERRUPTED = "interrupted"


TERMINAL_STATES = frozenset(
    {ExperimentState.COMPLETED, ExperimentState.FAILED, ExperimentState.INTERRUPTED}
)

LEGAL_TRANSITIONS: dict[ExperimentState, frozenset[ExperimentState]] = {
    ExperimentState.PENDING: frozenset(
        {ExperimentState.RUNNING, ExperimentState.FAILED, ExperimentState.INTERRUPTED}
    ),
    ExperimentState.RUNNING: frozenset(
        {ExperimentState.COMPLETED, ExperimentState.FAILED, ExperimentState.INTERRUPTED}
    ),
    ExperimentState.COMPLETED: frozenset(),
    ExperimentState.FAILED: frozenset(),
    ExperimentState.INTERRUPTED: frozenset(),
}


class InvalidStateTransition(MosaicError):
    """Raised when an experiment attempts an illegal state transition."""


def validate_transition(current: ExperimentState, next_state: ExperimentState) -> None:
    if next_state not in LEGAL_TRANSITIONS[current]:
        raise InvalidStateTransition(
            f"illegal experiment transition: {current.value} -> {next_state.value}"
        )


@dataclass
class ExperimentLifecycle:
    run_id: str
    experiment_id: str | None = None
    scenario_id: str | None = None
    seed: int | None = None
    native_mode: str = "auto"
    state: ExperimentState = ExperimentState.PENDING
    stage: str = "initialized"
    history: list[dict[str, Any]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.history.append({"state": self.state.value, "stage": self.stage, "reason": "created"})

    def transition(
        self,
        next_state: ExperimentState,
        stage: str,
        reason: str | None = None,
    ) -> dict[str, Any]:
        validate_transition(self.state, next_state)
        entry = {
            "state": next_state.value,
            "stage": stage,
            "reason": reason,
        }
        self.state = next_state
        self.stage = stage
        self.history.append(entry)
        return entry

    @property
    def is_terminal(self) -> bool:
        return self.state in TERMINAL_STATES

    def convex_status(self) -> str:
        return self.state.value
