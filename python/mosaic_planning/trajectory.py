"""Sampled trajectory generation and evaluation for straight-lane driving."""

from __future__ import annotations

import math

from mosaic_common import (
    BehaviourState,
    Decision,
    Diagnostics,
    HealthStatus,
    Plan,
    PredictionSet,
    TrajectoryCandidate,
    WorldState,
)
from mosaic_common.logging import Timer
from mosaic_common.native import (
    evaluate_candidates_native,
    native_available,
    native_load_error,
    native_version,
)

from mosaic_planning.costs import evaluate_candidate


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _ego_future(
    x: float, y: float, yaw: float, speed: float, dt_s: float, steps: int
) -> list[dict[str, float]]:
    states: list[dict[str, float]] = []
    cx, cy, cyaw, cv = x, y, yaw, speed
    for _ in range(steps):
        cx += cv * math.cos(cyaw) * dt_s
        cy += cv * math.sin(cyaw) * dt_s
        states.append({"x_m": cx, "y_m": cy, "yaw_rad": cyaw, "speed_m_s": cv, "dt_s": dt_s})
    return states


def generate_candidates(
    world: WorldState,
    decision: Decision,
    lane_centers_y_m: tuple[float, ...],
    horizon_s: float,
    dt_s: float,
    emergency_decel_m_s2: float = -6.0,
) -> list[TrajectoryCandidate]:
    ego = world.ego
    steps = max(1, int(round(horizon_s / dt_s)))
    target_lane = (
        min(lane_centers_y_m, key=lambda y: abs(y - ego.pose.y_m)) if lane_centers_y_m else 0.0
    )

    speed_profiles: list[tuple[str, float, float]] = []
    desired = max(0.0, decision.target_speed_m_s)
    speed_profiles.append(("maintain", desired, 0.0))
    speed_profiles.append(("gentle_stop", 0.0, -1.5))
    speed_profiles.append(("hard_stop", 0.0, -4.0))
    speed_profiles.append(("emergency_stop", 0.0, min(-4.0, emergency_decel_m_s2)))
    if decision.state in (BehaviourState.CRUISE, BehaviourState.CAUTION):
        speed_profiles.append(("slow_roll", min(desired, 4.0), -0.8))

    lane_targets = (
        sorted({round(ego.pose.y_m, 2), target_lane, *lane_centers_y_m})
        if lane_centers_y_m
        else [0.0]
    )
    candidates: list[TrajectoryCandidate] = []
    idx = 0
    for lane_y in lane_targets:
        for name, target_speed, accel in speed_profiles:
            idx += 1
            states: list[dict[str, float]] = []
            x, y, yaw, speed = ego.pose.x_m, ego.pose.y_m, ego.pose.yaw_rad, ego.speed_m_s
            for _ in range(steps):
                # simple lateral controller toward lane center with bounded yaw
                y_err = lane_y - y
                desired_yaw = _clamp(0.25 * y_err, -0.25, 0.25)
                yaw = yaw + _clamp(desired_yaw - yaw, -0.12, 0.12) * (dt_s / 0.25)
                if accel == 0.0:
                    speed = speed + _clamp(target_speed - speed, -1.0, 1.0) * (dt_s / 0.5)
                else:
                    speed = max(0.0, min(30.0, speed + accel * dt_s))
                    if target_speed == 0.0 and speed < 0.05:
                        speed = 0.0
                x += speed * math.cos(yaw) * dt_s
                y += speed * math.sin(yaw) * dt_s
                states.append(
                    {
                        "x_m": x,
                        "y_m": y,
                        "yaw_rad": yaw,
                        "speed_m_s": speed,
                        "dt_s": dt_s,
                        "target_lane_y_m": lane_y,
                    }
                )
            candidates.append(
                TrajectoryCandidate(
                    candidate_id=f"cand_{idx:02d}_{name}_y{lane_y:+.2f}",
                    states=states,
                    valid=True,
                )
            )
    return candidates


class TrajectoryPlanner:
    def __init__(
        self,
        lane_centers_y_m: tuple[float, ...] = (-1.75, 1.75),
        ego_dims: tuple[float, float] = (4.5, 2.0),
        emergency_decel_m_s2: float = -6.0,
        use_native: bool | None = None,
    ) -> None:
        self.lane_centers_y_m = lane_centers_y_m
        self.ego_dims = ego_dims
        self.emergency_decel_m_s2 = emergency_decel_m_s2
        self.use_native = use_native
        self.native_operations_invoked = 0
        self.python_operations_invoked = 0
        self.python_fallback_used = False
        self.fallback_reasons: list[str] = []
        self.native_extension_loaded = False

    @property
    def execution_provenance(self) -> dict[str, object]:
        if self.native_operations_invoked and self.python_operations_invoked:
            actual_mode = "mixed"
        elif self.native_operations_invoked:
            actual_mode = "native"
        elif self.python_operations_invoked:
            actual_mode = "python"
        else:
            actual_mode = "not_applicable"
        return {
            "requested_native_mode": (
                "auto" if self.use_native is None else "native" if self.use_native else "python"
            ),
            "actual_execution_mode": actual_mode,
            "native_extension_loaded": self.native_extension_loaded,
            "native_extension_version": native_version() if self.native_extension_loaded else None,
            "native_operations_invoked": self.native_operations_invoked,
            "python_operations_invoked": self.python_operations_invoked,
            "python_fallback_used": self.python_fallback_used,
            "fallback_reason": "; ".join(dict.fromkeys(self.fallback_reasons)) or None,
        }

    def plan(self, world: WorldState, predictions: PredictionSet, decision: Decision) -> Plan:
        with Timer() as timer:
            diag = Diagnostics(module_name="planner")
            candidates = generate_candidates(
                world,
                decision,
                self.lane_centers_y_m,
                horizon_s=2.5,
                dt_s=0.25,
                emergency_decel_m_s2=self.emergency_decel_m_s2,
            )
            evaluated: list[TrajectoryCandidate] = []
            rejected: list[TrajectoryCandidate] = []
            native_results: list[dict] | None = None
            use_native = self.use_native is True
            if self.use_native is None:
                use_native = native_available()
                self.native_extension_loaded = use_native
                if not use_native:
                    self.python_fallback_used = True
                    self.fallback_reasons.append(
                        native_load_error() or "native extension is unavailable"
                    )
            elif self.use_native is True:
                use_native = native_available()
                self.native_extension_loaded = use_native
                if not use_native:
                    reason = native_load_error() or "native extension is unavailable"
                    raise RuntimeError(
                        "native execution was required but the extension could not be loaded: "
                        f"{reason}. Build cpp/mosaic_native for this Python/runtime."
                    )
            if use_native:
                try:
                    native_results = evaluate_candidates_native(
                        candidates,
                        world,
                        predictions,
                        decision,
                        self.lane_centers_y_m,
                        ego_dims=self.ego_dims,
                        safety_margin_m=2.0,
                    )
                except Exception as exc:
                    if self.use_native is True:
                        raise RuntimeError(
                            f"native execution was required but candidate evaluation failed: {exc}"
                        ) from exc
                    self.python_fallback_used = True
                    reason = f"native candidate evaluation failed: {type(exc).__name__}: {exc}"
                    self.fallback_reasons.append(reason)
                    diag.warnings.append(f"native evaluation fallback: {reason}")
                    native_results = None
                if native_results is not None:
                    self.native_operations_invoked += len(candidates)
            if native_results is None:
                self.python_operations_invoked += len(candidates)
            for idx, cand in enumerate(candidates):
                result = (
                    native_results[idx]
                    if native_results is not None
                    else evaluate_candidate(
                        cand,
                        world,
                        predictions,
                        decision,
                        self.lane_centers_y_m,
                        ego_dims=self.ego_dims,
                        safety_margin_m=2.0,
                    )
                )
                cand.valid = result["valid"]
                cand.rejection_reason = result["rejection_reason"]
                cand.cost_total = result["cost_total"]
                cand.cost_breakdown = result["cost_breakdown"]
                cand.min_separation_m = result["min_separation_m"]
                cand.min_ttc_s = result["min_ttc_s"]
                evaluated.append(cand)
                if not cand.valid:
                    rejected.append(cand)

            valid = [c for c in evaluated if c.valid]
            selected = min(valid, key=lambda c: c.cost_total) if valid else None
            status = "ok" if selected else "no_valid_candidate"
            diag.latency_ms = timer.elapsed_ms
            diag.counts["candidates"] = len(evaluated)
            diag.counts["valid"] = len(valid)
            diag.counts["rejected"] = len(rejected)
            if selected is None:
                diag.health = HealthStatus.DEGRADED
                diag.warnings.append("no valid trajectory candidate")
            return Plan(
                run_id=world.run_id,
                frame_id=world.frame_id,
                timestamp_s=world.timestamp_s,
                planning_status=status,  # type: ignore[arg-type]
                candidates=evaluated,
                selected_id=selected.candidate_id if selected else None,
                rejected=rejected,
                cost_breakdown=selected.cost_breakdown if selected else {},
                diagnostics=diag,
            )
