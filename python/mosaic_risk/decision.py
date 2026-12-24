"""Rule-based behaviour decision state machine with hysteresis."""

from __future__ import annotations

from dataclasses import dataclass

from mosaic_common import (
    BehaviourState,
    Decision,
    Diagnostics,
    HealthStatus,
    RiskAssessment,
    RiskConfig,
)
from mosaic_common.logging import Timer


@dataclass
class DecisionStateMachine:
    state: BehaviourState = BehaviourState.CRUISE
    desired_speed_m_s: float = 10.0

    def _can_exit(self, state: BehaviourState, risk: float, cfg: RiskConfig) -> bool:
        h = cfg.hysteresis
        if state == BehaviourState.EMERGENCY_STOP:
            return risk < cfg.brake_risk - h
        if state == BehaviourState.BRAKE:
            return risk < cfg.yield_risk - h
        if state == BehaviourState.YIELD:
            return risk < cfg.caution_risk - h
        if state == BehaviourState.CAUTION:
            return risk < cfg.caution_risk - h
        return True

    def step(
        self,
        risk: RiskAssessment,
        desired_speed_m_s: float,
        config: RiskConfig,
        world_stale: bool = False,
    ) -> Decision:
        with Timer() as timer:
            prev = self.state
            r = risk.max_risk
            factors = list(risk.contributing_factors)
            degraded = risk.sensor_health != HealthStatus.OK or world_stale

            if degraded:
                factors.append("degraded_operation")
                if r >= config.brake_risk:
                    target = BehaviourState.EMERGENCY_STOP
                elif r >= config.yield_risk:
                    target = BehaviourState.BRAKE
                else:
                    target = BehaviourState.DEGRADED_OPERATION
            elif r >= config.emergency_risk or risk.min_ttc_s < 1.0:
                target = BehaviourState.EMERGENCY_STOP
                factors.append("emergency_threshold")
            elif r >= config.brake_risk:
                target = BehaviourState.BRAKE
                factors.append("brake_threshold")
            elif r >= config.yield_risk:
                target = BehaviourState.YIELD
                factors.append("yield_threshold")
            elif r >= config.caution_risk:
                target = BehaviourState.CAUTION
                factors.append("caution_threshold")
            else:
                target = BehaviourState.CRUISE

            # hysteresis: avoid rapid oscillation out of high-severity states
            if prev in (
                BehaviourState.EMERGENCY_STOP,
                BehaviourState.BRAKE,
                BehaviourState.YIELD,
                BehaviourState.CAUTION,
            ) and target.value < prev.value:
                if not self._can_exit(prev, r, config):
                    target = prev
                    factors.append("hysteresis_hold")

            self.state = target
            self.desired_speed_m_s = desired_speed_m_s
            if target == BehaviourState.CRUISE:
                target_speed = desired_speed_m_s
            elif target == BehaviourState.CAUTION:
                target_speed = desired_speed_m_s * 0.7
            elif target in (BehaviourState.YIELD, BehaviourState.DEGRADED_OPERATION):
                target_speed = desired_speed_m_s * 0.35
            elif target == BehaviourState.BRAKE:
                target_speed = 0.0
            else:
                target_speed = 0.0

            reason = (
                f"{prev.value}->{target.value} risk={r:.3f} min_ttc={risk.min_ttc_s:.2f}s "
                f"min_sep={risk.min_separation_m:.2f}m"
            )
            diag = Diagnostics(module_name="decision_engine", latency_ms=timer.elapsed_ms)
            diag.counts["contributing_factor_count"] = len(set(factors))
            diag.numeric_metrics["target_speed_m_s"] = target_speed
            diag.numeric_metrics["risk"] = r
            return Decision(
                run_id=risk.run_id,
                frame_id=risk.frame_id,
                timestamp_s=risk.timestamp_s,
                state=target,
                reason=reason,
                target_speed_m_s=target_speed,
                risk=r,
                contributing_factors=sorted(set(factors)),
                diagnostics=diag,
            )
