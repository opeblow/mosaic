"""Independent safety monitor that validates and can override autonomy commands."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from mosaic_common import (
    ControlCommand,
    Diagnostics,
    EgoOdometry,
    FallbackMode,
    HealthStatus,
    Plan,
    RiskAssessment,
    SafetyConfig,
    SafetyVerdict,
    WorldObjectStatus,
    WorldState,
)
from mosaic_common.geometry import obb_clearance, swept_obb_overlap
from mosaic_common.logging import Timer


@dataclass
class SafetyMonitor:
    config: SafetyConfig = field(default_factory=SafetyConfig)
    ego_dims: tuple[float, float] = (4.5, 2.0)

    def _braking_geometry_safe(
        self,
        ego: EgoOdometry,
        accel_m_s2: float,
        world: WorldState,
        horizon_s: float = 3.0,
        dt_s: float = 0.1,
        margin_m: float = 1.5,
        obstacle_decel_m_s2: float = -7.0,
    ) -> bool:
        """Independently check ego footprint clearance under a braking command.

        Obstacles are propagated with a strong conservative braking hypothesis
        (clamped at zero speed) so a suddenly braking lead is not optimistic.
        """
        a = min(float(accel_m_s2), 0.0)
        x, y, yaw = ego.pose.x_m, ego.pose.y_m, ego.pose.yaw_rad
        v = max(0.0, ego.speed_m_s)
        prev = (x, y, yaw)
        el, ew = self.ego_dims
        obs_speed = {
            o.stable_id: math.hypot(float(o.state_mean[2]), float(o.state_mean[3]))
            for o in world.objects
        }
        obs_prev = {
            o.stable_id: (float(o.state_mean[0]), float(o.state_mean[1]), o.heading_rad)
            for o in world.objects
        }
        for _ in range(int(round(horizon_s / dt_s))):
            if v <= 1e-3 and a < 0.0:
                break
            v = max(0.0, v + a * dt_s)
            x += v * math.cos(yaw) * dt_s
            y += v * math.sin(yaw) * dt_s
            curr = (x, y, yaw)
            for obj in world.objects:
                if obj.status == WorldObjectStatus.EXPIRED:
                    continue
                sid = obj.stable_id
                ov = max(0.0, obs_speed[sid] + obstacle_decel_m_s2 * dt_s)
                obs_speed[sid] = ov
                op = obs_prev[sid]
                ox = op[0] + ov * math.cos(op[2]) * dt_s
                oy = op[1] + ov * math.sin(op[2]) * dt_s
                ohead = op[2]
                curr_obj = (ox, oy, ohead)
                odims = (obj.length_m, obj.width_m)
                u = 2.0 * math.sqrt(
                    max(float(obj.covariance[0][0]), float(obj.covariance[1][1]), 0.0)
                )
                clearance = obb_clearance(
                    curr[0], curr[1], curr[2], el, ew,
                    ox, oy, ohead, odims[0], odims[1],
                )
                if clearance - u < margin_m:
                    return False
                if swept_obb_overlap(
                    prev, curr, self.ego_dims, op, curr_obj, odims, samples=8
                ):
                    return False
                obs_prev[sid] = curr_obj
            prev = curr
        return True

    def _fallback_command(
        self,
        run_id: str,
        frame_id: int,
        timestamp_s: float,
        mode: FallbackMode,
    ) -> ControlCommand:
        if mode == FallbackMode.EMERGENCY_STOP:
            accel = self.config.emergency_decel_m_s2
        elif mode in (FallbackMode.CAUTION, FallbackMode.DEGRADED):
            accel = self.config.caution_decel_m_s2
        else:
            accel = 0.0
        return ControlCommand(
            run_id=run_id,
            frame_id=frame_id,
            timestamp_s=timestamp_s,
            accel_m_s2=accel,
            steer_rad=0.0,
            source="fallback",
        )

    def evaluate(
        self,
        *,
        proposed: ControlCommand,
        plan: Plan,
        risk: RiskAssessment,
        world: WorldState,
        sensor_health: HealthStatus,
        ego: EgoOdometry,
    ) -> SafetyVerdict:
        with Timer() as timer:
            reasons: list[str] = []
            checks: dict[str, bool] = {}
            fail_closed = self.config.fail_closed

            # freshness / world validity
            if world is None or ego is None:
                world_fresh = False
            else:
                world_fresh = (world.timestamp_s - ego.timestamp_s) <= self.config.max_stale_s
            checks["world_fresh"] = world_fresh
            if not world_fresh:
                reasons.append("stale_world_state")

            # sensor health
            checks["sensor_health_ok"] = sensor_health == HealthStatus.OK
            if sensor_health == HealthStatus.DEGRADED:
                reasons.append("sensor_degraded")
            elif sensor_health == HealthStatus.FAILED:
                reasons.append("sensor_failed")

            # command validity
            command_valid = (
                math.isfinite(proposed.accel_m_s2)
                and math.isfinite(proposed.steer_rad)
                and abs(proposed.steer_rad) <= 1.0
                and proposed.accel_m_s2 >= -10.0
                and proposed.accel_m_s2 <= 5.0
            )
            checks["command_valid"] = command_valid
            if not command_valid:
                reasons.append("invalid_command")

            # plan validity
            plan_valid = (
                plan is not None and plan.planning_status == "ok" and plan.selected_id is not None
            )
            checks["plan_valid"] = plan_valid
            if not plan_valid:
                reasons.append("planner_invalid_or_no_safe_candidate")

            # risk / trajectory validity
            selected = (
                next((c for c in plan.candidates if c.candidate_id == plan.selected_id), None)
                if plan is not None
                else None
            )
            trajectory_safe = bool(selected and selected.valid and selected.min_separation_m >= 2.0)
            checks["trajectory_safe"] = trajectory_safe
            if selected is None:
                reasons.append("no_selected_trajectory")
            elif not selected.valid:
                reasons.append(f"selected_trajectory_invalid:{selected.rejection_reason}")
            elif selected.min_separation_m < 2.0:
                reasons.append("selected_trajectory_too_close")

            # uncertainty / covariance sanity
            cov_ok = True
            if world is not None:
                for obj in world.objects:
                    cxx = float(obj.covariance[0][0])
                    cyy = float(obj.covariance[1][1])
                    if not math.isfinite(cxx) or not math.isfinite(cyy):
                        cov_ok = False
                        break
                    if (cxx + cyy) > self.config.max_cov_trace_m2 and obj.freshness_s > 0.2:
                        cov_ok = False
                        break
            else:
                cov_ok = False
            checks["uncertainty_bounded"] = cov_ok
            if not cov_ok:
                reasons.append("uncertainty_or_world_model_invalid")

            # predicted collision risk
            risk_ok = risk is not None and risk.max_risk < 0.9 and risk.min_ttc_s > 0.5
            checks["risk_acceptable"] = risk_ok
            if not risk_ok:
                reasons.append("predicted_collision_risk_high")

            # independent geometry-based braking feasibility
            if world is not None and ego is not None:
                max_brake_safe = self._braking_geometry_safe(
                    ego, self.config.emergency_decel_m_s2, world
                )
                proposed_safe = (
                    proposed.accel_m_s2 <= self.config.emergency_decel_m_s2 + 1e-6
                    or self._braking_geometry_safe(ego, proposed.accel_m_s2, world)
                )
            else:
                max_brake_safe = False
                proposed_safe = False
            checks["max_brake_clearance_ok"] = max_brake_safe
            checks["proposed_braking_clearance_ok"] = proposed_safe
            if not max_brake_safe:
                reasons.append("braking_distance_insufficient_geometry")
            elif not proposed_safe:
                reasons.append("proposed_braking_insufficient_geometry")

            # fail closed on missing critical info
            critical_missing = world is None or risk is None or plan is None
            checks["critical_info_present"] = not critical_missing
            if critical_missing:
                reasons.append("critical_info_missing")

            fail_closed_trigger = fail_closed and (
                not world_fresh or not cov_ok or sensor_health == HealthStatus.FAILED
            )
            hard_block = (
                (not command_valid)
                or (not trajectory_safe)
                or (not risk_ok)
                or (not max_brake_safe)
                or (not proposed_safe)
                or fail_closed_trigger
                or critical_missing
            )
            degraded_only = sensor_health == HealthStatus.DEGRADED or (not plan_valid)

            if hard_block:
                mode = FallbackMode.EMERGENCY_STOP
                approved = False
                command = self._fallback_command(
                    proposed.run_id, proposed.frame_id, proposed.timestamp_s, mode
                )
            elif degraded_only:
                mode = FallbackMode.DEGRADED
                # allow controlled cautious motion but enforce decel cap
                approved = True
                accel = min(proposed.accel_m_s2, self.config.caution_decel_m_s2)
                command = ControlCommand(
                    run_id=proposed.run_id,
                    frame_id=proposed.frame_id,
                    timestamp_s=proposed.timestamp_s,
                    accel_m_s2=accel,
                    steer_rad=proposed.steer_rad * 0.7,
                    source="fallback",
                )
                reasons.append("degraded_mode_capped_command")
            elif reasons:
                mode = FallbackMode.CAUTION
                approved = True
                command = proposed
            else:
                mode = FallbackMode.NORMAL
                approved = True
                command = proposed

            diag = Diagnostics(module_name="safety_monitor", latency_ms=timer.elapsed_ms)
            diag.counts["reasons"] = len(reasons)
            diag.numeric_metrics["approved"] = 1.0 if approved else 0.0
            diag.numeric_metrics["max_risk"] = risk.max_risk if risk is not None else 1.0
            if not approved or mode != FallbackMode.NORMAL:
                diag.health = HealthStatus.DEGRADED
            return SafetyVerdict(
                run_id=proposed.run_id,
                frame_id=proposed.frame_id,
                timestamp_s=proposed.timestamp_s,
                approved=approved,
                fallback_mode=mode,
                command=command,
                reasons=reasons,
                checks=checks,
                diagnostics=diag,
            )
