"""Combined longitudinal/lateral controller producing validated ego commands."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from mosaic_common import ControlCommand, ControlConfig, Decision, Diagnostics, EgoOdometry, Plan
from mosaic_common.logging import Timer

from mosaic_control.pid import PIDController
from mosaic_control.pure_pursuit import pure_pursuit_steer


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class VehicleController:
    config: ControlConfig = field(default_factory=ControlConfig)
    wheelbase_m: float = 2.8
    pid: PIDController = field(init=False)

    def __post_init__(self) -> None:
        self.pid = PIDController(
            kp=self.config.kp,
            ki=self.config.ki,
            kd=self.config.kd,
            min_output=self.config.max_decel_m_s2,
            max_output=self.config.max_accel_m_s2,
        )

    def reset(self) -> None:
        self.pid.reset()

    def compute(
        self,
        ego: EgoOdometry,
        decision: Decision,
        plan: Plan,
        dt_s: float,
        run_id: str,
        frame_id: int,
        timestamp_s: float,
    ) -> tuple[ControlCommand, Diagnostics]:
        with Timer() as timer:
            selected = None
            if plan.selected_id:
                selected = next(
                    (c for c in plan.candidates if c.candidate_id == plan.selected_id), None
                )
            path = [
                (float(s["x_m"]), float(s["y_m"])) for s in (selected.states if selected else [])
            ]
            target_speed = decision.target_speed_m_s
            if selected and selected.states:
                # follow first planned speed as immediate target but cap by decision
                target_speed = min(target_speed, float(selected.states[0]["speed_m_s"]) + 0.5)
            accel = self.pid.step(target_speed, ego.speed_m_s, dt_s)
            steer = pure_pursuit_steer(
                ego_x_m=ego.pose.x_m,
                ego_y_m=ego.pose.y_m,
                ego_yaw_rad=ego.pose.yaw_rad,
                wheelbase_m=self.wheelbase_m,
                path_xy_m=path,
                lookahead_m=self.config.lookahead_m,
                max_steer_rad=self.config.max_steer_rad,
            )
            # hard limits / validation
            accel = clamp(accel, self.config.max_decel_m_s2, self.config.max_accel_m_s2)
            steer = clamp(steer, -self.config.max_steer_rad, self.config.max_steer_rad)
            if not math.isfinite(accel) or not math.isfinite(steer):
                accel, steer = self.config.max_decel_m_s2, 0.0
            cmd = ControlCommand(
                run_id=run_id,
                frame_id=frame_id,
                timestamp_s=timestamp_s,
                accel_m_s2=accel,
                steer_rad=steer,
                source="controller",
            )
            diag = Diagnostics(module_name="controller", latency_ms=timer.elapsed_ms)
            diag.numeric_metrics["target_speed_m_s"] = target_speed
            diag.numeric_metrics["accel_cmd_m_s2"] = accel
            diag.numeric_metrics["steer_cmd_rad"] = steer
            diag.counts["path_points"] = len(path)
            return cmd, diag
