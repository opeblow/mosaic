"""Longitudinal PID speed controller."""

from __future__ import annotations

from dataclasses import dataclass


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class PIDController:
    kp: float = 0.9
    ki: float = 0.05
    kd: float = 0.1
    min_output: float = -6.0
    max_output: float = 3.0
    integral_limit: float = 10.0
    _integral: float = 0.0
    _prev_error: float | None = None

    def reset(self) -> None:
        self._integral = 0.0
        self._prev_error = None

    def step(self, target: float, measured: float, dt_s: float) -> float:
        error = target - measured
        self._integral += error * dt_s
        self._integral = clamp(self._integral, -self.integral_limit, self.integral_limit)
        derivative = (
            0.0
            if self._prev_error is None or dt_s <= 0
            else (error - self._prev_error) / dt_s
        )
        self._prev_error = error
        out = self.kp * error + self.ki * self._integral + self.kd * derivative
        return clamp(out, self.min_output, self.max_output)
