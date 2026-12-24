"""Fixed-timestep simulation clock."""

from __future__ import annotations


class SimulationClock:
    def __init__(self, dt_s: float, duration_s: float, start_s: float = 0.0) -> None:
        if dt_s <= 0 or duration_s <= 0:
            raise ValueError("dt_s and duration_s must be positive")
        self._dt_s = float(dt_s)
        self._duration_s = float(duration_s)
        self._total_steps = int(round(duration_s / dt_s))
        self._start_s = float(start_s)
        self._time_s = float(start_s)
        self._frame_id = 0

    @property
    def dt_s(self) -> float:
        return self._dt_s

    @property
    def duration_s(self) -> float:
        return self._duration_s

    @property
    def time_s(self) -> float:
        return self._time_s

    @property
    def frame_id(self) -> int:
        return self._frame_id

    @property
    def total_steps(self) -> int:
        return self._total_steps

    @property
    def done(self) -> bool:
        return self._frame_id >= self._total_steps

    def tick(self) -> tuple[int, float]:
        if self.done:
            raise RuntimeError("simulation clock reached duration")
        frame_id, time_s = self._frame_id, self._time_s
        self._frame_id += 1
        self._time_s = self._start_s + self._frame_id * self._dt_s
        return frame_id, time_s

    def reset(self, start_s: float = 0.0) -> None:
        self._start_s = float(start_s)
        self._time_s = float(start_s)
        self._frame_id = 0
