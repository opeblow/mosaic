"""Lightweight 2D road environment with lane geometry and static obstacles."""

from __future__ import annotations

from dataclasses import dataclass

from mosaic_common.config import MapConfig


@dataclass(frozen=True)
class StaticObstacle:
    obstacle_id: str
    center_x_m: float
    center_y_m: float
    length_m: float
    width_m: float

    def corners(self) -> list[tuple[float, float]]:
        hx, hy = self.length_m / 2, self.width_m / 2
        return [
            (self.center_x_m - hx, self.center_y_m - hy),
            (self.center_x_m + hx, self.center_y_m - hy),
            (self.center_x_m + hx, self.center_y_m + hy),
            (self.center_x_m - hx, self.center_y_m + hy),
        ]


class RoadEnvironment:
    """Straight two-lane road centered on y=0; lanes at y=+/- lane_width/2."""

    def __init__(self, config: MapConfig, obstacles: list[StaticObstacle] | None = None) -> None:
        self.config = config
        self.obstacles = obstacles or [
            StaticObstacle(
                obstacle_id=o.id,
                center_x_m=o.center_x_m,
                center_y_m=o.center_y_m,
                length_m=o.length_m,
                width_m=o.width_m,
            )
            for o in config.obstacles
        ]

    @property
    def lane_centers_y_m(self) -> tuple[float, float]:
        half = self.config.lane_width_m / 2
        return (-half, half)

    @property
    def road_bounds_y_m(self) -> tuple[float, float]:
        half = self.config.lane_width_m
        return (-half, half)

    def within_road(self, x_m: float, y_m: float) -> bool:
        lo, hi = self.road_bounds_y_m
        return 0.0 <= x_m <= self.config.length_m and lo <= y_m <= hi
