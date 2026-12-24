"""Camera and LiDAR synthetic observation models.

These models convert ground truth into noisy, occluded, frame-local observations
with independent timestamps, noise covariances, degradation and false positives.
They do NOT emit ground-truth object identities; downstream autonomy sees only
RawObservation values.
"""

from __future__ import annotations

import math
from typing import Protocol

from mosaic_common import (
    Diagnostics,
    GroundTruthState,
    HealthStatus,
    ObjectClass,
    RawObservation,
    SeededRNG,
    SensorFrame,
    SensorModality,
    SensorMountPose,
    SensorNoiseModel,
)
from mosaic_common.config import SensorConfig
from mosaic_common.geometry import (
    cartesian_to_polar,
    local_to_world,
    transform_covariance_polar_to_world_xy,
    world_to_local,
    wrap_angle,
)

from mosaic_sim.environment import StaticObstacle


def _segment_intersects_aabb(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    ox: float,
    oy: float,
    half_x: float,
    half_y: float,
) -> bool:
    """Liang-Barsky segment vs axis-aligned box test."""
    dx, dy = bx - ax, by - ay
    t0, t1 = 0.0, 1.0
    for p, q in (
        (-dx, ax - (ox - half_x)),
        (dx, (ox + half_x) - ax),
        (-dy, ay - (oy - half_y)),
        (dy, (oy + half_y) - ay),
    ):
        if abs(p) < 1e-12:
            if q < 0:
                return False
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return False
    return True


def _segment_distance_to_circle(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    cx: float,
    cy: float,
) -> float:
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(cx - ax, cy - ay)
    t = max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / denom))
    return math.hypot(cx - (ax + t * dx), cy - (ay + t * dy))


def _is_occluded(
    origin_xy: tuple[float, float],
    target_x: float,
    target_y: float,
    target_id: str,
    gt: GroundTruthState,
    obstacles: list[StaticObstacle],
    target_radius_m: float,
) -> bool:
    ox, oy = origin_xy
    d_target = math.hypot(target_x - ox, target_y - oy)
    if d_target <= 1e-9:
        return False
    for obs in obstacles:
        if _segment_intersects_aabb(
            ox, oy, target_x, target_y, obs.center_x_m, obs.center_y_m,
            obs.length_m / 2, obs.width_m / 2,
        ):
            return True
    for other in gt.objects:
        if other.id == target_id:
            continue
        radius = max(other.shape.length_m, other.shape.width_m) / 2
        dist = _segment_distance_to_circle(
            ox, oy, target_x, target_y, other.pose.x_m, other.pose.y_m
        )
        if dist < radius:
            return True
    return False


class SensorModel(Protocol):
    sensor_id: str
    modality: SensorModality

    def observe(self, gt: GroundTruthState, rng: SeededRNG) -> SensorFrame: ...


class SyntheticSensorBase:
    """Base for deterministic synthetic sensor observations in the 2D simulator."""

    def __init__(self, config: SensorConfig, obstacles: list[StaticObstacle] | None = None) -> None:
        self.config = config
        self.sensor_id = config.id
        self.modality = SensorModality(config.type)
        self.obstacles = obstacles or []
        self._last_emit_time: float | None = None

    def _mount_world_pose(self, gt: GroundTruthState) -> SensorMountPose:
        """Mount pose expressed in world_enu (sensor mounted on the ego vehicle)."""
        local = self.config.mount
        wx, wy = local_to_world(local.x_m, local.y_m, gt.ego.pose)
        return SensorMountPose(
            x_m=wx,
            y_m=wy,
            yaw_rad=wrap_angle(gt.ego.pose.yaw_rad + local.yaw_rad),
        )

    def should_emit(self, time_s: float) -> bool:
        interval = 1.0 / self.config.rate_hz
        if self._last_emit_time is None:
            self._last_emit_time = time_s
            return True
        if time_s + 1e-6 - self._last_emit_time >= interval:
            self._last_emit_time = time_s
            return True
        return False

    def _degradation(self, time_s: float) -> tuple[bool, str, float, float, float]:
        cfg = self.config.noise
        if cfg.degrade_after_s is not None and time_s >= cfg.degrade_after_s:
            return (
                True,
                f"degraded_after_{cfg.degrade_after_s}s",
                cfg.degrade_miss_probability,
                cfg.degrade_range_std_m if cfg.degrade_range_std_m is not None else cfg.range_std_m,
                (
                    cfg.degrade_bearing_std_rad
                    if cfg.degrade_bearing_std_rad is not None
                    else cfg.bearing_std_rad
                ),
            )
        return (False, "", cfg.miss_probability, cfg.range_std_m, cfg.bearing_std_rad)

    def observe(self, gt: GroundTruthState, rng: SeededRNG) -> SensorFrame:
        stream = rng.stream(f"sensor_{self.sensor_id}")
        time_s = gt.timestamp_s + self.config.time_offset_s
        degraded, reason, miss_prob, range_std, bearing_std = self._degradation(gt.timestamp_s)
        health = HealthStatus.DEGRADED if degraded else HealthStatus.OK
        diag = Diagnostics(module_name=f"sensor_{self.sensor_id}", health=health)
        mount_world = self._mount_world_pose(gt)
        frame = SensorFrame(
            run_id=gt.run_id,
            frame_id=gt.frame_id,
            sensor_id=self.sensor_id,
            modality=self.modality,
            timestamp_s=time_s,
            coordinate_frame=f"sensor_{self.modality.value}",
            mount_pose=mount_world,
            noise=SensorNoiseModel(
                range_std_m=range_std,
                bearing_std_rad=bearing_std,
                miss_probability=miss_prob,
                false_positive_rate=self.config.noise.false_positive_rate,
            ),
            degraded=degraded,
            degradation_reason=reason,
            observations=[],
            diagnostics=diag,
        )
        if not self.should_emit(gt.timestamp_s):
            diag.counts["skipped"] = 1
            diag.warnings.append("sensor rate gate skipped tick")
            return frame

        origin = (mount_world.x_m, mount_world.y_m)
        fov_rad = math.radians(self.config.fov_deg)
        half_fov = fov_rad / 2
        candidate_count = 0
        occluded_count = 0
        missed_count = 0
        emitted_count = 0
        obs_index = 0

        for obj in sorted(gt.objects, key=lambda o: o.id):
            if not obj.visible:
                continue
            lx, ly = world_to_local(obj.pose.x_m, obj.pose.y_m, mount_world)
            r_true, bearing_true = cartesian_to_polar(lx, ly)
            candidate_count += 1
            if r_true > self.config.range_m or abs(wrap_angle(bearing_true)) > half_fov:
                continue
            target_radius = max(obj.shape.length_m, obj.shape.width_m) / 2
            if self.config.occlusion_enabled and _is_occluded(
                origin, obj.pose.x_m, obj.pose.y_m, obj.id, gt, self.obstacles, target_radius
            ):
                occluded_count += 1
                continue
            if stream.random() < miss_prob:
                missed_count += 1
                continue
            r_meas = max(0.0, r_true + float(stream.normal(0.0, range_std)))
            b_meas = bearing_true + float(stream.normal(0.0, bearing_std))
            cov = transform_covariance_polar_to_world_xy(
                r_meas, b_meas, range_std, bearing_std, 0.0
            )
            radial_vel = (
                obj.velocity.vx_m_s * math.cos(bearing_true + mount_world.yaw_rad)
                + obj.velocity.vy_m_s * math.sin(bearing_true + mount_world.yaw_rad)
            )
            cls = obj.object_class
            class_confidence = 0.95 if self.modality == SensorModality.LIDAR else 0.85
            frame.observations.append(
                RawObservation(
                    obs_id=f"{self.sensor_id}_{gt.frame_id}_{obs_index}",
                    timestamp_s=time_s,
                    range_m=r_meas,
                    bearing_rad=b_meas,
                    radial_velocity_m_s=(
                        radial_vel if self.modality == SensorModality.LIDAR else None
                    ),
                    class_label=cls,
                    class_confidence=class_confidence,
                    detection_confidence=1.0 - miss_prob,
                    is_false_positive=False,
                    covariance_xy_m2=cov,
                )
            )
            obs_index += 1
            emitted_count += 1

        fp_count = int(stream.poisson(self.config.noise.false_positive_rate))
        for _ in range(fp_count):
            r_fp = float(stream.uniform(1.0, self.config.range_m))
            b_fp = float(stream.uniform(-half_fov, half_fov))
            cov = transform_covariance_polar_to_world_xy(
                r_fp, b_fp, range_std, bearing_std, 0.0
            )
            frame.observations.append(
                RawObservation(
                    obs_id=f"{self.sensor_id}_{gt.frame_id}_fp_{obs_index}",
                    timestamp_s=time_s,
                    range_m=r_fp,
                    bearing_rad=b_fp,
                    class_label=ObjectClass.VEHICLE,
                    class_confidence=0.2,
                    detection_confidence=0.3,
                    is_false_positive=True,
                    covariance_xy_m2=cov,
                )
            )
            obs_index += 1

        diag.counts.update(
            {
                "candidates": candidate_count,
                "occluded": occluded_count,
                "missed": missed_count,
                "true_emitted": emitted_count,
                "false_positives": fp_count,
                "total": len(frame.observations),
            }
        )
        diag.numeric_metrics["degraded"] = 1.0 if degraded else 0.0
        return frame

    def reset(self) -> None:
        self._last_emit_time = None


class CameraSensorModel(SyntheticSensorBase):
    """Synthetic front-camera projection baseline (not trained computer vision)."""

    def __init__(self, config: SensorConfig, obstacles: list[StaticObstacle] | None = None) -> None:
        if config.type != "camera":
            raise ValueError("CameraSensorModel requires type='camera'")
        super().__init__(config, obstacles)


class LidarSensorModel(SyntheticSensorBase):
    """Synthetic 2D LiDAR return/occupancy baseline."""

    def __init__(self, config: SensorConfig, obstacles: list[StaticObstacle] | None = None) -> None:
        if config.type != "lidar":
            raise ValueError("LidarSensorModel requires type='lidar'")
        super().__init__(config, obstacles)


class SensorSuite:
    """Runs heterogeneous sensors with independent streams, frames and timestamps."""

    def __init__(
        self,
        configs: list[SensorConfig],
        rng: SeededRNG,
        obstacles: list[StaticObstacle] | None = None,
    ) -> None:
        self.rng = rng
        self.models: dict[str, SensorModel] = {}
        for cfg in configs:
            if cfg.type == "camera":
                self.models[cfg.id] = CameraSensorModel(cfg, obstacles)
            elif cfg.type == "lidar":
                self.models[cfg.id] = LidarSensorModel(cfg, obstacles)
            else:
                raise ValueError(f"unknown sensor type: {cfg.type}")

    def observe(self, gt: GroundTruthState) -> list[SensorFrame]:
        return [
            self.models[sid].observe(gt, self.rng)
            for sid in sorted(self.models)
        ]

    def reset(self) -> None:
        for model in self.models.values():
            if isinstance(model, SyntheticSensorBase):
                model.reset()
