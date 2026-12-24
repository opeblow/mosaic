"""CV-KF multi-object tracking with Mahalanobis/Hungarian association."""

from mosaic_tracking.association import (
    AssociationResult,
    associate_measurements,
    association_cost,
    mahalanobis_distance_sq,
)
from mosaic_tracking.kalman import ConstantVelocityKalmanFilter, process_noise, state_transition
from mosaic_tracking.tracker import MultiObjectTracker, TrackerConfig

__all__ = [
    "AssociationResult",
    "ConstantVelocityKalmanFilter",
    "MultiObjectTracker",
    "TrackerConfig",
    "associate_measurements",
    "association_cost",
    "mahalanobis_distance_sq",
    "process_noise",
    "state_transition",
]
