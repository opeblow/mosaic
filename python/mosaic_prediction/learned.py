"""Optional PyTorch-backed trajectory predictor interface (CPU, untrained-safe contract).

This module defines the loading/inference contract for future learned prediction.
No trained weights are shipped or claimed. The classical PredictionEngine remains
the default and fully functional baseline.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol

import numpy as np
from mosaic_common import (
    AutonomyConfig,
    Diagnostics,
    PredictedTrajectory,
    PredictionModelType,
    PredictionSet,
    WorldState,
)
from mosaic_common.logging import Timer


class LearnedPredictor(Protocol):
    """Interface for future learned predictors (PyTorch or other backends)."""

    model_name: str
    is_trained: bool

    def load(self, checkpoint_path: str, *, map_location: str = "cpu") -> None: ...

    def predict(self, state: WorldState, config: AutonomyConfig) -> PredictionSet: ...


@dataclass
class TorchSequencePredictor:
    """Contract-first PyTorch predictor wrapper.

    - Supports CPU inference (`map_location='cpu'`).
    - Does not fabricate trained performance; `is_trained` is false until a real
      checkpoint is loaded successfully.
    - Falls back to a deterministic constant-velocity passthrough when no model is
      loaded, so integration tests can exercise the interface without weights.
    """

    model_name: str = "torch_sequence_predictor"
    checkpoint_path: str | None = None
    is_trained: bool = False
    device: str = "cpu"
    _model: Any = field(default=None, repr=False)

    def load(self, checkpoint_path: str, *, map_location: str = "cpu") -> None:
        try:
            import torch  # type: ignore
        except Exception as exc:  # pragma: no cover - depends on env
            raise RuntimeError("PyTorch is not installed; learned predictor unavailable") from exc
        model = torch.load(checkpoint_path, map_location=map_location)
        self._model = model
        self.checkpoint_path = checkpoint_path
        self.device = map_location
        self.is_trained = True
        if hasattr(model, "eval"):
            model.eval()

    def _encode_input(self, state: WorldState) -> dict[str, Any]:
        # Stable contract: callers/models exchange plain tensors/arrays, not GT.
        ids = []
        states = []
        covs = []
        for obj in sorted(state.objects, key=lambda o: o.stable_id):
            ids.append(obj.stable_id)
            states.append(list(obj.state_mean))
            covs.append([list(r) for r in obj.covariance])
        return {
            "object_ids": ids,
            "state_mean": np.asarray(states, dtype=float),
            "covariance": np.asarray(covs, dtype=float),
            "timestamp_s": state.timestamp_s,
        }

    def predict(self, state: WorldState, config: AutonomyConfig) -> PredictionSet:
        with Timer() as timer:
            encoded = self._encode_input(state)
            preds: list[PredictedTrajectory] = []
            # Untrained/no-checkpoint path: explicit CV passthrough (not a learned claim).
            steps = max(1, int(round(config.prediction_horizon_s / config.prediction_dt_s)))
            for _i, obj in enumerate(sorted(state.objects, key=lambda o: o.stable_id)):
                x, y, vx, vy = (float(v) for v in obj.state_mean)
                positions = []
                velocities = []
                covs = []
                for s in range(1, steps + 1):
                    t = s * config.prediction_dt_s
                    positions.append((x + vx * t, y + vy * t))
                    velocities.append((vx, vy))
                    covs.append((1.0 + 0.2 * t, 0.0, 1.0 + 0.2 * t))
                preds.append(
                    PredictedTrajectory(
                        object_id=obj.stable_id,
                        model=PredictionModelType.CV,
                        hypothesis_id="untrained_cv_passthrough",
                        hypothesis_probability=1.0,
                        prediction_timestamp_s=state.timestamp_s,
                        horizon_s=config.prediction_horizon_s,
                        dt_s=config.prediction_dt_s,
                        positions_xy_m=positions,
                        velocities_xy_m=velocities,
                        covariances_xy_m2=covs,
                    )
                )
            diag = Diagnostics(module_name="learned_prediction")
            diag.latency_ms = timer.elapsed_ms
            diag.counts["objects"] = len(encoded["object_ids"])
            diag.counts["trajectories"] = len(preds)
            diag.warnings.append("untrained_or_no_checkpoint_passthrough")
            diag.numeric_metrics["is_trained"] = 1.0 if self.is_trained else 0.0
            return PredictionSet(
                run_id=state.run_id,
                frame_id=state.frame_id,
                timestamp_s=state.timestamp_s,
                predictions=preds,
                diagnostics=diag,
            )
