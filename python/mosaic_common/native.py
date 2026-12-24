from __future__ import annotations

import importlib
import importlib.util
import os
from pathlib import Path
from typing import Any

from mosaic_common.types import (
    Decision,
    PredictionSet,
    TrajectoryCandidate,
    WorldState,
)

_NATIVE: Any | None = None
_LOADED = False
_LOAD_ERROR: str | None = None


def _candidate_paths() -> list[Path]:
    paths: list[Path] = []
    override = os.environ.get("MOSAIC_NATIVE_PATH")
    if override:
        paths.append(Path(override))
    build_dir = Path(__file__).resolve().parents[2] / "cpp" / "build"
    paths.append(build_dir)
    return paths


def _load_native() -> Any | None:
    global _NATIVE, _LOADED, _LOAD_ERROR
    if _LOADED:
        return _NATIVE
    _LOADED = True
    try:
        _NATIVE = importlib.import_module("mosaic_native")
        return _NATIVE
    except Exception as exc:
        _LOAD_ERROR = f"import: {type(exc).__name__}: {exc}"
    for directory in _candidate_paths():
        if not directory.is_dir():
            continue
        files = sorted(directory.glob("mosaic_native*.pyd")) + sorted(
            directory.glob("mosaic_native*.so")
        )
        for path in files:
            spec = importlib.util.spec_from_file_location("mosaic_native", path)
            if spec is None or spec.loader is None:
                continue
            module = importlib.util.module_from_spec(spec)
            try:
                spec.loader.exec_module(module)
            except Exception as exc:
                _LOAD_ERROR = f"load {path}: {type(exc).__name__}: {exc}"
                continue
            _NATIVE = module
            _LOAD_ERROR = None
            return _NATIVE
    return None


def native_module() -> Any | None:
    return _load_native()


def native_available() -> bool:
    return _load_native() is not None


def native_load_error() -> str | None:
    _load_native()
    return _LOAD_ERROR


def native_version() -> str | None:
    mod = _load_native()
    return str(getattr(mod, "__version__", "")) if mod is not None else None


def build_batch_spec(
    candidates: list[TrajectoryCandidate],
    world: WorldState,
    predictions: PredictionSet,
    decision: Decision,
    lane_centers_y_m: tuple[float, ...],
    ego_dims: tuple[float, float] = (4.5, 2.0),
    safety_margin_m: float = 2.0,
) -> Any:
    mod = _load_native()
    if mod is None:
        raise RuntimeError("mosaic_native extension is not available")
    spec = mod.BatchEvalSpec()
    spec.ego_x_m = float(world.ego.pose.x_m)
    spec.ego_y_m = float(world.ego.pose.y_m)
    spec.ego_l_m = float(ego_dims[0])
    spec.ego_w_m = float(ego_dims[1])
    spec.safety_margin_m = float(safety_margin_m)
    spec.target_speed_m_s = float(decision.target_speed_m_s)
    spec.pedestrian_present = any(
        getattr(obj, "class_label", None) == "pedestrian" for obj in world.objects
    )
    spec.lane_centers_y_m = [float(y) for y in lane_centers_y_m]

    cand_states: list[float] = []
    cand_offsets: list[int] = [0]
    for cand in candidates:
        for state in cand.states:
            cand_states.extend(
                (
                    float(state["x_m"]),
                    float(state["y_m"]),
                    float(state["yaw_rad"]),
                    float(state["dt_s"]),
                    float(state["speed_m_s"]),
                )
            )
        cand_offsets.append(len(cand_states))
    spec.cand_states = cand_states
    spec.cand_offsets = cand_offsets

    preds_by_obj: dict[str, list[Any]] = {}
    for pred in predictions.predictions:
        preds_by_obj.setdefault(pred.object_id, []).append(pred)

    obj_ids: list[str] = []
    obj_dims: list[float] = []
    obj_static: list[float] = []
    obj_hyp_offsets: list[int] = [0]
    hyp_dt: list[float] = []
    hyp_offsets: list[int] = [0]
    hyp_pos: list[float] = []
    hyp_vel: list[float] = []
    hyp_cov: list[float] = []

    for obj in world.objects:
        obj_ids.append(str(obj.stable_id))
        obj_dims.extend((float(obj.length_m), float(obj.width_m)))
        cov = obj.covariance
        obj_static.extend(
            (
                float(obj.state_mean[0]),
                float(obj.state_mean[1]),
                float(obj.heading_rad),
                float(cov[0][0]),
                float(cov[0][1]),
                float(cov[1][1]),
            )
        )
        hyps = preds_by_obj.get(obj.stable_id, [])
        for hyp in hyps:
            hyp_dt.append(float(hyp.dt_s))
            n_samples = len(hyp.positions_xy_m)
            for px, py in hyp.positions_xy_m:
                hyp_pos.extend((float(px), float(py)))
            for i in range(n_samples):
                if i < len(hyp.velocities_xy_m):
                    vx, vy = hyp.velocities_xy_m[i]
                    hyp_vel.extend((float(vx), float(vy)))
                else:
                    hyp_vel.extend((0.0, 0.0))
                if i < len(hyp.covariances_xy_m2):
                    cxx, cxy, cyy = hyp.covariances_xy_m2[i]
                    hyp_cov.extend((float(cxx), float(cxy), float(cyy)))
                else:
                    hyp_cov.extend((0.0, 0.0, 0.0))
            hyp_offsets.append(len(hyp_pos))
        obj_hyp_offsets.append(len(hyp_dt))
    spec.obj_ids = obj_ids
    spec.obj_dims = obj_dims
    spec.obj_static = obj_static
    spec.obj_hyp_offsets = obj_hyp_offsets
    spec.hyp_dt = hyp_dt
    spec.hyp_offsets = hyp_offsets
    spec.hyp_pos = hyp_pos
    spec.hyp_vel = hyp_vel
    spec.hyp_cov = hyp_cov
    return spec


def _result_to_dict(result: Any) -> dict[str, Any]:
    cost_breakdown = {
        "collision_risk": float(result.cost_collision_risk),
        "separation_penalty": float(result.cost_separation_penalty),
        "progress_penalty": float(result.cost_progress_penalty),
        "speed_error": float(result.cost_speed_error),
        "comfort_accel": float(result.cost_comfort_accel),
        "comfort_jerk": float(result.cost_comfort_jerk),
        "lane_deviation": float(result.cost_lane_deviation),
        "invalid": float(result.cost_invalid),
    }
    return {
        "valid": bool(result.valid),
        "rejection_reason": str(result.rejection_reason),
        "cost_total": float(result.cost_total),
        "cost_breakdown": cost_breakdown,
        "min_separation_m": float(result.min_separation_m),
        "min_ttc_s": float(result.min_ttc_s),
    }


def evaluate_candidates_native(
    candidates: list[TrajectoryCandidate],
    world: WorldState,
    predictions: PredictionSet,
    decision: Decision,
    lane_centers_y_m: tuple[float, ...],
    ego_dims: tuple[float, float] = (4.5, 2.0),
    safety_margin_m: float = 2.0,
) -> list[dict[str, Any]]:
    mod = _load_native()
    if mod is None:
        raise RuntimeError("mosaic_native extension is not available")
    if not candidates:
        return []
    spec = build_batch_spec(
        candidates,
        world,
        predictions,
        decision,
        lane_centers_y_m,
        ego_dims=ego_dims,
        safety_margin_m=safety_margin_m,
    )
    return [_result_to_dict(r) for r in mod.evaluate_candidates_batch(spec)]
