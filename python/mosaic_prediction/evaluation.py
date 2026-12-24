"""Prediction accuracy, uncertainty calibration and hypothesis-diversity metrics."""

from __future__ import annotations

import math

import numpy as np


def _gt_lookup(frame_rows: list[dict]) -> dict[int, dict[str, tuple[float, float]]]:
    lookup: dict[int, dict[str, tuple[float, float]]] = {}
    for row in frame_rows:
        lookup[int(row["frame_id"])] = {
            str(o["id"]): (float(o["pose"]["x_m"]), float(o["pose"]["y_m"]))
            for o in row.get("gt_objects", [])
        }
    return lookup


def _world_to_gt_map(row: dict, gt: dict[str, tuple[float, float]]) -> dict[str, str]:
    result: dict[str, str] = {}
    world = row.get("world_state") or {}
    objects = row.get("world_objects") or world.get("objects") or []
    for obj in objects:
        x, y = float(obj["state_mean"][0]), float(obj["state_mean"][1])
        best_id, best_d = None, 4.0
        for gid, (gx, gy) in gt.items():
            d = math.hypot(x - gx, y - gy)
            if d <= best_d:
                best_id, best_d = gid, d
        if best_id is not None:
            result[str(obj["stable_id"])] = best_id
    return result


def _frame_id_by_time(frame_rows: list[dict], target_s: float) -> int | None:
    best_id, best_diff = None, 0.06
    for row in frame_rows:
        diff = abs(float(row["timestamp_s"]) - target_s)
        if diff <= best_diff:
            best_id, best_diff = int(row["frame_id"]), diff
    return best_id


class PredictionEvaluator:
    """Evaluate predictions against recorded ground truth (evaluation boundary only)."""

    def __init__(self, horizons_s: tuple[float, ...] = (1.0, 2.0, 3.0)) -> None:
        self.horizons_s = horizons_s

    def evaluate(
        self, frame_rows: list[dict], prediction_rows: list[dict]
    ) -> dict[str, float]:
        gt_lookup = _gt_lookup(frame_rows)
        ade_errors: list[float] = []
        fde_errors: list[float] = []
        horizon_errors: dict[float, list[float]] = {h: [] for h in self.horizons_s}
        coverage_hits = 0
        coverage_total = 0
        diversity_values: list[float] = []

        predictions_by_frame: dict[int, dict] = {
            int(row["frame_id"]): row for row in prediction_rows
        }

        for frame_id in sorted(predictions_by_frame):
            row = predictions_by_frame[frame_id]
            frame_row = next((r for r in frame_rows if int(r["frame_id"]) == frame_id), None)
            if frame_row is None:
                continue
            mapping = _world_to_gt_map(frame_row, gt_lookup.get(frame_id, {}))
            preds = row.get("predictions", [])
            by_object: dict[str, list[dict]] = {}
            for p in preds:
                by_object.setdefault(str(p["object_id"]), []).append(p)

            for obj_id, hyps in by_object.items():
                gt_id = mapping.get(obj_id)
                if gt_id is None:
                    continue
                if len(hyps) > 1:
                    finals = [np.array(h["positions_xy_m"][-1], dtype=float) for h in hyps]
                    spreads = [
                        float(np.linalg.norm(a - b))
                        for i, a in enumerate(finals)
                        for b in finals[i + 1 :]
                    ]
                    if spreads:
                        diversity_values.append(sum(spreads) / len(spreads))

                nominal = next((h for h in hyps if h.get("hypothesis_id") == "nominal"), hyps[0])
                pred_ts = float(nominal["prediction_timestamp_s"])
                dt_s = float(nominal["dt_s"])
                step_errors: list[float] = []
                for idx, (px, py) in enumerate(nominal["positions_xy_m"]):
                    target_ts = pred_ts + (idx + 1) * dt_s
                    target_fid = _frame_id_by_time(frame_rows, target_ts)
                    if target_fid is None or gt_id not in gt_lookup.get(target_fid, {}):
                        continue
                    gx, gy = gt_lookup[target_fid][gt_id]
                    ex, ey = px - gx, py - gy
                    err = math.hypot(ex, ey)
                    step_errors.append(err)
                    cxx, cxy, cyy = nominal["covariances_xy_m2"][idx]
                    cov = np.array([[cxx, cxy], [cxy, cyy]], dtype=float)
                    try:
                        d2 = float(np.array([ex, ey]) @ np.linalg.inv(cov) @ np.array([ex, ey]))
                    except np.linalg.LinAlgError:
                        d2 = float("inf")
                    coverage_total += 1
                    if d2 <= 5.991464547107982:
                        coverage_hits += 1
                    for h in self.horizons_s:
                        if abs((idx + 1) * dt_s - h) <= dt_s / 2 + 1e-6:
                            horizon_errors[h].append(err)
                if step_errors:
                    ade_errors.append(sum(step_errors) / len(step_errors))
                    fde_errors.append(step_errors[-1])

        out = {
            "ade_m": float(np.mean(ade_errors)) if ade_errors else -1.0,
            "fde_m": float(np.mean(fde_errors)) if fde_errors else -1.0,
            "uncertainty_coverage_95": (
                coverage_hits / coverage_total if coverage_total else 0.0
            ),
            "hypothesis_diversity_m": (
                float(np.mean(diversity_values)) if diversity_values else 0.0
            ),
        }
        for h, vals in horizon_errors.items():
            out[f"pred_error_{h:.0f}s_m"] = float(np.mean(vals)) if vals else -1.0
        return out
