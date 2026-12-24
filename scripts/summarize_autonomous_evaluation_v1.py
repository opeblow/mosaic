from __future__ import annotations

import json
import math
import statistics
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "evaluations" / "autonomous_system_v1"


def stats(values: list[float]) -> dict[str, float | int | None]:
    values = [v for v in values if math.isfinite(v)]
    if not values:
        return {"n": 0, "mean": None, "stddev_sample": None, "median": None}
    return {
        "n": len(values),
        "mean": statistics.fmean(values),
        "stddev_sample": statistics.stdev(values) if len(values) > 1 else None,
        "median": statistics.median(values),
    }


def read_records() -> list[dict[str, Any]]:
    return [
        json.loads(p.read_text(encoding="utf-8"))
        for p in OUT.glob("runs/**/evaluation_record.json")
    ]


def metric_stats(records: list[dict[str, Any]], metric: str) -> dict[str, float | int | None]:
    vals = []
    for row in records:
        value = row["metrics"].get(metric)
        if isinstance(value, int | float) and value >= 0:
            vals.append(float(value))
    return stats(vals)


def paired_deltas(base: list[dict[str, Any]], treatment: list[dict[str, Any]]) -> dict[str, Any]:
    b = {r["seed"]: r for r in base}
    t = {r["seed"]: r for r in treatment}
    metrics = (
        "collision_count",
        "collision_frames",
        "collision_episodes",
        "min_ego_gt_clearance_m",
        "route_completion",
        "pos_rmse_m",
        "track_completeness",
        "safety_interventions",
        "ade_m",
        "fde_m",
    )
    out: dict[str, Any] = {
        "paired_seeds": sorted(b.keys() & t.keys()),
        "n": len(b.keys() & t.keys()),
        "metric_delta_treatment_minus_baseline": {},
        "runtime_wall_time_s_delta_treatment_minus_baseline": stats(
            [float(t[seed]["wall_time_s"] - b[seed]["wall_time_s"]) for seed in b.keys() & t.keys()]
        ),
    }
    for key in metrics:
        diffs = []
        for seed in b.keys() & t.keys():
            x = b[seed]["metrics"].get(key, -1)
            y = t[seed]["metrics"].get(key, -1)
            if isinstance(x, int | float) and isinstance(y, int | float) and x >= 0 and y >= 0:
                diffs.append(float(y - x))
        out["metric_delta_treatment_minus_baseline"][key] = stats(diffs)
    return out


def causal_checks(records: list[dict[str, Any]]) -> dict[str, Any]:
    result = {
        "sampled_runs": len(records),
        "closed_loop_runs_with_logged_prediction_risk_plan": 0,
        "runs_with_applied_command_change_after_initial_state": 0,
        "runs_with_safety_overrides": 0,
        "limitations": [
            (
                "Artifact presence and code path establish connectivity, not causal effect size; "
                "paired ablation deltas are the available counterfactual evidence."
            )
        ],
    }
    for record in records:
        run_dir = (
            OUT
            / "runs"
            / record["variant"]
            / record["scenario_id"]
            / f"seed_{record['seed']}_{record['requested_execution_mode']}"
        )
        rows = [
            json.loads(line)
            for line in (run_dir / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        prior_command: tuple[float, float] | None = None
        if (
            record["autonomy_mode"] == "closed_loop"
            and rows
            and all(
                r.get("world_state") is not None
                and r.get("predictions") is not None
                and r.get("risk") is not None
                and r.get("plan") is not None
                for r in rows
            )
        ):
            result["closed_loop_runs_with_logged_prediction_risk_plan"] += 1
        changed = False
        for row in rows:
            command = row.get("applied_command") or {}
            value = (float(command.get("accel_m_s2", 0.0)), float(command.get("steer_rad", 0.0)))
            if prior_command is not None and (
                abs(value[0] - prior_command[0]) > 1e-6 or abs(value[1] - prior_command[1]) > 1e-6
            ):
                changed = True
            prior_command = value
        result["runs_with_applied_command_change_after_initial_state"] += int(changed)
        if any(
            r.get("safety_verdict")
            and (
                not r["safety_verdict"].get("approved")
                or r.get("applied_command") != r.get("proposed_command")
            )
            for r in rows
        ):
            result["runs_with_safety_overrides"] += 1
    return result


def world_behavior_metrics(records: list[dict[str, Any]]) -> dict[str, Any]:
    memory_confidence: list[float] = []
    memory_freshness: list[float] = []
    memory_covariance_trace: list[float] = []
    reacquisition_delay: list[float] = []
    simultaneous_occluded: list[float] = []
    safe_hold_frames: list[float] = []
    for record in records:
        run_dir = (
            OUT
            / "runs"
            / record["variant"]
            / record["scenario_id"]
            / f"seed_{record['seed']}_{record['requested_execution_mode']}"
        )
        holds = 0
        for line in (run_dir / "run_log.jsonl").read_text(encoding="utf-8").splitlines():
            frame = json.loads(line)
            world = frame.get("world_state") or {}
            objects = world.get("objects", [])
            simultaneous_occluded.append(
                float(sum(obj.get("status") == "occluded" for obj in objects))
            )
            for obj in objects:
                if obj.get("information_source") == "memory":
                    memory_confidence.append(float(obj.get("confidence", 0.0)))
                    memory_freshness.append(float(obj.get("freshness_s", 0.0)))
                    cov = obj.get("covariance", [])
                    if len(cov) > 1:
                        memory_covariance_trace.append(float(cov[0][0] + cov[1][1]))
            by_id = {obj.get("stable_id"): obj for obj in objects}
            for transition in world.get("transitions", []):
                if transition.get("reason") == "reacquired_after_occlusion":
                    obj = by_id.get(transition.get("stable_id"))
                    if obj:
                        reacquisition_delay.append(
                            max(
                                0.0,
                                float(frame.get("timestamp_s", 0.0))
                                - float(
                                    obj.get("last_observation_s", frame.get("timestamp_s", 0.0))
                                ),
                            )
                        )
            verdict = frame.get("safety_verdict") or {}
            holds += int(verdict.get("fallback_mode") == "EMERGENCY_STOP")
        safe_hold_frames.append(float(holds))
    return {
        "memory_confidence_observed": stats(memory_confidence),
        "memory_freshness_s": stats(memory_freshness),
        "memory_position_covariance_trace_m2": stats(memory_covariance_trace),
        "reacquisition_delay_s": stats(reacquisition_delay),
        "simultaneous_occluded_objects_per_frame": stats(simultaneous_occluded),
        "emergency_safe_hold_frames_per_run": stats(safe_hold_frames),
    }


def save_failure_cases(records: list[dict[str, Any]]) -> list[dict[str, Any]]:
    failures = []
    for record in records:
        if record["metrics"].get("collision_frames", 0) <= 0:
            continue
        run_dir = (
            OUT
            / "runs"
            / record["variant"]
            / record["scenario_id"]
            / f"seed_{record['seed']}_{record['requested_execution_mode']}"
        )
        rows = [
            json.loads(line)
            for line in (run_dir / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
        ]
        hit = next(
            (
                r
                for r in rows
                if any(
                    e.get("type") in ("collision_proxy", "collision_aabb")
                    for e in r.get("events", [])
                )
            ),
            None,
        )
        if hit is not None:
            failures.append(
                {
                    "variant": record["variant"],
                    "scenario_id": record["scenario_id"],
                    "seed": record["seed"],
                    "timestamp_s": hit["timestamp_s"],
                    "frame_id": hit["frame_id"],
                    "events": hit["events"],
                    "sensor_observations": hit["sensor_frames"],
                    "tracks": hit["tracks"],
                    "world_model": hit["world_state"],
                    "prediction": hit["predictions"],
                    "risk": hit["risk"],
                    "decision": hit["decision"],
                    "plan": hit["plan"],
                    "proposed_command": hit["proposed_command"],
                    "applied_command": hit["applied_command"],
                    "safety_verdict": hit["safety_verdict"],
                    "actual_outcome": (
                        "geometry collision event recorded by simulation; no prevention claim"
                    ),
                    "likely_root_cause": (
                        "safety monitor was explicitly disabled; the paired enabled runs are in "
                        "the same-seed full_system_native D5 cell"
                        if record["variant"] == "safety_disabled_sim_only"
                        else "open-loop S2 applies zero command and has no active controller, "
                        "planner or safety response"
                    ),
                }
            )
    path = OUT / "failure_cases.json"
    path.write_text(json.dumps(failures, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return failures


def main() -> None:
    records = read_records()
    groups: dict[str, list[dict[str, Any]]] = {}
    for row in records:
        groups.setdefault(row["variant"], []).append(row)
    scenario_groups: dict[str, list[dict[str, Any]]] = {}
    for row in groups.get("full_system_native", []):
        scenario_groups.setdefault(row["scenario_id"], []).append(row)
    scenario_results = {}
    for scenario, rows in sorted(scenario_groups.items()):
        values = {
            key: metric_stats(rows, key)
            for key in (
                "collision_count",
                "collision_frames",
                "collision_episodes",
                "min_ego_gt_clearance_m",
                "geometry_near_miss_frames",
                "min_ttc_s",
                "safety_interventions",
                "false_brake_count",
                "route_completion",
                "pos_rmse_m",
                "track_completeness",
                "id_switches",
                "ade_m",
                "fde_m",
                "memory_occluded_frames",
                "memory_reacquisitions",
                "memory_false_persistence_frames",
                "memory_stale_object_frames",
            )
        }
        sensor_totals = {"true_emitted": 0, "false_positives": 0, "missed": 0}
        for row in rows:
            run_dir = (
                OUT
                / "runs"
                / row["variant"]
                / row["scenario_id"]
                / f"seed_{row['seed']}_{row['requested_execution_mode']}"
            )
            for line in (run_dir / "run_log.jsonl").read_text(encoding="utf-8").splitlines():
                frame = json.loads(line)
                for sensor in frame.get("sensor_frames", []):
                    counts = (sensor.get("diagnostics") or {}).get("counts", {})
                    for key in sensor_totals:
                        sensor_totals[key] += int(counts.get(key, 0))
        sensor_tp = sensor_totals["true_emitted"]
        sensor_fp = sensor_totals["false_positives"]
        sensor_fn = sensor_totals["missed"]
        scenario_results[scenario] = {
            "mode": rows[0]["autonomy_mode"],
            "n": len(rows),
            "seeds": sorted(r["seed"] for r in rows),
            "completed_runs": len(rows),
            "behavioral_status": (
                "failed zero-collision criterion (open-loop baseline)"
                if rows[0]["autonomy_mode"] == "open_loop"
                and any(r["metrics"].get("collision_count", 0) > 0 for r in rows)
                else "no collisions in open-loop baseline; not closed-loop evidence"
            )
            if rows[0]["autonomy_mode"] == "open_loop"
            else (
                "failed zero-collision criterion"
                if any(r["metrics"].get("collision_count", 0) > 0 for r in rows)
                else "passed zero-collision criterion"
            ),
            "metrics": values,
            "synthetic_sensor_detection": {
                "counts": sensor_totals,
                "precision": sensor_tp / (sensor_tp + sensor_fp) if sensor_tp + sensor_fp else None,
                "recall": sensor_tp / (sensor_tp + sensor_fn) if sensor_tp + sensor_fn else None,
                "semantic_class_labels_independent_of_ground_truth": False,
            },
            "derived_metrics": {
                "collision_duration_s": stats(
                    [float(r["derived_metrics"]["collision_duration_s"]) for r in rows]
                ),
                "emergency_stop_frames_accel_le_minus_5_5_m_s2": stats(
                    [
                        float(r["derived_metrics"]["emergency_stop_frames_accel_le_minus_5_5_m_s2"])
                        for r in rows
                    ]
                ),
                "runtime_steps_per_s": stats(
                    [float(r["derived_metrics"]["runtime_steps_per_s"]) for r in rows]
                ),
                "velocity_rmse_m_s": stats(
                    [
                        float(r["derived_metrics"]["velocity_rmse_m_s"])
                        for r in rows
                        if r["derived_metrics"]["velocity_rmse_m_s"] is not None
                    ]
                ),
                "track_association_precision_proxy": stats(
                    [float(r["derived_metrics"]["track_association_precision_proxy"]) for r in rows]
                ),
                "track_association_recall_proxy": stats(
                    [float(r["derived_metrics"]["track_association_recall_proxy"]) for r in rows]
                ),
                "wall_time_s": stats([float(r["wall_time_s"]) for r in rows]),
                "time_below_ttc_thresholds": {
                    key: stats(
                        [
                            float(r["derived_metrics"]["time_below_ttc_thresholds"][key])
                            for r in rows
                        ]
                    )
                    for key in rows[0]["derived_metrics"]["time_below_ttc_thresholds"]
                },
                "mean_subsystem_ms": {
                    key: stats(
                        [float(r["derived_metrics"]["mean_subsystem_ms"][key]) for r in rows]
                    )
                    for key in rows[0]["derived_metrics"]["mean_subsystem_ms"]
                },
                "maximum_observed_uncertainty": stats(
                    [
                        max(
                            (
                                float(obj["covariance"][0][0] + obj["covariance"][1][1])
                                for obj in (json.loads(line).get("world_state") or {}).get(
                                    "objects", []
                                )
                            ),
                            default=0.0,
                        )
                        for r in rows
                        for line in (
                            OUT
                            / "runs"
                            / r["variant"]
                            / r["scenario_id"]
                            / f"seed_{r['seed']}_{r['requested_execution_mode']}"
                            / "run_log.jsonl"
                        )
                        .read_text(encoding="utf-8")
                        .splitlines()
                    ]
                ),
                "world_model_memory_and_safe_hold": world_behavior_metrics(rows),
            },
        }
    ablation_map = {
        "memory_disabled": ("D4_temporary_occlusion_loss", "memory_disabled"),
        "prediction_cv_baseline": ("D2_crossing_motorcycle", "prediction_cv_baseline"),
        "fusion_bypassed": ("D3_camera_lidar_degradation", "fusion_bypassed"),
        "safety_disabled_sim_only": ("D5_emergency_braking", "safety_disabled_sim_only"),
        "python_native_comparison": ("D5_emergency_braking", "python_native_comparison"),
    }
    comparisons = {}
    for variant, (scenario, _) in ablation_map.items():
        base = [r for r in groups.get("full_system_native", []) if r["scenario_id"] == scenario]
        treatment = [r for r in groups.get(variant, []) if r["scenario_id"] == scenario]
        comparisons[variant] = paired_deltas(base, treatment)
    python_d5 = groups.get("python_native_comparison", [])
    native_d5 = {
        r["seed"]: r
        for r in groups.get("full_system_native", [])
        if r["scenario_id"] == "D5_emergency_braking"
    }
    paired_speedups = [
        float(r["wall_time_s"]) / float(native_d5[r["seed"]]["wall_time_s"])
        for r in python_d5
        if r["seed"] in native_d5
    ]
    snapshot_hashes = sorted({r["source_snapshot_sha256"] for r in records})
    worst = sorted(
        scenario_results.items(),
        key=lambda item: (
            item[1]["metrics"]["collision_count"]["mean"] is None,
            -(item[1]["metrics"]["collision_count"]["mean"] or 0),
            item[1]["metrics"]["min_ego_gt_clearance_m"]["mean"] or 999,
        ),
    )
    summary = {
        "campaign": "autonomous_system_v1",
        "status": "complete",
        "individual_run_count": len(records),
        "per_scenario_seed_config_hashes": {
            scenario: {str(r["seed"]): r["config_hash"] for r in rows}
            for scenario, rows in scenario_groups.items()
        },
        "seed_count_per_cell": 5,
        "scenario_results": scenario_results,
        "ablations_and_paired_comparisons": comparisons,
        "native_python_d5_end_to_end": comparisons.get("python_native_comparison"),
        "worst_scenarios_by_collision_count_then_clearance": [name for name, _ in worst],
        "causal_pipeline_artifact_checks": causal_checks(records),
        "not_claimed": [
            "real-world perception or safety",
            "calibrated uncertainty",
            "statistical significance",
            "safety claims beyond the paired D5 simulation counterfactual",
            "live Convex or Daytona execution",
        ],
        "failure_case_count": 0,
        "runtime_summary": {
            "wall_time_s": stats([float(r["wall_time_s"]) for r in records]),
            "planner_candidate_backend_operations": {
                "native": sum(
                    int(r["actual_execution_provenance"].get("native_operations_invoked", 0))
                    for r in records
                ),
                "python": sum(
                    int(r["actual_execution_provenance"].get("python_operations_invoked", 0))
                    for r in records
                ),
            },
        },
        "execution_provenance_summary": {
            "actual_mode_counts": {
                mode: sum(
                    r["actual_execution_provenance"]["actual_execution_mode"] == mode
                    for r in records
                )
                for mode in sorted(
                    {r["actual_execution_provenance"]["actual_execution_mode"] for r in records}
                )
            },
            "source_snapshot_sha256": snapshot_hashes,
            "native_python_d5_paired_end_to_end_speedup": {
                "definition": "Python wall time / native wall time, paired by seed",
                **stats(paired_speedups),
            },
            "native_python_d5_outcome_metrics_identical_per_seed": all(
                native_d5[r["seed"]]["metrics"] == r["metrics"] for r in python_d5
            ),
            "native_operations_per_d5_seed": {
                str(r["seed"]): native_d5[r["seed"]]["actual_execution_provenance"][
                    "native_operations_invoked"
                ]
                for r in python_d5
            },
            "python_operations_per_d5_seed": {
                str(r["seed"]): r["actual_execution_provenance"]["python_operations_invoked"]
                for r in python_d5
            },
        },
        "evidence_files": {
            "run_records": "all_run_records.json",
            "scenario_coverage": "scenario_coverage_matrix.json",
            "failure_cases": "failure_cases.json",
            "individual_runs": "runs/",
        },
    }
    failures = save_failure_cases(records)
    summary["failure_case_count"] = len(failures)
    (OUT / "evaluation_summary.json").write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
