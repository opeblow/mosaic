from __future__ import annotations

import hashlib
import importlib.metadata
import json
import math
import platform
import statistics
import time
from pathlib import Path
from typing import Any

from mosaic_common.config import load_scenario
from mosaic_eval.runner import VerticalSliceRunner

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "outputs" / "evaluations" / "autonomous_system_v1"
SEED_COUNT = 5


def digest_files(paths: list[Path]) -> str:
    h = hashlib.sha256()
    for path in sorted(paths):
        h.update(path.relative_to(ROOT).as_posix().encode())
        h.update(path.read_bytes())
    return h.hexdigest()


def source_snapshot() -> str:
    files = [
        *ROOT.glob("python/**/*.py"),
        *ROOT.glob("cpp/**/*.cpp"),
        *ROOT.glob("cpp/**/*.hpp"),
        *ROOT.glob("cpp/**/*.h"),
        *ROOT.glob("configs/scenarios/*.yaml"),
    ]
    return digest_files(files)


def summarize_logs(run_dir: Path, dt_s: float) -> dict[str, Any]:
    rows = [
        json.loads(line)
        for line in (run_dir / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    threshold_time: dict[str, float] = {}
    for threshold in (1.0, 2.0, 3.0, 3.5):
        threshold_time[f"below_{threshold:g}s_ttc_s"] = sum(
            dt_s
            for row in rows
            if row.get("risk") and 0.0 <= float(row["risk"].get("min_ttc_s", 999.0)) < threshold
        )
    applied = [row.get("applied_command") or {} for row in rows]
    collision = [
        any(e.get("type") in ("collision_proxy", "collision_aabb") for e in row.get("events", []))
        for row in rows
    ]
    matched = false = missed = 0.0
    velocity_sq: list[float] = []
    for row in rows:
        tracks = [t for t in row.get("tracks", []) if t.get("misses", 0) == 0]
        objects = row.get("gt_objects", [])
        matched += (
            max(
                0,
                int(row.get("gt_object_count", 0))
                - int(
                    row.get("tracker_diagnostics", {})
                    .get("counts", {})
                    .get("unmatched_detections", 0)
                ),
            )
            if False
            else 0
        )
        for obj in objects:
            candidates = []
            for track in tracks:
                state = track.get("state_mean", [0, 0, 0, 0])
                dist = math.hypot(state[0] - obj["pose"]["x_m"], state[1] - obj["pose"]["y_m"])
                if dist <= 4.0:
                    candidates.append((dist, state))
            if candidates:
                _, state = min(candidates, key=lambda pair: pair[0])
                velocity_sq.append(
                    (state[2] - obj["velocity"]["vx_m_s"]) ** 2
                    + (state[3] - obj["velocity"]["vy_m_s"]) ** 2
                )
                matched += 1
            else:
                missed += 1
        false += max(
            0,
            len(tracks)
            - sum(
                1
                for obj in objects
                if any(
                    math.hypot(
                        t["state_mean"][0] - obj["pose"]["x_m"],
                        t["state_mean"][1] - obj["pose"]["y_m"],
                    )
                    <= 4.0
                    for t in tracks
                )
            ),
        )
    runtime_rows = [
        json.loads(line)
        for line in (run_dir / "runtime_log.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    return {
        "time_below_ttc_thresholds": threshold_time,
        "collision_duration_s": sum(collision) * dt_s,
        "emergency_stop_frames_accel_le_minus_5_5_m_s2": sum(
            float(c.get("accel_m_s2", 0.0)) <= -5.5 for c in applied
        ),
        "track_association_precision_proxy": matched / (matched + false)
        if matched + false
        else None,
        "track_association_recall_proxy": matched / (matched + missed)
        if matched + missed
        else None,
        "velocity_rmse_m_s": math.sqrt(statistics.fmean(velocity_sq)) if velocity_sq else None,
        "mean_subsystem_ms": {
            key: statistics.fmean(
                float(r.get("timings_ms", {}).get(key, 0.0)) for r in runtime_rows
            )
            for key in (
                "sensors",
                "perception_tracking",
                "world_model",
                "prediction",
                "risk",
                "decision",
                "planning",
                "control",
                "total",
            )
        },
        "runtime_steps_per_s": len(rows)
        / (sum(float(r.get("timings_ms", {}).get("total", 0.0)) for r in runtime_rows) / 1000.0)
        if runtime_rows
        else None,
    }


def execute(
    variant: str, scenario_file: str, seed: int, mode: str, treatment: str
) -> dict[str, Any]:
    rel = Path("configs/scenarios") / scenario_file
    config = load_scenario(ROOT / rel).model_copy(deep=True)
    config.seed = seed
    if treatment == "memory_disabled":
        config.memory_enabled = False
    elif treatment == "prediction_cv_baseline":
        config.autonomy = config.autonomy.model_copy(update={"prediction_model": "cv"})
    elif treatment == "safety_disabled_sim_only":
        config.autonomy = config.autonomy.model_copy(update={"safety_monitor_enabled": False})
    out_dir = OUT / "runs" / variant / config.scenario_id / f"seed_{seed}_{mode}"
    out_dir.mkdir(parents=True, exist_ok=True)
    resolved = config.model_dump(mode="json")
    (out_dir / "config.resolved.json").write_text(
        json.dumps(resolved, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    config_hash = config.config_hash()
    treatment_hash = hashlib.sha256(f"{config_hash}|{treatment}|{mode}".encode()).hexdigest()
    report_path = out_dir / "report.json"
    if not report_path.exists():
        runner = VerticalSliceRunner(config, out_dir, native_mode=mode)
        if treatment == "fusion_bypassed_research_ablation":
            runner.fusion.fuse = lambda detections: detections  # type: ignore[method-assign]
        started = time.perf_counter()
        report = runner.run()
        wall_s = time.perf_counter() - started
        record = {
            "variant": variant,
            "treatment": treatment,
            "scenario_id": config.scenario_id,
            "scenario_file": scenario_file,
            "seed": seed,
            "config_hash": config_hash,
            "treatment_hash": treatment_hash,
            "source_snapshot_sha256": source_snapshot(),
            "requested_execution_mode": mode,
            "actual_execution_provenance": report.metadata["execution_provenance"],
            "autonomy_mode": config.autonomy.mode,
            "num_frames": report.num_frames,
            "duration_s": report.duration_s,
            "metrics": report.metrics,
            "derived_metrics": summarize_logs(out_dir, config.dt_s),
            "wall_time_s": wall_s,
            "platform": platform.platform(),
            "python_version": platform.python_version(),
            "dependencies": {
                name: importlib.metadata.version(name)
                for name in ("numpy", "scipy", "pydantic", "convex")
                if _installed(name)
            },
        }
        (out_dir / "evaluation_record.json").write_text(
            json.dumps(record, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
    return json.loads((out_dir / "evaluation_record.json").read_text(encoding="utf-8"))


def _installed(name: str) -> bool:
    try:
        importlib.metadata.version(name)
        return True
    except importlib.metadata.PackageNotFoundError:
        return False


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    scenarios = [
        ("S1_straight_clear.yaml", "S1"),
        ("S2_lead_vehicle_brake.yaml", "S2"),
        ("D1_bus_occluded_pedestrian.yaml", "D1"),
        ("D2_crossing_motorcycle.yaml", "D2"),
        ("D3_camera_lidar_degradation.yaml", "D3"),
        ("D4_temporary_occlusion_loss.yaml", "D4"),
        ("D5_emergency_braking.yaml", "D5"),
        ("D6_combined_uncertainty_occlusion.yaml", "D6"),
    ]
    records: list[dict[str, Any]] = []
    for filename, _ in scenarios:
        base = load_scenario(ROOT / "configs/scenarios" / filename)
        for seed in range(base.seed, base.seed + SEED_COUNT):
            record = execute("full_system_native", filename, seed, "native", "none")
            records.append(record)
            print(
                "BASE "
                f"{base.scenario_id} seed={seed} "
                f"mode={record['actual_execution_provenance']['actual_execution_mode']}",
                flush=True,
            )
    ablations = [
        ("memory_disabled", "D4_temporary_occlusion_loss.yaml", "memory_disabled", "native"),
        (
            "prediction_cv_baseline",
            "D2_crossing_motorcycle.yaml",
            "prediction_cv_baseline",
            "native",
        ),
        (
            "fusion_bypassed",
            "D3_camera_lidar_degradation.yaml",
            "fusion_bypassed_research_ablation",
            "native",
        ),
        (
            "safety_disabled_sim_only",
            "D5_emergency_braking.yaml",
            "safety_disabled_sim_only",
            "native",
        ),
        ("python_native_comparison", "D5_emergency_braking.yaml", "none", "python"),
    ]
    for variant, filename, treatment, mode in ablations:
        base = load_scenario(ROOT / "configs/scenarios" / filename)
        for seed in range(base.seed, base.seed + SEED_COUNT):
            record = execute(variant, filename, seed, mode, treatment)
            records.append(record)
            print(
                "ABLATION "
                f"{variant} seed={seed} "
                f"mode={record['actual_execution_provenance']['actual_execution_mode']}",
                flush=True,
            )
    (OUT / "all_run_records.json").write_text(
        json.dumps(records, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
