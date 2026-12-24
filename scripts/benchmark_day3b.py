from __future__ import annotations

import argparse
import hashlib
import json
import platform
import random
import statistics
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

from mosaic_common import load_scenario
from mosaic_common.geometry import obb_clearance, obb_overlap, swept_obb_overlap
from mosaic_common.native import (
    build_batch_spec,
    evaluate_candidates_native,
    native_module,
    native_version,
)
from mosaic_eval.runner import VerticalSliceRunner
from mosaic_planning.costs import _uncertainty_radius, evaluate_candidate
from mosaic_planning.trajectory import generate_candidates

ROOT = Path(__file__).resolve().parents[1]
OUT_DIR = ROOT / "outputs" / "baselines" / "day3b_native_cpp"
SCENARIOS = [
    "S2_lead_vehicle_brake",
    "D1_bus_occluded_pedestrian",
    "D5_emergency_braking",
    "D6_combined_uncertainty_occlusion",
]


def stats(values: list[float]) -> dict[str, float | int]:
    if not values:
        return {"count": 0, "min_ms": 0.0, "median_ms": 0.0, "max_ms": 0.0, "mean_ms": 0.0}
    return {
        "count": len(values),
        "min_ms": round(min(values), 6),
        "median_ms": round(statistics.median(values), 6),
        "max_ms": round(max(values), 6),
        "mean_ms": round(statistics.fmean(values), 6),
    }


def speedup(py: dict[str, Any], native: dict[str, Any]) -> dict[str, float]:
    py_med = py["median_ms"]
    na_med = native["median_ms"]
    return {
        "median_speedup_x": round(py_med / na_med, 3) if na_med > 0 else 0.0,
        "min_speedup_x": round(py["min_ms"] / native["max_ms"], 3)
        if native["max_ms"] > 0
        else 0.0,
        "max_speedup_x": round(py["max_ms"] / native["min_ms"], 3)
        if native["min_ms"] > 0
        else 0.0,
    }


def time_call(fn: Any, runs: int) -> list[float]:
    samples = []
    for _ in range(runs):
        t0 = time.perf_counter()
        fn()
        samples.append((time.perf_counter() - t0) * 1000.0)
    return samples


def microbenchmarks(runs: int) -> dict[str, Any]:
    mod = native_module()
    rng = random.Random(2026)
    obb_args = tuple(
        rng.uniform(-6, 6) if i in (0, 1, 5, 6) else rng.uniform(-0.5, 0.5)
        if i in (2, 7)
        else rng.uniform(1.5, 5.0)
        if i in (3, 8)
        else rng.uniform(1.0, 2.5)
        for i in range(10)
    )
    pose_args = (
        (0.0, 0.0, 0.0),
        (10.0, 2.0, 0.1),
        (4.5, 2.0),
        (5.0, 1.0, 0.0),
        (5.0, 1.0, 0.0),
        (4.0, 2.0),
        12,
    )
    cov = (1.2, 0.4, 2.5)

    native_poses = (
        mod.Pose2(*pose_args[0]),
        mod.Pose2(*pose_args[1]),
        mod.VehicleDimensions(*pose_args[2]),
        mod.Pose2(*pose_args[3]),
        mod.Pose2(*pose_args[4]),
        mod.VehicleDimensions(*pose_args[5]),
    )

    py_clear = stats(time_call(lambda: obb_clearance(*obb_args), runs))
    na_clear = stats(time_call(lambda: mod.obb_clearance(*obb_args), runs))
    py_overlap = stats(time_call(lambda: obb_overlap(*obb_args), runs))
    na_overlap = stats(time_call(lambda: mod.obb_overlap(*obb_args), runs))
    py_swept = stats(
        time_call(
            lambda: swept_obb_overlap(
                pose_args[0], pose_args[1], pose_args[2],
                pose_args[3], pose_args[4], pose_args[5], pose_args[6],
            ),
            runs,
        )
    )
    na_swept = stats(time_call(lambda: mod.swept_obb_overlap(*native_poses, 12), runs))
    py_unc = stats(time_call(lambda: _uncertainty_radius(cov, 2.0), runs))
    na_unc = stats(time_call(lambda: mod.uncertainty_radius(*cov, 2.0), runs))

    return {
        "obb_clearance": {"python": py_clear, "native": na_clear, **speedup(py_clear, na_clear)},
        "obb_overlap": {
            "python": py_overlap, "native": na_overlap, **speedup(py_overlap, na_overlap)
        },
        "swept_obb_overlap": {
            "python": py_swept, "native": na_swept, **speedup(py_swept, na_swept)
        },
        "uncertainty_radius": {"python": py_unc, "native": na_unc, **speedup(py_unc, na_unc)},
    }


def capture_frame(scenario_name: str) -> dict[str, Any]:
    config = load_scenario(ROOT / "configs" / "scenarios" / f"{scenario_name}.yaml")
    with tempfile.TemporaryDirectory() as tmp:
        runner = VerticalSliceRunner(config, Path(tmp))
        runner.planner.use_native = False
        orig = runner.planner.plan
        captured: list[dict[str, Any]] = []

        def wrapped(world: Any, predictions: Any, decision: Any) -> Any:
            if len(captured) < 2 and world.objects:
                candidates = generate_candidates(
                    world,
                    decision,
                    runner.planner.lane_centers_y_m,
                    horizon_s=2.5,
                    dt_s=0.25,
                    emergency_decel_m_s2=runner.planner.emergency_decel_m_s2,
                )
                captured.append(
                    {
                        "candidates": candidates,
                        "world": world,
                        "predictions": predictions,
                        "decision": decision,
                        "lanes": runner.planner.lane_centers_y_m,
                        "ego_dims": runner.planner.ego_dims,
                    }
                )
            return orig(world, predictions, decision)

        runner.planner.plan = wrapped
        runner.run()
        return captured[-1] if captured else {}


def batch_benchmark(frame: dict[str, Any], runs: int) -> dict[str, Any] | None:
    if not frame:
        return None
    cands = frame["candidates"]
    args = (
        cands, frame["world"], frame["predictions"], frame["decision"],
        frame["lanes"], frame["ego_dims"], 2.0,
    )
    spec = build_batch_spec(*args)

    def py_loop() -> None:
        for cand in cands:
            evaluate_candidate(
                cand, frame["world"], frame["predictions"], frame["decision"],
                frame["lanes"], ego_dims=frame["ego_dims"], safety_margin_m=2.0,
            )

    py = stats(time_call(py_loop, runs))
    na = stats(time_call(lambda: evaluate_candidates_native(*args), runs))
    boundary = stats(time_call(lambda: build_batch_spec(*args), runs))
    return {
        "num_candidates": len(cands),
        "num_objects": len(frame["world"].objects),
        "num_predictions": len(frame["predictions"].predictions),
        "spec_state_count": len(spec.cand_states),
        "python": py,
        "native": na,
        "boundary_overhead": boundary,
        **speedup(py, na),
    }


def end_to_end(scenario_name: str, runs: int) -> dict[str, Any]:
    config = load_scenario(ROOT / "configs" / "scenarios" / f"{scenario_name}.yaml")

    def one(use_native: bool) -> tuple[float, str, float, dict[str, object]]:
        with tempfile.TemporaryDirectory() as tmp:
            runner = VerticalSliceRunner(config, Path(tmp))
            runner.planner.use_native = use_native
            t0 = time.perf_counter()
            runner.run()
            elapsed_ms = (time.perf_counter() - t0) * 1000.0
            log_hash = hashlib.sha256((Path(tmp) / "run_log.jsonl").read_bytes()).hexdigest()
            planning_ms = sum(
                row["timings_ms"].get("planning", 0.0) for row in runner._runtime_rows
            )
            return elapsed_ms, log_hash, planning_ms, runner.planner.execution_provenance

    py_times, na_times = [], []
    py_hash, na_hash = "", ""
    py_plan, na_plan = [], []
    py_provenance: dict[str, object] = {}
    native_provenance: dict[str, object] = {}
    for _ in range(runs):
        p_ms, p_hash, p_plan, py_provenance = one(False)
        n_ms, n_hash, n_plan, native_provenance = one(True)
        py_times.append(p_ms)
        na_times.append(n_ms)
        py_hash, na_hash = p_hash, n_hash
        py_plan.append(p_plan)
        na_plan.append(n_plan)
    py = stats(py_times)
    na = stats(na_times)
    return {
        "python": py,
        "native": na,
        "planning_time_python_ms": stats(py_plan),
        "planning_time_native_ms": stats(na_plan),
        "planning_speedup": speedup(
            stats(py_plan), stats(na_plan)
        ),
        **speedup(py, na),
        "run_log_identical": py_hash == na_hash,
        "python_run_log_sha256": py_hash,
        "native_run_log_sha256": na_hash,
        "execution_provenance": {
            "python_run": py_provenance,
            "native_run": native_provenance,
        },
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=5)
    parser.add_argument("--quick", action="store_true")
    args = parser.parse_args()
    runs = 2 if args.quick else args.runs
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {
        "timestamp_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "platform": platform.platform(),
        "python": sys.version,
        "native_version": native_version(),
        "runs_per_measurement": runs,
        "microbenchmarks": microbenchmarks(max(runs * 40, 200)),
        "batch": {},
        "end_to_end": {},
    }
    for name in SCENARIOS:
        frame = capture_frame(name)
        b = batch_benchmark(frame, max(runs * 4, 20))
        if b is not None:
            summary["batch"][name] = b
        summary["end_to_end"][name] = end_to_end(name, runs)
    (OUT_DIR / "benchmark_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    lines = [
        "# Day 3B Native Benchmark Results",
        "",
        f"- native_version: `{summary['native_version']}`",
        f"- runs_per_measurement: {runs}",
        "",
        "## Microbenchmarks",
        "",
        "| kernel | python median ms | native median ms | median speedup |",
        "|---|---:|---:|---:|",
    ]
    for key, val in summary["microbenchmarks"].items():
        lines.append(
            f"| {key} | {val['python']['median_ms']:.6f} | "
            f"{val['native']['median_ms']:.6f} | {val['median_speedup_x']:.2f}x |"
        )
    lines.extend(
        [
            "",
            "## End-to-End",
            "",
            "| scenario | python median ms | native median ms | end-to-end speedup | "
            "planning speedup | deterministic |",
            "|---|---:|---:|---:|---:|---|",
        ]
    )
    for name, val in summary["end_to_end"].items():
        lines.append(
            f"| {name} | {val['python']['median_ms']:.3f} | "
            f"{val['native']['median_ms']:.3f} | {val['median_speedup_x']:.2f}x | "
            f"{val['planning_speedup']['median_speedup_x']:.2f}x | {val['run_log_identical']} |"
        )
    (OUT_DIR / "benchmark_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
