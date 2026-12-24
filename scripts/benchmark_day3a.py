from __future__ import annotations

import argparse
import cProfile
import hashlib
import json
import platform
import pstats
import statistics
import subprocess
import sys
import tempfile
import time
import tracemalloc
from pathlib import Path
from typing import Any

from mosaic_common.config import load_scenario
from mosaic_common.logging import JsonlLogger
from mosaic_eval.runner import VerticalSliceRunner

ROOT = Path(__file__).resolve().parents[1]

SCENARIOS = [
    "S1_straight_clear",
    "S2_lead_vehicle_brake",
    "D1_bus_occluded_pedestrian",
    "D2_crossing_motorcycle",
    "D3_camera_lidar_degradation",
    "D4_temporary_occlusion_loss",
    "D5_emergency_braking",
    "D6_combined_uncertainty_occlusion",
]

COMPONENT_KEYS = [
    "sensors",
    "perception_tracking",
    "world_model",
    "prediction",
    "risk",
    "decision",
    "planning",
    "control",
]

PROFILE_BUCKETS = {
    "A_Simulation": (
        "mosaic_sim.engine",
        "mosaic_sim.environment",
        "mosaic_sim.sensors",
        "mosaic_sim.dynamics",
    ),
    "B_Geometry": ("mosaic_common.geometry",),
    "C_PerceptionTracking": ("mosaic_perception", "mosaic_fusion", "mosaic_tracking"),
    "D_WorldModel": ("mosaic_world_model",),
    "E_Prediction": ("mosaic_prediction",),
    "F_PlanningRiskDecision": ("mosaic_planning", "mosaic_risk"),
    "G_ControlSafety": ("mosaic_control", "mosaic_safety"),
    "H_LoggingSerialization": ("pydantic.main", "json", "mosaic_common.logging"),
    "I_Evaluation": ("mosaic_eval",),
    "J_ThirdParty": ("numpy", "scipy", "yaml", "pydantic"),
    "K_PythonRuntime": ("built-in",),
}


def stats(values: list[float]) -> dict[str, float | int]:
    if not values:
        return {"count": 0, "min_ms": 0.0, "median_ms": 0.0, "max_ms": 0.0, "mean_ms": 0.0}
    return {
        "count": len(values),
        "min_ms": round(min(values), 3),
        "median_ms": round(statistics.median(values), 3),
        "max_ms": round(max(values), 3),
        "mean_ms": round(statistics.fmean(values), 3),
    }


def measure_python_startup(repeats: int = 3) -> dict[str, Any]:
    samples = []
    for _ in range(repeats):
        t0 = time.perf_counter()
        subprocess.run(
            [sys.executable, "-c", "import mosaic_eval.runner"],
            check=True,
            capture_output=True,
            cwd=str(ROOT),
        )
        samples.append((time.perf_counter() - t0) * 1000.0)
    return {
        "description": "cold subprocess: python -c 'import mosaic_eval.runner'",
        **stats(samples),
    }


def hash_run_log(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def timed_run(cfg: Any, out_dir: Path) -> dict[str, Any]:
    orig_write_all = JsonlLogger.write_all
    orig_write_text = Path.write_text
    io_acc = [0.0]
    io_calls = [0]

    def wrapped_write_all(self: Any, rows: Any) -> None:
        t0 = time.perf_counter()
        orig_write_all(self, rows)
        io_acc[0] += (time.perf_counter() - t0) * 1000.0
        io_calls[0] += 1

    def wrapped_write_text(self: Path, *args: Any, **kwargs: Any) -> int:
        t0 = time.perf_counter()
        res = orig_write_text(self, *args, **kwargs)
        io_acc[0] += (time.perf_counter() - t0) * 1000.0
        io_calls[0] += 1
        return res

    JsonlLogger.write_all = wrapped_write_all
    Path.write_text = wrapped_write_text
    try:
        t0 = time.perf_counter()
        runner = VerticalSliceRunner(cfg, out_dir)
        t1 = time.perf_counter()
        report = runner.run()
        t2 = time.perf_counter()
    finally:
        JsonlLogger.write_all = orig_write_all
        Path.write_text = orig_write_text

    runtime_lines = (out_dir / "runtime_log.jsonl").read_text(encoding="utf-8").splitlines()
    runtime_rows = json.loads(runtime_lines[-1])
    runtime_log = [json.loads(line) for line in runtime_lines]
    tick_sum = sum(r["timings_ms"]["total"] for r in runtime_log)
    component_ms = {
        k: sum(r["timings_ms"].get(k, 0.0) for r in runtime_log) for k in COMPONENT_KEYS
    }
    return {
        "init_ms": (t1 - t0) * 1000.0,
        "run_ms": (t2 - t1) * 1000.0,
        "total_ms": (t2 - t0) * 1000.0,
        "metadata_wall_ms": float(report.metadata["wall_time_ms"]),
        "tick_sum_ms": tick_sum,
        "file_io_ms": io_acc[0],
        "file_io_calls": io_calls[0],
        "frames": len(runtime_log),
        "last_timings_ms": runtime_rows["timings_ms"],
        "component_ms": component_ms,
        "run_log_sha256": hash_run_log(out_dir / "run_log.jsonl"),
        "metrics": {
            "collision_count": report.metrics.get("collision_count"),
            "collision_episodes": report.metrics.get("collision_episodes"),
            "min_ego_gt_clearance_m": report.metrics.get("min_ego_gt_clearance_m"),
            "route_completion": report.metrics.get("route_completion"),
            "safety_interventions": report.metrics.get("safety_interventions"),
        },
    }


def measure_memory(cfg: Any, out_dir: Path) -> dict[str, Any]:
    tracemalloc.start()
    try:
        runner = VerticalSliceRunner(cfg, out_dir)
        runner.run()
        _, peak = tracemalloc.get_traced_memory()
    finally:
        tracemalloc.stop()
    return {"peak_traced_mib": round(peak / (1024 * 1024), 3)}


def profile_scenario(cfg: Any, out_dir: Path) -> dict[str, Any]:
    runner = VerticalSliceRunner(cfg, out_dir)
    prof = cProfile.Profile()
    t0 = time.perf_counter()
    prof.enable()
    runner.run()
    prof.disable()
    profiled_wall_ms = (time.perf_counter() - t0) * 1000.0
    st = pstats.Stats(prof)
    total_cum = sum(s[3] for s in st.stats.values() if s[2] == 1) or 1.0

    buckets: dict[str, dict[str, float]] = {}
    for key in PROFILE_BUCKETS:
        buckets[key] = {"tottime_s": 0.0, "cumtime_s": 0.0, "calls": 0}
    top: list[dict[str, Any]] = []
    for (filename, lineno, func), (_cc, nc, tt, ct, _callers) in st.stats.items():
        short = f"{Path(filename).name}:{lineno}({func})"
        module = Path(filename).stem
        matched = None
        for bname, prefixes in PROFILE_BUCKETS.items():
            if any(module == p or module.startswith(p + ".") for p in prefixes) or (
                bname == "K_PythonRuntime" and filename.startswith("<")
            ):
                matched = bname
                break
        if matched:
            buckets[matched]["tottime_s"] += tt
            buckets[matched]["cumtime_s"] += ct
            buckets[matched]["calls"] += nc
        top.append(
            {
                "function": short,
                "module": module,
                "calls": nc,
                "tottime_s": round(tt, 4),
                "cumtime_s": round(ct, 4),
            }
        )
    top.sort(key=lambda x: x["cumtime_s"], reverse=True)
    for bucket in buckets.values():
        bucket["tottime_s"] = round(bucket["tottime_s"], 4)
        bucket["cumtime_s"] = round(bucket["cumtime_s"], 4)
    return {
        "profiled_wall_ms": round(profiled_wall_ms, 3),
        "total_calls": st.total_calls,
        "primitive_calls": getattr(st, "prim_calls", st.total_calls),
        "root_cumtime_s": round(total_cum, 4),
        "buckets": buckets,
        "top_functions": top[:40],
    }


def bench_fn(label: str, iterations: int, fn: Any) -> dict[str, Any]:
    t0 = time.perf_counter()
    for _ in range(iterations):
        fn()
    dt = (time.perf_counter() - t0) * 1000.0
    return {
        "label": label,
        "iterations": iterations,
        "total_ms": round(dt, 3),
        "us_per_call": round(dt * 1000.0 / iterations, 3),
    }


def load_realistic_fixtures(scratch: Path) -> dict[str, Any]:
    from mosaic_common.types import Decision, PredictionSet, WorldState
    from mosaic_planning.trajectory import Plan

    cfg = load_scenario(ROOT / "configs/scenarios/D5_emergency_braking.yaml")
    out = scratch / "fixture_d5"
    runner = VerticalSliceRunner(cfg, out)
    runner.run()
    rows = [
        json.loads(line)
        for line in (out / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    mid = rows[len(rows) // 2]
    world = WorldState.model_validate(mid["world_state"])
    predictions = PredictionSet.model_validate(mid["predictions"])
    decision = Decision.model_validate(mid["decision"])
    plan = Plan.model_validate(mid["plan"])
    return {
        "cfg": cfg,
        "world": world,
        "predictions": predictions,
        "decision": decision,
        "candidate": plan.candidates[0],
        "ego_dims": (cfg.ego.length_m, cfg.ego.width_m),
        "lane_centers": tuple(runner.sim.environment.lane_centers_y_m),
        "mid_row": mid,
    }


def run_microbenchmarks(scratch: Path) -> dict[str, Any]:
    from mosaic_common.geometry import obb_clearance, obb_overlap, swept_obb_overlap
    from mosaic_common.types import VehicleState
    from mosaic_planning.costs import evaluate_candidate
    from mosaic_prediction.models import generate_trajectory
    from mosaic_sim.dynamics import bicycle_step

    fx = load_realistic_fixtures(scratch)
    cfg = fx["cfg"]
    gt_ego = fx["mid_row"]["ego_gt"]
    gt_obj = fx["mid_row"]["gt_objects"][0] if fx["mid_row"]["gt_objects"] else None
    dims = (cfg.ego.length_m, cfg.ego.width_m)
    obj_dims = (4.5, 2.0)
    ax, ay, ayaw = gt_ego["pose"]["x_m"], gt_ego["pose"]["y_m"], gt_ego["pose"]["yaw_rad"]
    bx, by, byaw = (
        float(gt_obj["pose"]["x_m"]),
        float(gt_obj["pose"]["y_m"]),
        float(gt_obj["pose"]["yaw_rad"]),
    ) if gt_obj else (ax + 20.0, ay + 1.0, 0.0)
    states: list[dict[str, Any]] = []
    for i in range(12):
        offset = 4.0 + i * 3.0
        states.append(
            {
                "a": (ax, ay + i * 0.1, ayaw),
                "b": (bx + offset, by + i * 0.5, byaw + i * 0.05),
            }
        )

    sizes = [
        ("small_1_agent", 1, 4000),
        ("medium_4_agents", 4, 1200),
        ("larger_12_agents", 12, 350),
    ]
    results: dict[str, Any] = {
        "workload": "realistic D5 mid-run OBB poses replicated across agent counts"
    }
    for kind, count, iters in sizes:
        pairs = [
            (ax, ay, ayaw, dims[0], dims[1], *states[i % count]["b"], *obj_dims)
            for i in range(count)
        ]
        results[f"obb_overlap_{kind}"] = {
            "agents": count,
            **bench_fn(
                f"obb_overlap_{kind}", iters, lambda p=pairs: [obb_overlap(*x) for x in p]
            ),
        }
        results[f"obb_clearance_{kind}"] = {
            "agents": count,
            **bench_fn(
                f"obb_clearance_{kind}", iters, lambda p=pairs: [obb_clearance(*x) for x in p]
            ),
        }
        swept = [
            (
                states[i % count]["a"],
                states[i % count]["a"],
                dims,
                states[i % count]["b"],
                states[i % count]["b"],
                obj_dims,
            )
            for i in range(count)
        ]
        results[f"swept_obb_overlap_{kind}"] = {
            "agents": count,
            **bench_fn(
                f"swept_obb_overlap_{kind}",
                iters,
                lambda s=swept: [swept_obb_overlap(*x) for x in s],
            ),
        }
        v = VehicleState(
            pose=type(fx["world"].ego.pose)(**gt_ego["pose"]),
            speed_m_s=float(gt_ego["speed_m_s"]),
            accel_m_s2=float(gt_ego["accel_m_s2"]),
            steer_rad=float(gt_ego["steer_rad"]),
        )
        results[f"bicycle_step_{kind}"] = {
            "agents": count,
            **bench_fn(
                f"bicycle_step_{kind}",
                iters,
                lambda v=v, n=count: [
                    bicycle_step(
                        v, -1.5, 0.02, 0.1, wheelbase_m=cfg.ego.wheelbase_m
                    )
                    for _ in range(n)
                ],
            ),
        }

    results["evaluate_candidate"] = {
        "workload": "realistic D5 mid-run candidate/world/predictions/decision",
        **bench_fn(
            "evaluate_candidate",
            300,
            lambda: evaluate_candidate(
                fx["candidate"],
                fx["world"],
                fx["predictions"],
                fx["decision"],
                fx["lane_centers"],
                ego_dims=fx["ego_dims"],
                safety_margin_m=2.0,
            ),
        ),
    }
    wo = fx["world"].objects[0] if fx["world"].objects else None
    if wo is not None:
        results["generate_trajectory"] = {
            "workload": "realistic D5 mid-run WorldObject CV/CTRV/lane hypotheses",
            **bench_fn(
                "generate_trajectory",
                400,
                lambda: [
                    generate_trajectory(
                        wo, model, 3.0, 0.1, float(fx["world"].timestamp_s),
                        hypothesis_id="bench", lane_centers_y_m=fx["lane_centers"],
                    )
                    for model in ("cv", "ctrv", "lane_following")
                ],
            ),
        }

    from mosaic_common.types import ControlCommand
    from mosaic_sim.engine import SimulationEngine

    def sim_step_once() -> None:
        local = SimulationEngine(cfg)
        local_cmd = ControlCommand(
            run_id=cfg.scenario_id,
            frame_id=0,
            timestamp_s=0.1,
            accel_m_s2=0.0,
            steer_rad=0.0,
            source="open_loop",
        )
        for _ in range(20):
            if local.clock.done:
                local = SimulationEngine(cfg)
            local.step(local_cmd)

    results["simulation_step_D5"] = {
        "workload": "SimulationEngine.step on D5 (1 other agent), 20 steps per iteration",
        **bench_fn("SimulationEngine.step_x20", 40, sim_step_once),
    }
    return results


def write_outputs(out_dir: Path, data: dict[str, Any]) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "benchmark_summary.json").write_text(
        json.dumps(data["scenario"], indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    (out_dir / "component_profile.json").write_text(
        json.dumps(data["profile"], indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    (out_dir / "microbenchmarks.json").write_text(
        json.dumps(data["micro"], indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    lines = [
        "# Day 3A Python Performance Baseline",
        "",
        f"Python startup ({data['startup']['description']}): median "
        f"{data['startup']['median_ms']} ms, min {data['startup']['min_ms']} ms, "
        f"max {data['startup']['max_ms']} ms.",
        "",
        "| Scenario | Frames | Median run (ms) | Min (ms) | Max (ms) | Steps/sec | "
        "Sim s/wall s | Peak mem (MiB) | Deterministic |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for name, v in data["scenario"]["scenarios"].items():
        med = v["run_ms"]["median_ms"]
        steps_s = 1000.0 * v["frames"] / med
        sim_s = v["duration_s"] / (med / 1000.0)
        lines.append(
            f"| {name} | {v['frames']} | {med:.2f} | {v['run_ms']['min_ms']:.2f} | "
            f"{v['run_ms']['max_ms']:.2f} | {steps_s:.2f} | {sim_s:.4f} | "
            f"{v['memory']['peak_traced_mib']} | {v['deterministic']} |"
        )
    lines += [
        "",
        "Component execution times (median summed per scenario, ms):",
        "",
        "| Scenario | " + " | ".join(COMPONENT_KEYS) + " | File I/O |",
        "|---|" + "---:|" * (len(COMPONENT_KEYS) + 1),
    ]
    for name, v in data["scenario"]["scenarios"].items():
        comp = v["component_median_ms"]
        lines.append(
            f"| {name} | " + " | ".join(f"{comp[k]:.2f}" for k in COMPONENT_KEYS)
            + f" | {v['file_io_ms']['median_ms']:.2f} |"
        )
    (out_dir / "benchmark_summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")

    plines = [
        "# Day 3A cProfile Subsystem Attribution",
        "",
        "cProfile adds instrumentation overhead and is reported separately from normal timing.",
        "",
    ]
    for name, v in data["profile"]["scenarios"].items():
        plines += [
            f"## {name}",
            "",
            f"Profiled wall: {v['profiled_wall_ms']} ms; total calls: {v['total_calls']}.",
            "",
            "| Bucket | Total execution time (s) | % profiled runtime | Call count | "
            "Avg per call (ms) | Cumulative time (s) |",
            "|---|---:|---:|---:|---:|---:|",
        ]
        for bname, b in v["buckets"].items():
            if b["tottime_s"] <= 0.0 and b["calls"] == 0:
                continue
            pct = 100.0 * b["tottime_s"] / max(v["root_cumtime_s"], 1e-9)
            avg = 1000.0 * b["tottime_s"] / max(b["calls"], 1)
            plines.append(
                f"| {bname} | {b['tottime_s']:.4f} | {pct:.2f}% | {b['calls']} | "
                f"{avg:.4f} | {b['cumtime_s']:.4f} |"
            )
        plines.append("")
    (out_dir / "component_profile.md").write_text("\n".join(plines) + "\n", encoding="utf-8")

    mlines = [
        "# Day 3A Microbenchmarks",
        "",
        "| Workload | Iterations | Total (ms) | us/call | Agents |",
        "|---|---:|---:|---:|---:|",
    ]
    for key, v in data["micro"].items():
        if isinstance(v, dict) and "total_ms" in v:
            mlines.append(
                f"| {key} | {v['iterations']} | {v['total_ms']:.3f} | {v['us_per_call']:.3f} | "
                f"{v.get('agents', '-')} |"
            )
    (out_dir / "microbenchmarks.md").write_text("\n".join(mlines) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description="Day 3A serial Python performance benchmark")
    parser.add_argument("--runs", type=int, default=5)
    parser.add_argument("--warmup", type=int, default=1)
    parser.add_argument("--quick", action="store_true", help="2 measured runs, profile D5 only")
    parser.add_argument(
        "--profile-scenarios",
        default="S2_lead_vehicle_brake,D1_bus_occluded_pedestrian,D2_crossing_motorcycle,D5_emergency_braking,D6_combined_uncertainty_occlusion",
        help="comma-separated scenarios to cProfile (separate runs)",
    )
    parser.add_argument(
        "--output-dir", type=Path, default=ROOT / "outputs/baselines/day3a_python_performance"
    )
    args = parser.parse_args()
    runs = 2 if args.quick else args.runs
    out_dir = args.output_dir.resolve()
    profile_scenarios = {s.strip() for s in args.profile_scenarios.split(",") if s.strip()}

    startup = measure_python_startup()
    scenario_results: dict[str, Any] = {}
    profile_results: dict[str, Any] = {}
    with tempfile.TemporaryDirectory(prefix="mosaic_day3a_") as tmp:
        scratch = Path(tmp)
        for name in SCENARIOS:
            cfg_path = ROOT / "configs/scenarios" / f"{name}.yaml"
            cfg = load_scenario(cfg_path)
            for _ in range(args.warmup):
                warm_out = scratch / f"{name}_warm"
                timed_run(cfg, warm_out)
            mem = measure_memory(cfg, scratch / f"{name}_mem")
            samples = []
            for i in range(runs):
                samples.append(timed_run(cfg, scratch / f"{name}_r{i}"))
            hashes = {s["run_log_sha256"] for s in samples}
            frames = samples[0]["frames"]
            run_times = [s["run_ms"] for s in samples]
            total_times = [s["total_ms"] for s in samples]
            io_times = [s["file_io_ms"] for s in samples]
            tick_times = [s["tick_sum_ms"] for s in samples]
            comp_median = {
                k: round(statistics.median([s["component_ms"][k] for s in samples]), 3)
                for k in COMPONENT_KEYS
            }
            scenario_results[name] = {
                "scenario_id": cfg.scenario_id,
                "seed": cfg.seed,
                "mode": cfg.autonomy.mode,
                "dt_s": cfg.dt_s,
                "duration_s": cfg.duration_s,
                "frames": frames,
                "run_ms": stats(run_times),
                "total_with_init_ms": stats(total_times),
                "tick_execution_ms": stats(tick_times),
                "file_io_ms": stats(io_times),
                "component_median_ms": comp_median,
                "memory": mem,
                "deterministic": len(hashes) == 1,
                "run_log_sha256": sorted(hashes)[0],
                "metrics": samples[0]["metrics"],
            }
            print(
                f"[benchmark] {name}: median {scenario_results[name]['run_ms']['median_ms']} ms, "
                f"deterministic={scenario_results[name]['deterministic']}",
                flush=True,
            )
            if name in profile_scenarios:
                profile_results[name] = profile_scenario(cfg, scratch / f"{name}_profile")
                print(f"[profile] {name}: {profile_results[name]['total_calls']} calls", flush=True)
        micro = run_microbenchmarks(scratch)
        print("[micro] done", flush=True)

    env = {
        "platform": platform.platform(),
        "python_version": sys.version,
        "cpu": platform.processor(),
        "numpy": __import__("numpy").__version__,
        "torch": "not imported in benchmark",
        "measured_at_local_time": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    summary = {
        "environment": env,
        "startup": startup,
        "protocol": {
            "warmup_runs": args.warmup,
            "measured_runs": runs,
            "serial": True,
            "timing_instrumentation": (
                "none in measured runs; tracemalloc and cProfile run separately"
            ),
            "file_io_separation": "JsonlLogger.write_all and Path.write_text wrapped during run()",
        },
        "scenarios": scenario_results,
    }
    write_outputs(
        out_dir,
        {
            "startup": startup,
            "scenario": summary,
            "profile": {
                "protocol": "cProfile separate run per scenario",
                "scenarios": profile_results,
            },
            "micro": micro,
        },
    )
    print(f"Wrote results to {out_dir}")


if __name__ == "__main__":
    main()
