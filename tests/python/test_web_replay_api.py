from __future__ import annotations

import json
from collections.abc import Generator
from pathlib import Path
from typing import Any

import pytest

import web.server as replay_server


def _write_run(
    root: Path,
    *,
    variant: str,
    scenario_id: str,
    seed: int,
    mode: str,
    actual_mode: str = "python",
    safety_enabled: bool = True,
) -> dict[str, Any]:
    record = {
        "variant": variant,
        "treatment": "full_system" if variant == "full_system_native" else "safety_disabled",
        "scenario_id": scenario_id,
        "scenario_file": f"configs/scenarios/{scenario_id}.yaml",
        "seed": seed,
        "autonomy_mode": mode,
        "requested_execution_mode": "auto",
        "actual_execution_provenance": {
            "actual_execution_mode": actual_mode,
            "native_operations_invoked": int(actual_mode == "native"),
            "python_operations_invoked": int(actual_mode != "native"),
        },
        "config_hash": f"fixture-{scenario_id}-{seed}",
        "num_frames": 2,
        "duration_s": 1.0,
        "metrics": {"collision_count": 0},
        "wall_time_s": 0.01,
    }
    run_dir = root / "runs" / variant / scenario_id / f"seed-{seed}"
    run_dir.mkdir(parents=True)
    (run_dir / "evaluation_record.json").write_text(json.dumps(record), encoding="utf-8")
    (run_dir / "config.resolved.json").write_text(
        json.dumps({"name": scenario_id, "map": {}, "ego": {}, "agents": [], "sensors": []}),
        encoding="utf-8",
    )

    rows = []
    for frame_id in range(2):
        closed_loop = mode == "closed_loop"
        rows.append(
            {
                "frame_id": frame_id,
                "timestamp_s": float(frame_id),
                "ego_gt": {
                    "pose": {"x_m": float(frame_id), "y_m": 0.0, "yaw_rad": 0.0},
                    "speed_m_s": 5.0,
                    "accel_m_s2": 0.0,
                    "steer_rad": 0.0,
                },
                "ego_odometry": None,
                "gt_objects": [],
                "sensor_frames": [],
                "tracks": [],
                "world_state": {"objects": []} if closed_loop else None,
                "predictions": {"predictions": []} if closed_loop else None,
                "risk": {"overall_risk": 0.0} if closed_loop else None,
                "decision": {"behavior": "cruise"} if closed_loop else None,
                "plan": (
                    {
                        "planning_status": "ok",
                        "selected_id": "candidate-1",
                        "candidates": [
                            {
                                "candidate_id": "candidate-1",
                                "states": [{"x_m": frame_id, "y_m": 0.0}],
                            }
                        ],
                    }
                    if closed_loop
                    else None
                ),
                "proposed_command": None,
                "applied_command": None,
                "safety_verdict": {"approved": True} if closed_loop and safety_enabled else None,
                "events": [],
            }
        )
    (run_dir / "run_log.jsonl").write_text(
        "".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8"
    )
    return record


@pytest.fixture
def sample_campaign(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> Generator[tuple[dict[str, Any], ...], None, None]:
    root = tmp_path / "evaluation"
    _write_run(
        root,
        variant="full_system_native",
        scenario_id="D1_bus_occluded_pedestrian",
        seed=101,
        mode="closed_loop",
        actual_mode="native",
    )
    _write_run(
        root,
        variant="full_system_native",
        scenario_id="D5_emergency_braking",
        seed=105,
        mode="closed_loop",
        actual_mode="native",
    )
    _write_run(
        root,
        variant="full_system_native",
        scenario_id="S2_lead_vehicle_brake",
        seed=42,
        mode="open_loop",
    )
    _write_run(
        root,
        variant="safety_disabled_sim_only",
        scenario_id="D5_emergency_braking",
        seed=105,
        mode="closed_loop",
        safety_enabled=False,
    )
    monkeypatch.setattr(replay_server, "EVALUATION_ROOT", root)
    replay_server.records.cache_clear()
    replay_server.replay_rows.cache_clear()
    yield replay_server.records()
    replay_server.records.cache_clear()
    replay_server.replay_rows.cache_clear()


def test_experiment_listing_maps_records_without_campaign_artifacts(
    sample_campaign: tuple[dict[str, Any], ...],
) -> None:
    assert len(sample_campaign) == 4
    d5 = next(row for row in sample_campaign if row["scenario_id"] == "D5_emergency_braking")
    public = replay_server.public_record(d5)
    assert public["evaluation_mode"] == "closed_loop"
    assert public["actual_execution_provenance"]["actual_execution_mode"] == "native"
    assert replay_server.experiment_key(replay_server.find_record(public["id"])) == public["id"]


def test_replay_exposes_subsystem_outputs_at_recorded_timestamps(
    sample_campaign: tuple[dict[str, Any], ...],
) -> None:
    row = next(row for row in sample_campaign if row["scenario_id"] == "D1_bus_occluded_pedestrian")
    replay = replay_server.replay_data(replay_server.experiment_key(row))
    assert len(replay["frames"]) == row["num_frames"]
    frame = replay["frames"][1]
    assert frame["timestamp_s"] == row["duration_s"]
    assert frame["ego"]["pose"]["x_m"] != replay["frames"][0]["ego"]["pose"]["x_m"]
    assert frame["world_state"] is not None
    assert frame["risk"] is not None
    assert frame["plan"]["selected_id"] == "candidate-1"
    assert frame["safety_verdict"]["approved"] is True


def test_open_loop_replay_does_not_invent_autonomy_outputs(
    sample_campaign: tuple[dict[str, Any], ...],
) -> None:
    row = next(row for row in sample_campaign if row["scenario_id"] == "S2_lead_vehicle_brake")
    replay = replay_server.replay_data(replay_server.experiment_key(row))
    frame = replay["frames"][0]
    assert row["autonomy_mode"] == "open_loop"
    assert frame["risk"] is None
    assert frame["world_state"] is None
    assert frame["predictions"] == []
    assert frame["safety_verdict"] is None


def test_safety_disabled_replay_keeps_missing_verdict_missing(
    sample_campaign: tuple[dict[str, Any], ...],
) -> None:
    row = next(row for row in sample_campaign if row["variant"] == "safety_disabled_sim_only")
    replay = replay_server.replay_data(replay_server.experiment_key(row))
    assert replay["experiment"]["evaluation_mode"] == "closed_loop"
    assert all(frame["safety_verdict"] is None for frame in replay["frames"])
