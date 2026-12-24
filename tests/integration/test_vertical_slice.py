"""End-to-end Day 1 vertical slice, determinism and ground-truth isolation tests."""

from __future__ import annotations

import inspect
import json
from pathlib import Path

import pytest
from mosaic_common import GroundTruthState, load_scenario
from mosaic_common.errors import GroundTruthIsolationError
from mosaic_eval import VerticalSliceRunner, assert_no_ground_truth
from mosaic_perception import DetectionPipeline, SyntheticDetectionPerception
from mosaic_tracking import MultiObjectTracker

ROOT = Path(__file__).resolve().parents[2]


def test_ground_truth_isolation_runtime_guard():
    gt = GroundTruthState(
        run_id="r",
        frame_id=0,
        timestamp_s=0.0,
        ego={"pose": {"x_m": 0.0, "y_m": 0.0}},
    )
    with pytest.raises(GroundTruthIsolationError):
        assert_no_ground_truth([gt], "perception")


def test_ground_truth_isolation_contract_signatures():
    """Autonomy entrypoints must not accept a GroundTruthState parameter."""
    for fn in (
        SyntheticDetectionPerception.detect,
        DetectionPipeline.process,
        MultiObjectTracker.update,
    ):
        params = inspect.signature(fn).parameters
        for name, param in params.items():
            if name == "self":
                continue
            assert "GroundTruthState" not in str(param.annotation)


def test_vertical_slice_deterministic_and_outputs(tmp_path):
    cfg = load_scenario(ROOT / "configs" / "scenarios" / "S1_straight_clear.yaml")
    out_a = tmp_path / "run_a"
    out_b = tmp_path / "run_b"
    report_a = VerticalSliceRunner(cfg, out_a).run()
    report_b = VerticalSliceRunner(cfg, out_b).run()
    assert report_a.metrics == report_b.metrics
    assert (out_a / "run_log.jsonl").read_bytes() == (out_b / "run_log.jsonl").read_bytes()
    assert (out_a / "tracks.jsonl").read_bytes() == (out_b / "tracks.jsonl").read_bytes()

    for name in (
        "run_log.jsonl",
        "tracks.jsonl",
        "runtime_log.jsonl",
        "metadata.json",
        "report.json",
        "report.md",
    ):
        assert (out_a / name).is_file(), name
    metadata = json.loads((out_a / "metadata.json").read_text(encoding="utf-8"))
    assert metadata["config_hash"] == report_a.config_hash
    assert metadata["seed"] == cfg.seed

    lines = (out_a / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
    log_rows = [json.loads(line) for line in lines]
    assert len(log_rows) == report_a.num_frames == 101
    assert all("sensor_frames" in row and "tracks" in row for row in log_rows)
    assert report_a.metrics["pos_rmse_m"] > 0
    assert report_a.metrics["pos_rmse_m"] < 0.5
    assert report_a.metrics["id_switches"] == 0
    assert report_a.metrics["track_completeness"] > 0.95
    runtime = report_a.diagnostics["runtime"]
    assert runtime["mean_tick_ms"] >= 0
    assert runtime["p95_tick_ms"] >= runtime["mean_tick_ms"]


def test_s2_braking_scenario_executes_and_records_collision(tmp_path):
    cfg = load_scenario(ROOT / "configs" / "scenarios" / "S2_lead_vehicle_brake.yaml")
    report = VerticalSliceRunner(cfg, tmp_path).run()
    assert report.num_frames == 121
    assert report.metrics["collision_count"] > 0
    assert report.metrics["track_completeness"] > 0.9
    assert report.metrics["pos_rmse_m"] < 0.5
    lines = (tmp_path / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
    log_rows = [json.loads(line) for line in lines]
    assert any(row["events"] for row in log_rows)
