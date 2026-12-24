from __future__ import annotations

import json
import signal
from pathlib import Path

import pytest
from mosaic_eval import run_experiment as cli

ROOT = Path(__file__).resolve().parents[2]
D1_CONFIG = ROOT / "configs" / "scenarios" / "D1_bus_occluded_pedestrian.yaml"


def _stderr_events(capsys: pytest.CaptureFixture[str]) -> list[dict[str, object]]:
    return [json.loads(line) for line in capsys.readouterr().err.splitlines() if line.strip()]


def test_artifact_manifest(tmp_path: Path) -> None:
    (tmp_path / "report.json").write_text("{}", encoding="utf-8")
    (tmp_path / "metadata.json").write_text("{}", encoding="utf-8")
    manifest = cli.artifact_manifest(tmp_path)
    assert set(manifest) == {"report.json", "metadata.json"}
    assert manifest["report.json"]["size_bytes"] == 2


def test_main_failure_emits_structured_events(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], tmp_path: Path
) -> None:
    def fail(self: object) -> object:
        raise RuntimeError("simulation exploded")

    monkeypatch.setattr(cli.VerticalSliceRunner, "run", fail)
    with pytest.raises(RuntimeError, match="simulation exploded"):
        cli.main(["--config", str(D1_CONFIG), "--out", str(tmp_path), "--no-convex"])
    events = _stderr_events(capsys)
    failed = [e for e in events if e["event"] == "simulation_failed"]
    assert len(failed) == 1
    assert failed[0]["severity"] == "error"
    assert failed[0]["status"] == "failed"
    assert failed[0]["stage"] == "simulation"
    assert failed[0]["error_type"] == "RuntimeError"
    assert failed[0]["run_id"] == "run_D1_bus_occluded_pedestrian_101"


def test_main_sigterm_marks_interrupted_and_returns_130(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], tmp_path: Path
) -> None:
    def interrupt(self: object) -> object:
        signal.raise_signal(signal.SIGTERM)
        raise AssertionError("signal handler did not fire")

    monkeypatch.setattr(cli.VerticalSliceRunner, "run", interrupt)
    code = cli.main(["--config", str(D1_CONFIG), "--out", str(tmp_path), "--no-convex"])
    assert code == 130
    events = _stderr_events(capsys)
    interrupted = [e for e in events if e["event"] == "simulation_interrupted"]
    assert len(interrupted) == 1
    assert interrupted[0]["severity"] == "warning"
    assert interrupted[0]["status"] == "interrupted"
    assert interrupted[0]["stage"] == "signal"
