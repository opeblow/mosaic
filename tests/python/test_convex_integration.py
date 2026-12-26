from __future__ import annotations

import copy
import json
import os
from pathlib import Path
from typing import Any

import pytest
from mosaic_common.config import load_scenario
from mosaic_common.convex_client import (
    ConvexClient,
    ConvexConfig,
    ConvexUnavailableError,
    ConvexValidationError,
    ExperimentRecorder,
    stable_experiment_id,
)
from mosaic_common.types import ExperimentReport
from mosaic_eval.runner import VerticalSliceRunner

ROOT = Path(__file__).resolve().parents[2]
D1_REPORT = ROOT / "tests" / "fixtures" / "sample_experiment_report.json"


def sample_report() -> ExperimentReport:
    report = ExperimentReport.model_validate_json(D1_REPORT.read_text(encoding="utf-8"))
    return report.model_copy(
        update={
            "run_id": "test_convex_run_001",
            "scenario_id": "test_convex_scenario",
            "seed": 4242,
            "config_hash": "audit_test_config_hash_001",
        }
    )


def sample_artifact_dir(tmp_path: Path) -> Path:
    artifact_dir = tmp_path / "sample-artifacts"
    artifact_dir.mkdir()
    for name, content in (
        ("report.json", D1_REPORT.read_text(encoding="utf-8")),
        ("metadata.json", json.dumps({"fixture": True})),
        ("run_log.jsonl", "{}\n"),
        ("runtime_log.jsonl", "{}\n"),
    ):
        (artifact_dir / name).write_text(content, encoding="utf-8")
    return artifact_dir


class FakeConvexBackend:
    """In-memory stand-in enforcing the same contract as convex/experiments.ts."""

    VALID_STATUS = {"registered", "running", "completed", "failed", "interrupted"}
    RANK = {"registered": 0, "running": 1, "completed": 2, "failed": 2, "interrupted": 2}

    def __init__(self) -> None:
        self.tables: dict[str, list[dict[str, Any]]] = {
            name: []
            for name in (
                "experiments",
                "experiment_configs",
                "scenario_metadata",
                "execution_status",
                "simulation_metrics",
                "experiment_artifacts",
                "execution_errors",
            )
        }
        self._next_id = 1

    def _insert(self, table: str, doc: dict[str, Any]) -> str:
        doc_id = f"fake_{table}_{self._next_id}"
        self._next_id += 1
        self.tables[table].append({"_id": doc_id, **copy.deepcopy(doc)})
        return doc_id

    def _find(self, table: str, **fields: Any) -> dict[str, Any] | None:
        for row in self.tables[table]:
            if all(row.get(k) == v for k, v in fields.items()):
                return row
        return None

    def call(self, path: str, args: dict[str, Any], kind: str = "mutation") -> Any:
        name = path.split(":")[-1]
        handler = getattr(self, f"_{name}")
        return handler(copy.deepcopy(args))

    def _validate_identity(self, args: dict[str, Any]) -> dict[str, Any] | None:
        if not args.get("stableId") or not str(args["stableId"]).strip():
            raise ConvexValidationError("stableId must not be empty")
        return self._find("experiments", stableId=args["stableId"])

    def _registerExperiment(self, args: dict[str, Any]) -> dict[str, Any]:
        for key in ("stableId", "runId", "scenarioId", "configHash"):
            if not args.get(key) or not str(args[key]).strip():
                raise ConvexValidationError(f"{key} must not be empty")
        if not isinstance(args.get("seed"), int):
            raise ConvexValidationError("seed must be an integer")
        exp = self._find("experiments", stableId=args["stableId"])
        if exp:
            if any(exp[k] != args[k] for k in ("runId", "scenarioId", "seed", "configHash")):
                raise ConvexValidationError("stableId identity conflict")
            exp["attempts"] += 1
            return {
                "experimentId": exp["_id"],
                "stableId": exp["stableId"],
                "created": False,
                "attempts": exp["attempts"],
            }
        doc = {
            **args,
            "status": "registered",
            "createdAt": args["timestamp"],
            "updatedAt": args["timestamp"],
            "attempts": 1,
        }
        doc.pop("timestamp", None)
        eid = self._insert("experiments", doc)
        self._insert(
            "execution_status",
            {
                "experimentId": eid,
                "stableId": args["stableId"],
                "status": "registered",
                "stage": "registration",
                "timestamp": args["timestamp"],
            },
        )
        return {"experimentId": eid, "stableId": args["stableId"], "created": True, "attempts": 1}

    def _upsertScenarioMetadata(self, args: dict[str, Any]) -> dict[str, Any]:
        existing = self._find("scenario_metadata", scenarioId=args["scenarioId"])
        if existing:
            existing["configHash"] = args["configHash"]
            return {"scenarioDocId": existing["_id"], "created": False}
        sid = self._insert(
            "scenario_metadata",
            {**args, "createdAt": args["timestamp"], "updatedAt": args["timestamp"]},
        )
        return {"scenarioDocId": sid, "created": True}

    def _recordConfig(self, args: dict[str, Any]) -> dict[str, Any]:
        exp = self._validate_identity(args)
        assert exp is not None
        if (
            exp["configHash"] != args["configHash"]
            or exp["scenarioId"] != args["scenarioId"]
            or exp["seed"] != args["seed"]
        ):
            raise ConvexValidationError("config identity mismatch")
        existing = self._find("experiment_configs", experimentId=exp["_id"])
        if existing:
            if existing["configHash"] != args["configHash"]:
                raise ConvexValidationError("cannot overwrite config with different hash")
            return {"configId": existing["_id"], "created": False}
        cid = self._insert("experiment_configs", {**args, "experimentId": exp["_id"]})
        return {"configId": cid, "created": True}

    def _updateStatus(self, args: dict[str, Any]) -> dict[str, Any]:
        exp = self._validate_identity(args)
        assert exp is not None
        if args["status"] not in self.VALID_STATUS:
            raise ConvexValidationError("invalid status")
        allowed = {
            "registered": {"running", "failed", "interrupted"},
            "running": {"completed", "failed", "interrupted"},
            "completed": set(),
            "failed": set(),
            "interrupted": set(),
        }
        if exp["status"] == args["status"]:
            latest = next(
                (
                    row
                    for row in reversed(self.tables["execution_status"])
                    if row["experimentId"] == exp["_id"]
                ),
                None,
            )
            if latest is None or latest["status"] != args["status"]:
                raise ConvexValidationError("status history is inconsistent")
            return {"statusId": latest["_id"], "transitioned": False}
        if args["status"] not in allowed[exp["status"]]:
            raise ConvexValidationError(f"invalid transition {exp['status']} -> {args['status']}")
        if args["status"] == "completed" and not self._find(
            "simulation_metrics", experimentId=exp["_id"]
        ):
            raise ConvexValidationError("cannot complete before metrics are published")
        transitioned = exp["status"] != args["status"]
        if transitioned:
            exp["status"] = args["status"]
        sid = self._insert("execution_status", {**args, "experimentId": exp["_id"]})
        return {"statusId": sid, "transitioned": transitioned}

    def _publishMetrics(self, args: dict[str, Any]) -> dict[str, Any]:
        exp = self._validate_identity(args)
        assert exp is not None
        for key, val in args["metrics"].items():
            if not isinstance(val, (int, float)):
                raise ConvexValidationError(f"metric {key} must be numeric")
        existing = self._find("simulation_metrics", experimentId=exp["_id"])
        if exp["status"] == "completed":
            if existing and existing["metricsHash"] == args["metricsHash"]:
                return {"metricsId": existing["_id"], "created": False}
            raise ConvexValidationError("cannot publish new metrics for completed experiment")
        if exp["status"] != "running":
            raise ConvexValidationError(
                f"cannot publish metrics for experiment in {exp['status']} state"
            )
        if existing:
            if existing["metricsHash"] != args["metricsHash"]:
                raise ConvexValidationError("conflicting metrics")
            return {"metricsId": existing["_id"], "created": False}
        mid = self._insert(
            "simulation_metrics",
            {
                **args,
                "experimentId": exp["_id"],
                "scenarioId": exp["scenarioId"],
                "seed": exp["seed"],
                "configHash": exp["configHash"],
                "warningCount": len(args["warnings"]),
            },
        )
        return {"metricsId": mid, "created": True}

    def _recordFailure(self, args: dict[str, Any]) -> dict[str, Any]:
        exp = self._validate_identity(args)
        existing = self._find(
            "execution_errors",
            experimentId=exp["_id"],
            stage=args["error"]["stage"],
            message=args["error"]["message"],
        )
        if existing:
            return {"errorId": existing["_id"], "created": False}
        terminal_status = args.get("status", "failed")
        if terminal_status not in ("failed", "interrupted"):
            raise ValueError(f"invalid status {terminal_status}")
        if exp["status"] in ("completed", "failed", "interrupted"):
            return {"errorId": existing["_id"] if existing else None, "created": False}
        eid = self._insert(
            "execution_errors", {**args, "experimentId": exp["_id"], **args["error"]}
        )
        exp["status"] = terminal_status
        self._insert(
            "execution_status",
            {
                "experimentId": exp["_id"],
                "stableId": exp["stableId"],
                "status": terminal_status,
                "stage": args["error"]["stage"],
                "timestamp": args["timestamp"],
            },
        )
        return {"errorId": eid, "created": True}

    def _registerArtifact(self, args: dict[str, Any]) -> dict[str, Any]:
        exp = self._validate_identity(args)
        existing = self._find(
            "experiment_artifacts",
            experimentId=exp["_id"],
            kind=args["kind"],
            relativePath=args["relativePath"],
        )
        if existing:
            return {"artifactId": existing["_id"], "created": False}
        aid = self._insert("experiment_artifacts", {**args, "experimentId": exp["_id"]})
        return {"artifactId": aid, "created": True}

    def _getExperiment(self, args: dict[str, Any]) -> dict[str, Any] | None:
        exp = self._find("experiments", stableId=args["stableId"])
        if not exp:
            return None
        return {
            "experiment": exp,
            "config": self._find("experiment_configs", experimentId=exp["_id"]),
            "statusHistory": [
                r for r in self.tables["execution_status"] if r["experimentId"] == exp["_id"]
            ],
            "metrics": self._find("simulation_metrics", experimentId=exp["_id"]),
            "artifacts": [
                r for r in self.tables["experiment_artifacts"] if r["experimentId"] == exp["_id"]
            ],
            "errors": [
                r for r in self.tables["execution_errors"] if r["experimentId"] == exp["_id"]
            ],
        }

    def _getMetrics(self, args: dict[str, Any]) -> dict[str, Any] | None:
        exp = self._find("experiments", stableId=args["stableId"])
        return self._find("simulation_metrics", experimentId=exp["_id"]) if exp else None

    def _listExperiments(self, args: dict[str, Any]) -> list[dict[str, Any]]:
        rows = self.tables["experiments"]
        if "scenarioId" in args:
            rows = [r for r in rows if r["scenarioId"] == args["scenarioId"]]
        if "status" in args:
            rows = [r for r in rows if r["status"] == args["status"]]
        return rows[: args.get("limit", 25)]

    def _listScenarioMetadata(self, args: dict[str, Any]) -> list[dict[str, Any]]:
        return self.tables["scenario_metadata"][: args.get("limit", 50)]


@pytest.fixture
def recorder() -> ExperimentRecorder:
    backend = FakeConvexBackend()

    class FakeClient:
        configured = True
        config = ConvexConfig(url="http://fake", enabled=True)

        def call(self, path: str, args: dict[str, Any], kind: str = "mutation") -> Any:
            return backend.call(path, args, kind)

        def is_available(self) -> bool:
            return True

    return ExperimentRecorder(FakeClient())


def test_schema_validation_rejects_empty_identity(recorder: ExperimentRecorder) -> None:
    sample_report()
    with pytest.raises(ConvexValidationError):
        recorder.client.call(
            "experiments:registerExperiment",
            {
                "stableId": "",
                "runId": "r",
                "scenarioId": "s",
                "configHash": "h",
                "seed": 1,
                "mode": "closed_loop",
                "nativeMode": "auto",
                "timestamp": 1,
            },
        )


def test_registration_and_duplicate_handling(recorder: ExperimentRecorder) -> None:
    rep = sample_report()
    first = recorder.register(rep, timestamp_ms=1000)
    second = recorder.register(rep, timestamp_ms=2000)
    assert first["created"] is True
    assert second["created"] is False
    assert second["attempts"] == 2
    assert second["experimentId"] == first["experimentId"]
    assert len(recorder.client.call("experiments:listExperiments", {}, "query")) == 1


def test_stable_id_is_deterministic() -> None:
    rep = sample_report()
    assert stable_experiment_id(rep) == stable_experiment_id(rep)
    assert stable_experiment_id(rep, "python") != stable_experiment_id(rep, "native")


def test_config_metric_persistence_and_retrieval(
    recorder: ExperimentRecorder, tmp_path: Path
) -> None:
    rep = sample_report()
    d1_dir = sample_artifact_dir(tmp_path)
    result = recorder.record_experiment(
        rep,
        d1_dir,
        {"scenario_id": rep.scenario_id, "seed": rep.seed, "config_hash": rep.config_hash},
        timestamp_ms=1000,
    )
    assert result["persisted"] is True
    assert result["artifactCount"] == 4
    got = recorder.get_experiment(result["stableId"])
    assert got["experiment"]["status"] == "completed"
    assert got["config"]["configHash"] == rep.config_hash
    assert got["metrics"]["metrics"] == pytest.approx(rep.metrics, rel=1e-9)
    assert got["metrics"]["metricsHash"]
    assert [s["status"] for s in got["statusHistory"]] == ["registered", "running", "completed"]
    assert recorder.get_metrics(result["stableId"])["metrics"] == pytest.approx(
        rep.metrics, rel=1e-9
    )
    assert (
        recorder.list_experiments(scenario_id=rep.scenario_id)[0]["stableId"] == result["stableId"]
    )
    assert recorder.list_scenarios()[0]["scenarioId"] == rep.scenario_id


def test_status_transitions(recorder: ExperimentRecorder) -> None:
    rep = sample_report()
    sid = stable_experiment_id(rep)
    recorder.register(rep, timestamp_ms=1000)
    assert (
        recorder.update_status(sid, "running", "start", timestamp_ms=1100)["transitioned"] is True
    )
    assert (
        recorder.update_status(sid, "running", "heartbeat", timestamp_ms=1200)["transitioned"]
        is False
    )
    with pytest.raises(ConvexValidationError):
        recorder.update_status(sid, "registered", "backwards", timestamp_ms=1300)


def test_failure_recording_and_metric_guard(recorder: ExperimentRecorder) -> None:
    rep = sample_report()
    sid = stable_experiment_id(rep)
    recorder.register(rep, timestamp_ms=1000)
    err = RuntimeError("simulation crashed")
    first = recorder.record_failure(sid, "simulation", err, timestamp_ms=1100)
    second = recorder.record_failure(sid, "simulation", err, timestamp_ms=1200)
    assert first["created"] is True
    assert second["created"] is False
    got = recorder.get_experiment(sid)
    assert got["experiment"]["status"] == "failed"
    assert got["errors"][0]["exceptionType"] == "RuntimeError"
    with pytest.raises(ConvexValidationError):
        recorder.publish_metrics(rep, timestamp_ms=1300)


def test_backend_unavailable_never_blocks(tmp_path: Path) -> None:
    rep = sample_report()
    cfg = ConvexConfig(url="http://127.0.0.1:1", timeout_s=0.2, enabled=True)
    rec = ExperimentRecorder(ConvexClient(cfg))
    assert rec.client.is_available() is False
    assert rec.record_experiment(rep, tmp_path, {}, timestamp_ms=1000)["persisted"] is False
    assert (
        rec.record_experiment_failure(stable_experiment_id(rep), "simulation", RuntimeError("x"))[
            "persisted"
        ]
        is False
    )
    with pytest.raises(ConvexUnavailableError):
        rec.get_experiment(stable_experiment_id(rep))


def test_disabled_backend_skips_cleanly(tmp_path: Path) -> None:
    rep = sample_report()
    rec = ExperimentRecorder(ConvexClient(ConvexConfig(url=None, enabled=False)))
    assert rec.client.is_available() is False
    assert rec.record_experiment(rep, tmp_path, {}, timestamp_ms=1000) == {
        "persisted": False,
        "reason": "not_configured",
    }


def test_simulation_regression_without_convex(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.delenv("MOSAIC_CONVEX_URL", raising=False)
    monkeypatch.delenv("CONVEX_URL", raising=False)
    cfg = load_scenario(ROOT / "configs" / "scenarios" / "D1_bus_occluded_pedestrian.yaml")
    rep = VerticalSliceRunner(cfg, tmp_path).run()
    assert rep.metrics["collision_episodes"] == 0.0
    assert (tmp_path / "report.json").is_file()


def test_live_convex_persistence_if_available(tmp_path: Path) -> None:
    if os.environ.get("MOSAIC_CONVEX_LIVE_TEST", "").strip() != "1":
        pytest.skip(
            "set MOSAIC_CONVEX_LIVE_TEST=1 to write synthetic fixtures to a live Convex deployment"
        )
    rec = ExperimentRecorder()
    if not rec.client.is_available():
        pytest.skip("no live Convex backend available (expected without CONVEX_URL)")
    rep = sample_report()
    res = rec.record_experiment(
        rep,
        sample_artifact_dir(tmp_path),
        {"scenario_id": rep.scenario_id, "seed": rep.seed, "config_hash": rep.config_hash},
        timestamp_ms=1000,
    )
    assert res["persisted"] is True
    got = rec.get_experiment(res["stableId"])
    assert got["experiment"]["status"] == "completed"
    assert got["metrics"]["metrics"] == pytest.approx(rep.metrics, rel=1e-9)
    assert len(got["artifacts"]) == 4


def test_interrupted_status_and_terminal_preservation(
    recorder: ExperimentRecorder, tmp_path: Path
) -> None:
    rep = sample_report()
    sid = stable_experiment_id(rep)
    recorder.register(rep, timestamp_ms=1000)
    recorder.update_status(sid, "running", "simulation", timestamp_ms=1100)
    failure = recorder.record_experiment_failure(
        sid, "interrupted", RuntimeError("signal 15"), timestamp_ms=1200, status="interrupted"
    )
    assert failure["persisted"] is True
    got = recorder.get_experiment(sid)
    assert got["experiment"]["status"] == "interrupted"
    assert got["statusHistory"][-1]["status"] == "interrupted"
    late = recorder.record_experiment_failure(
        sid, "simulation", RuntimeError("late error"), timestamp_ms=1300
    )
    assert late["persisted"] is False
    assert late["reason"] == "already_terminal"
    assert late["existingStatus"] == "interrupted"
    result = recorder.record_experiment(
        rep,
        sample_artifact_dir(tmp_path),
        {"scenario_id": rep.scenario_id, "seed": rep.seed, "config_hash": rep.config_hash},
        timestamp_ms=1400,
    )
    assert result["alreadyTerminal"] is True
    assert result["existingStatus"] == "interrupted"
    assert result["persisted"] is False
    assert recorder.get_experiment(sid)["experiment"]["status"] == "interrupted"


def test_publishing_metrics_does_not_complete_a_running_experiment(
    recorder: ExperimentRecorder, tmp_path: Path
) -> None:
    report = sample_report()
    stable_id = stable_experiment_id(report)
    recorder.register(report, timestamp_ms=1000)
    recorder.update_status(stable_id, "running", "simulation", timestamp_ms=1100)
    metrics = recorder.publish_metrics(report, timestamp_ms=1200)
    assert metrics["created"] is True
    assert recorder.get_experiment(stable_id)["experiment"]["status"] == "running"

    completed = recorder.update_status(
        stable_id, "completed", "metrics_published", timestamp_ms=1300
    )
    duplicate = recorder.update_status(
        stable_id, "completed", "duplicate_completion", timestamp_ms=1400
    )
    assert completed["transitioned"] is True
    assert duplicate["transitioned"] is False
    got = recorder.get_experiment(stable_id)
    assert got["experiment"]["status"] == "completed"
    assert [row["status"] for row in got["statusHistory"]].count("completed") == 1
    repeated = recorder.publish_metrics(report, timestamp_ms=1500)
    assert repeated["created"] is False


@pytest.mark.parametrize("terminal", ["failed", "interrupted"])
def test_late_metrics_cannot_overwrite_terminal_experiment(
    recorder: ExperimentRecorder, terminal: str
) -> None:
    report = sample_report()
    stable_id = stable_experiment_id(report)
    recorder.register(report, timestamp_ms=1000)
    recorder.update_status(stable_id, "running", "simulation", timestamp_ms=1100)
    recorder.record_experiment_failure(
        stable_id,
        "simulation",
        RuntimeError("terminal test"),
        timestamp_ms=1200,
        status=terminal,
    )
    with pytest.raises(ConvexValidationError, match="cannot publish metrics"):
        recorder.publish_metrics(report, timestamp_ms=1300)
    assert recorder.get_experiment(stable_id)["experiment"]["status"] == terminal


def test_invalid_status_transitions_and_failed_retry_are_rejected_safely(
    recorder: ExperimentRecorder,
) -> None:
    report = sample_report()
    stable_id = stable_experiment_id(report)
    recorder.register(report, timestamp_ms=1000)
    with pytest.raises(ConvexValidationError, match="invalid transition"):
        recorder.update_status(stable_id, "completed", "too_early", timestamp_ms=1050)
    recorder.update_status(stable_id, "running", "simulation", timestamp_ms=1100)
    recorder.record_experiment_failure(
        stable_id,
        "simulation",
        RuntimeError("failed"),
        timestamp_ms=1200,
        status="failed",
    )
    with pytest.raises(ConvexValidationError, match="cannot publish metrics"):
        recorder.publish_metrics(report, timestamp_ms=1300)
    retry = recorder.register(report, timestamp_ms=1400)
    assert retry["created"] is False
    assert recorder.get_experiment(stable_id)["experiment"]["status"] == "failed"
