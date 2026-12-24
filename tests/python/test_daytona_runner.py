from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest
from mosaic_common.errors import ConfigError
from mosaic_eval import daytona_runner as dr
from mosaic_eval import run_experiment as cli

ROOT = Path(__file__).resolve().parents[2]
D1_CONFIG = ROOT / "configs" / "scenarios" / "D1_bus_occluded_pedestrian.yaml"
D1_REPORT = (
    ROOT / "outputs" / "baselines" / "day22_false_braking_v2"
    / "D1_bus_occluded_pedestrian" / "report.json"
)


@dataclass
class FakeSandbox:
    id: str
    state: str = "started"
    files: dict[str, bytes] = field(default_factory=dict)


@dataclass
class FakeProcessResult:
    exit_code: int
    reason: str
    stdout: str
    stderr: str


class FakeTransport:
    def __init__(
        self,
        config: dr.DaytonaRunConfig,
        *,
        exit_code: int = 0,
        report_bytes: bytes | None = None,
    ) -> None:
        self.config = config
        self.exit_code = exit_code
        self.report_bytes = report_bytes
        self.sandbox: FakeSandbox | None = None
        self.deleted: str | None = None
        self.uploads: list[str] = []
        self.exec_calls: list[dict[str, Any]] = []
        self.created_env: dict[str, str] = {}
        self.created_labels: dict[str, str] = {}
        self.idempotency_key: str = ""

    def __enter__(self) -> FakeTransport:
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        return None

    def create(
        self,
        config: dr.DaytonaRunConfig,
        env: dict[str, str],
        labels: dict[str, str],
        idempotency_key: str,
    ) -> FakeSandbox:
        self.created_env = dict(env)
        self.created_labels = dict(labels)
        self.idempotency_key = idempotency_key
        self.sandbox = FakeSandbox(id="fake-sandbox-1")
        return self.sandbox

    def sandbox_id(self, sandbox: Any) -> str:
        return sandbox.id

    def sandbox_state(self, sandbox: Any) -> str:
        return sandbox.state

    def mkdir(self, sandbox: Any, remote_path: str) -> None:
        sandbox.state = "running"

    def upload_file(self, sandbox: Any, local_path: Path, remote_path: str) -> None:
        self.uploads.append(remote_path)

    def list_files(self, sandbox: Any, remote_dir: str) -> set[str]:
        return set(sandbox.files) if self.report_bytes is None else {"report.json"}

    def exec(
        self,
        sandbox: Any,
        argv: list[str],
        cwd: str,
        env: dict[str, str],
        timeout: float,
        execution_timeout: float,
    ) -> FakeProcessResult:
        self.exec_calls.append(
            {
                "argv": argv,
                "cwd": cwd,
                "env": dict(env),
                "timeout": timeout,
                "execution_timeout": execution_timeout,
            }
        )
        is_dependency_install = argv[:4] == ["python", "-m", "pip", "install"]
        exit_code = 0 if is_dependency_install else self.exit_code
        if self.report_bytes is not None and exit_code == 0:
            sandbox.files["report.json"] = self.report_bytes
        stderr = "remote failure" if exit_code else ""
        return FakeProcessResult(exit_code, "exited", "", stderr)

    def download_file(self, sandbox: Any, remote_path: str, local_path: Path) -> None:
        name = remote_path.rsplit("/", 1)[-1]
        local_path.write_bytes(sandbox.files[name])

    def delete(self, sandbox: Any, timeout: float) -> None:
        self.deleted = sandbox.id


def _cfg() -> dr.DaytonaRunConfig:
    return dr.DaytonaRunConfig(
        api_key="secret-test-key",
        region="us-east-1",
        cpu=1.0,
        memory_mib=2048,
        disk_mib=10240,
    )


def test_config_validation_requires_credentials(monkeypatch: pytest.MonkeyPatch) -> None:
    for name in (
        "DAYTONA_API_KEY", "DAYTONA_JWT_TOKEN", "DAYTONA_PROJECT_ID",
        "DAYTONA_REGION", "MOSAIC_DAYTONA_REGION", "MOSAIC_DAYTONA_IMAGE",
        "MOSAIC_DAYTONA_CPU", "MOSAIC_DAYTONA_MEMORY_MIB", "MOSAIC_DAYTONA_DISK_MIB",
        "MOSAIC_DAYTONA_SPOT", "MOSAIC_DAYTONA_WAIT_S",
        "MOSAIC_DAYTONA_CREATE_TIMEOUT_S", "MOSAIC_DAYTONA_EXECUTION_TIMEOUT_S",
        "MOSAIC_DAYTONA_DELETE_TIMEOUT_S", "MOSAIC_DAYTONA_REQUEST_TIMEOUT_S",
    ):
        monkeypatch.delenv(name, raising=False)
    with pytest.raises(dr.DaytonaCredentialsError):
        dr.DaytonaRunConfig.from_env().validate()
    with pytest.raises(dr.DaytonaCredentialsError, match="only one"):
        dr.DaytonaRunConfig(api_key="a", jwt_token="b").validate()
    with pytest.raises(dr.DaytonaCredentialsError, match="DAYTONA_PROJECT_ID"):
        dr.DaytonaRunConfig(jwt_token="jwt").validate()
    with pytest.raises(ConfigError, match="must be > 0"):
        dr.DaytonaRunConfig(api_key="a", cpu=0).validate()
    dr.DaytonaRunConfig(api_key="a").validate()
    assert "secret" not in repr(dr.DaytonaRunConfig(api_key="secret"))


def test_collect_upload_files_excludes_secrets_and_outputs(tmp_path: Path) -> None:
    (tmp_path / "python").mkdir()
    (tmp_path / "configs").mkdir()
    (tmp_path / "outputs").mkdir()
    (tmp_path / "node_modules").mkdir()
    (tmp_path / "python" / "mod.py").write_text("x = 1\n", encoding="utf-8")
    (tmp_path / "configs" / "s.yaml").write_text("seed: 1\n", encoding="utf-8")
    (tmp_path / "pyproject.toml").write_text("[project]\n", encoding="utf-8")
    (tmp_path / ".env.local").write_text("CONVEX_URL=x\n", encoding="utf-8")
    (tmp_path / "outputs" / "secret.json").write_text("{}", encoding="utf-8")
    (tmp_path / "node_modules" / "x.js").write_text("1", encoding="utf-8")
    rels = {rel for _, rel in dr.collect_upload_files(tmp_path)}
    assert rels == {"python/mod.py", "configs/s.yaml", "pyproject.toml"}


def test_fake_transport_full_flow_emits_events_and_hides_credentials(
    capsys: pytest.CaptureFixture[str], tmp_path: Path
) -> None:
    transports: list[FakeTransport] = []

    def factory(cfg: dr.DaytonaRunConfig) -> FakeTransport:
        transport = FakeTransport(cfg, report_bytes=D1_REPORT.read_bytes())
        transports.append(transport)
        return transport

    result = dr.run_remote_experiment(
        D1_CONFIG,
        tmp_path,
        ["--native-mode", "python", "--no-convex"],
        run_config=_cfg(),
        transport_factory=factory,
        project_root=ROOT,
    )
    transport = transports[0]
    assert result.sandbox_id == "fake-sandbox-1"
    assert result.exit_code == 0
    assert "report.json" in result.artifact_names
    assert (tmp_path / "report.json").is_file()
    metadata = json.loads((tmp_path / "execution_metadata.json").read_text(encoding="utf-8"))
    assert metadata["provider"] == "daytona"
    assert metadata["daytona_sdk_version"] == "2.19.0"
    assert metadata["sandbox_id"] == "fake-sandbox-1"
    assert len(metadata["source_snapshot_sha256"]) == 64
    assert len(metadata["artifact_sha256"]["report.json"]) == 64
    assert transport.deleted == "fake-sandbox-1"
    assert transport.exec_calls[0]["argv"] == [
        "python", "-m", "pip", "install", "--disable-pip-version-check", "."
    ]
    assert "--no-convex" in transport.exec_calls[-1]["argv"]
    assert transport.exec_calls[-1]["cwd"] == dr.REMOTE_ROOT
    assert "secret-test-key" not in json.dumps(transport.created_env)
    events = [json.loads(line) for line in capsys.readouterr().err.splitlines() if line.strip()]
    names = [e["event"] for e in events]
    assert "daytona_sandbox_created" in names
    assert "daytona_command_started" in names
    assert "daytona_command_completed" in names
    assert "daytona_artifacts_downloaded" in names
    assert "daytona_sandbox_deleted" in names
    assert "secret-test-key" not in json.dumps(events)


def test_fake_transport_nonzero_exit_still_deletes_sandbox(tmp_path: Path) -> None:
    transports: list[FakeTransport] = []

    def factory(cfg: dr.DaytonaRunConfig) -> FakeTransport:
        transport = FakeTransport(cfg, exit_code=1)
        transports.append(transport)
        return transport

    with pytest.raises(dr.DaytonaExecutionError, match="with code 1"):
        dr.run_remote_experiment(
            D1_CONFIG,
            tmp_path,
            ["--no-convex"],
            run_config=_cfg(),
            transport_factory=factory,
            project_root=ROOT,
        )
    assert transports[0].deleted == "fake-sandbox-1"


def test_fake_transport_missing_report_still_deletes_sandbox(tmp_path: Path) -> None:
    transports: list[FakeTransport] = []

    def factory(cfg: dr.DaytonaRunConfig) -> FakeTransport:
        transport = FakeTransport(cfg)
        transports.append(transport)
        return transport

    with pytest.raises(dr.DaytonaExecutionError, match="no report.json"):
        dr.run_remote_experiment(
            D1_CONFIG,
            tmp_path,
            ["--no-convex"],
            run_config=_cfg(),
            transport_factory=factory,
            project_root=ROOT,
        )
    assert transports[0].deleted == "fake-sandbox-1"


def test_cli_daytona_runner_records_provider_metadata(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str], tmp_path: Path
) -> None:
    def fake_remote(
        config_path: Path,
        out_dir: Path,
        experiment_args: list[str],
        run_config: dr.DaytonaRunConfig | None = None,
        transport_factory: Any = None,
        project_root: Path | None = None,
        sandbox_id_prefix: str = "mosaic-exp",
    ) -> dr.DaytonaExecutionResult:
        assert "--no-convex" in experiment_args
        (out_dir / "report.json").write_bytes(D1_REPORT.read_bytes())
        return dr.DaytonaExecutionResult(
            sandbox_id="fake-sandbox-1",
            exit_code=0,
            reason="exited",
            stdout="",
            stderr="",
            duration_s=0.01,
            artifact_names=("report.json",),
        )

    monkeypatch.setattr(cli, "run_remote_experiment", fake_remote)
    code = cli.main(
        ["--config", str(D1_CONFIG), "--out", str(tmp_path), "--runner", "daytona", "--no-convex"]
    )
    assert code == 0
    events = [json.loads(line) for line in capsys.readouterr().err.splitlines() if line.strip()]
    completed = [e for e in events if e["event"] == "simulation_completed"]
    assert len(completed) == 1
    assert completed[0]["execution_provider"] == "daytona"
    assert completed[0]["sandbox_id"] == "fake-sandbox-1"
