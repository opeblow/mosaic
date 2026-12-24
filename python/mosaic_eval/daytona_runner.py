"""Optional Daytona v2 remote execution adapter for headless MOSAIC experiments."""

from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol

from mosaic_common.convex_client import ARTIFACT_KINDS, ConvexConfig
from mosaic_common.errors import ConfigError, MosaicError
from mosaic_common.observability import emit_event

REMOTE_ROOT = "/mosaic"
REMOTE_OUT_REL = "artifacts/daytona_run"
REMOTE_ARTIFACT_NAMES = (
    "report.json",
    "metadata.json",
    "report.md",
    "run_log.jsonl",
    "runtime_log.jsonl",
    "tracks.jsonl",
    "predictions.jsonl",
    "decisions.jsonl",
    "safety.jsonl",
)
UPLOAD_ROOTS = ("python", "configs", "schemas")
UPLOAD_SUFFIXES = (".py", ".yaml", ".yml", ".json", ".toml")
MAX_UPLOAD_BYTES = 5 * 1024 * 1024
MAX_LOG_CHARS = 2000
DAYTONA_SDK_VERSION = "2.19.0"


class DaytonaCredentialsError(ConfigError):
    """Daytona credentials are absent or incomplete."""


class DaytonaDependencyError(MosaicError):
    """The official Daytona v2 Python SDK is not installed."""


class DaytonaExecutionError(MosaicError):
    """A remote Daytona experiment failed or produced no report."""


def _env_float(name: str, default: float, *, minimum: float = 0.0) -> float:
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return default
    try:
        value = float(raw)
    except ValueError as exc:
        raise ConfigError(f"{name} must be a number") from exc
    if value < minimum:
        raise ConfigError(f"{name} must be >= {minimum}")
    return value


def _env_int(name: str, default: int, *, minimum: int = 1) -> int:
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return default
    try:
        value = int(raw)
    except ValueError as exc:
        raise ConfigError(f"{name} must be an integer") from exc
    if value < minimum:
        raise ConfigError(f"{name} must be >= {minimum}")
    return value


def _env_bool(name: str) -> bool | None:
    raw = os.environ.get(name)
    if raw is None or not raw.strip():
        return None
    value = raw.strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off"):
        return False
    raise ConfigError(f"{name} must be a boolean")


@dataclass(frozen=True)
class DaytonaRunConfig:
    api_key: str | None = field(default=None, repr=False)
    jwt_token: str | None = field(default=None, repr=False)
    project_id: str | None = None
    region: str | None = None
    image: str | None = None
    cpu: float = 1.0
    memory_mib: int = 2048
    disk_mib: int = 10240
    spot: bool | None = None
    wait_seconds: int = 60
    create_timeout_seconds: int = 120
    execution_timeout_s: float = 600.0
    delete_timeout_s: float = 60.0
    request_timeout_s: float = 60.0

    @classmethod
    def from_env(cls) -> DaytonaRunConfig:
        return cls(
            api_key=os.environ.get("DAYTONA_API_KEY", "").strip() or None,
            jwt_token=os.environ.get("DAYTONA_JWT_TOKEN", "").strip() or None,
            project_id=os.environ.get("DAYTONA_PROJECT_ID", "").strip() or None,
            region=(
                os.environ.get("MOSAIC_DAYTONA_REGION")
                or os.environ.get("DAYTONA_REGION")
                or ""
            ).strip()
            or None,
            image=os.environ.get("MOSAIC_DAYTONA_IMAGE", "").strip() or None,
            cpu=_env_float("MOSAIC_DAYTONA_CPU", 1.0, minimum=0.125),
            memory_mib=_env_int("MOSAIC_DAYTONA_MEMORY_MIB", 2048),
            disk_mib=_env_int("MOSAIC_DAYTONA_DISK_MIB", 10240),
            spot=_env_bool("MOSAIC_DAYTONA_SPOT"),
            wait_seconds=_env_int("MOSAIC_DAYTONA_WAIT_S", 60),
            create_timeout_seconds=_env_int("MOSAIC_DAYTONA_CREATE_TIMEOUT_S", 120),
            execution_timeout_s=_env_float(
                "MOSAIC_DAYTONA_EXECUTION_TIMEOUT_S", 600.0, minimum=1.0
            ),
            delete_timeout_s=_env_float("MOSAIC_DAYTONA_DELETE_TIMEOUT_S", 60.0, minimum=1.0),
            request_timeout_s=_env_float("MOSAIC_DAYTONA_REQUEST_TIMEOUT_S", 60.0, minimum=1.0),
        )

    def validate(self) -> None:
        if not self.api_key and not self.jwt_token:
            raise DaytonaCredentialsError(
                "Daytona remote execution requires DAYTONA_API_KEY or "
                "DAYTONA_JWT_TOKEN with DAYTONA_PROJECT_ID"
            )
        if self.api_key and self.jwt_token:
            raise DaytonaCredentialsError(
                "Set only one of DAYTONA_API_KEY or DAYTONA_JWT_TOKEN"
            )
        if self.jwt_token and not self.project_id:
            raise DaytonaCredentialsError("DAYTONA_JWT_TOKEN requires DAYTONA_PROJECT_ID")
        if self.cpu <= 0:
            raise ConfigError("MOSAIC_DAYTONA_CPU must be > 0")
        if self.memory_mib < 1 or self.disk_mib < 1:
            raise ConfigError("MOSAIC_DAYTONA_MEMORY_MIB and MOSAIC_DAYTONA_DISK_MIB must be >= 1")


@dataclass(frozen=True)
class DaytonaExecutionResult:
    sandbox_id: str
    exit_code: int
    reason: str
    stdout: str
    stderr: str
    duration_s: float
    artifact_names: tuple[str, ...]
    provider: str = "daytona"


class DaytonaTransport(Protocol):
    def __enter__(self) -> DaytonaTransport: ...

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None: ...

    def create(
        self,
        config: DaytonaRunConfig,
        env: dict[str, str],
        labels: dict[str, str],
        idempotency_key: str,
    ) -> Any: ...

    def sandbox_id(self, sandbox: Any) -> str: ...

    def sandbox_state(self, sandbox: Any) -> str: ...

    def mkdir(self, sandbox: Any, remote_path: str) -> None: ...

    def upload_file(self, sandbox: Any, local_path: Path, remote_path: str) -> None: ...

    def list_files(self, sandbox: Any, remote_dir: str) -> set[str]: ...

    def exec(
        self,
        sandbox: Any,
        argv: list[str],
        cwd: str,
        env: dict[str, str],
        timeout: float,
        execution_timeout: float,
    ) -> Any: ...

    def download_file(self, sandbox: Any, remote_path: str, local_path: Path) -> None: ...

    def delete(self, sandbox: Any, timeout: float) -> None: ...


class SdkDaytonaTransport:
    """Thin adapter around the official `daytona` v2 Python SDK."""

    def __init__(self, config: DaytonaRunConfig) -> None:
        self.config = config
        self._client: Any = None

    def __enter__(self) -> SdkDaytonaTransport:
        if importlib.util.find_spec("daytona") is None:
            raise DaytonaDependencyError(
                "Daytona SDK not installed; install the optional extra with "
                "pip install '.[daytona]' (requires daytona>=2,<3)"
            )
        from daytona import Daytona, DaytonaConfig

        sdk_config = DaytonaConfig(
            api_key=self.config.api_key,
            jwt_token=self.config.jwt_token,
            project_id=self.config.project_id,
            request_timeout=self.config.request_timeout_s,
        )
        self._client = Daytona(sdk_config)
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        if self._client is not None:
            self._client.close()
            self._client = None

    def create(
        self,
        config: DaytonaRunConfig,
        env: dict[str, str],
        labels: dict[str, str],
        idempotency_key: str,
    ) -> Any:
        from daytona.v2 import Resources

        resources = Resources(
            cpu=config.cpu,
            cpu_max=config.cpu,
            memory_mib=config.memory_mib,
            memory_max_mib=config.memory_mib,
            disk_mib=config.disk_mib,
            disk_max_mib=config.disk_mib,
        )
        kwargs: dict[str, Any] = {
            "env": env,
            "labels": labels,
            "resources": resources,
            "idempotency_key": idempotency_key,
            "wait_seconds": config.wait_seconds,
            "create_timeout_seconds": config.create_timeout_seconds,
        }
        if config.region:
            kwargs["region"] = config.region
        if config.image:
            kwargs["image"] = config.image
        if config.spot is not None:
            kwargs["spot"] = config.spot
        return self._client.v2.create(**kwargs)

    def sandbox_id(self, sandbox: Any) -> str:
        return str(sandbox.id)

    def sandbox_state(self, sandbox: Any) -> str:
        return str(sandbox.state)

    def mkdir(self, sandbox: Any, remote_path: str) -> None:
        sandbox.fs.mkdir(remote_path, mode="0755")

    def upload_file(self, sandbox: Any, local_path: Path, remote_path: str) -> None:
        sandbox.fs.upload_file(str(local_path), remote_path, atomic=True)

    def list_files(self, sandbox: Any, remote_dir: str) -> set[str]:
        entries = sandbox.fs.list(remote_dir)
        return {
            item.name
            for item in getattr(entries, "items", ())
            if not getattr(item, "is_dir", False)
        }

    def exec(
        self,
        sandbox: Any,
        argv: list[str],
        cwd: str,
        env: dict[str, str],
        timeout: float,
        execution_timeout: float,
    ) -> Any:
        return sandbox.process.run(
            argv=argv,
            cwd=cwd,
            env=env,
            timeout=timeout,
            execution_timeout=execution_timeout,
        )

    def download_file(self, sandbox: Any, remote_path: str, local_path: Path) -> None:
        sandbox.fs.download_file(remote_path, str(local_path))

    def delete(self, sandbox: Any, timeout: float) -> None:
        self._client.v2.delete(sandbox, timeout=timeout)


def collect_upload_files(project_root: Path) -> list[tuple[Path, str]]:
    files: list[tuple[Path, str]] = []
    for root_name in UPLOAD_ROOTS:
        root = project_root / root_name
        if not root.is_dir():
            continue
        for path in sorted(root.rglob("*")):
            if not path.is_file() or path.suffix not in UPLOAD_SUFFIXES:
                continue
            if path.stat().st_size > MAX_UPLOAD_BYTES:
                raise ConfigError(f"refusing oversized upload file: {path}")
            rel = path.relative_to(project_root).as_posix()
            files.append((path, rel))
    pyproject = project_root / "pyproject.toml"
    if pyproject.is_file():
        files.append((pyproject, "pyproject.toml"))
    return files


def _remote_path(rel: str) -> str:
    return f"{REMOTE_ROOT}/{rel.lstrip('/')}"


def _artifact_names() -> tuple[str, ...]:
    return tuple(dict.fromkeys((*ARTIFACT_KINDS, *REMOTE_ARTIFACT_NAMES)))


def _tail(value: Any, limit: int = MAX_LOG_CHARS) -> str:
    text = "" if value is None else str(value)
    return text[-limit:]


def run_remote_experiment(
    config_path: Path,
    out_dir: Path,
    experiment_args: list[str],
    run_config: DaytonaRunConfig | None = None,
    transport_factory: Callable[[DaytonaRunConfig], DaytonaTransport] | None = None,
    project_root: Path | None = None,
    sandbox_id_prefix: str = "mosaic-exp",
) -> DaytonaExecutionResult:
    cfg = run_config or DaytonaRunConfig.from_env()
    cfg.validate()
    factory = transport_factory or SdkDaytonaTransport
    root = project_root or Path(__file__).resolve().parents[2]
    local_config = Path(config_path).resolve()
    try:
        config_rel = local_config.relative_to(root).as_posix()
    except ValueError as exc:
        raise ConfigError("scenario config must be inside the MOSAIC project root") from exc
    if local_config.suffix not in (".yaml", ".yml", ".json"):
        raise ConfigError("scenario config must be YAML or JSON")

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    remote_out = _remote_path(REMOTE_OUT_REL)
    files = collect_upload_files(root)
    if not any(rel == config_rel for _, rel in files):
        files.append((local_config, config_rel))
    source_hash = hashlib.sha256()
    for local_path, rel in sorted(files, key=lambda item: item[1]):
        source_hash.update(rel.encode("utf-8"))
        source_hash.update(b"\0")
        source_hash.update(local_path.read_bytes())
        source_hash.update(b"\0")

    convex = ConvexConfig.from_env()
    env: dict[str, str] = {
        "PYTHONPATH": _remote_path("python"),
        "MOSAIC_RUNNER": "daytona",
        "MPLBACKEND": "Agg",
        "PYTHONDONTWRITEBYTECODE": "1",
    }
    if convex.url:
        env["MOSAIC_CONVEX_URL"] = convex.url
    labels = {"mosaic": "remote-experiment", "runner": "daytona"}
    idempotency_key = f"{sandbox_id_prefix}-{int(time.time() * 1000)}-{os.getpid()}"

    started = time.monotonic()
    sandbox: Any = None
    with factory(cfg) as transport:
        try:
            sandbox = transport.create(cfg, env, labels, idempotency_key)
            sandbox_id = transport.sandbox_id(sandbox)
            emit_event(
                "daytona_sandbox_created",
                status="running",
                sandbox_id=sandbox_id,
                sandbox_state=transport.sandbox_state(sandbox),
                region=cfg.region,
                cpu=cfg.cpu,
                memory_mib=cfg.memory_mib,
                disk_mib=cfg.disk_mib,
                uploaded_files=len(files),
            )
            transport.mkdir(sandbox, remote_out)
            for local_path, rel in files:
                transport.upload_file(sandbox, local_path, _remote_path(rel))

            # Install the project from its declared pyproject dependencies inside
            # this disposable sandbox before running the allowlisted experiment.
            install = transport.exec(
                sandbox,
                ["python", "-m", "pip", "install", "--disable-pip-version-check", "."],
                cwd=REMOTE_ROOT,
                env=env,
                timeout=cfg.execution_timeout_s,
                execution_timeout=cfg.execution_timeout_s,
            )
            install_exit = getattr(install, "exit_code", -1)
            if install_exit != 0:
                raise DaytonaExecutionError(
                    "Daytona dependency installation failed "
                    f"(exit_code={install_exit}): "
                    f"stderr={_tail(getattr(install, 'stderr', ''))}"
                )

            argv = [
                "python",
                "-m",
                "mosaic_eval.run_experiment",
                "--config",
                _remote_path(config_rel),
                "--out",
                remote_out,
                *experiment_args,
            ]
            emit_event(
                "daytona_command_started",
                status="running",
                sandbox_id=sandbox_id,
                execution_timeout_s=cfg.execution_timeout_s,
            )
            result = transport.exec(
                sandbox,
                argv,
                cwd=REMOTE_ROOT,
                env=env,
                timeout=cfg.execution_timeout_s,
                execution_timeout=cfg.execution_timeout_s,
            )
            raw_exit = getattr(result, "exit_code", -1)
            exit_code = -1 if raw_exit is None else int(raw_exit)
            raw_reason = getattr(result, "reason", "unknown")
            reason = "unknown" if raw_reason is None else str(raw_reason)
            stdout = _tail(getattr(result, "stdout", ""))
            stderr = _tail(getattr(result, "stderr", ""))
            duration_s = round(time.monotonic() - started, 3)
            emit_event(
                "daytona_command_completed",
                status="completed" if exit_code == 0 else "failed",
                sandbox_id=sandbox_id,
                exit_code=exit_code,
                reason=reason,
                duration_s=duration_s,
            )
            if exit_code != 0:
                raise DaytonaExecutionError(
                    f"Daytona experiment exited with code {exit_code} ({reason}): "
                    f"stderr={stderr or stdout}"
                )

            remote_files = transport.list_files(sandbox, remote_out)
            downloaded: list[str] = []
            for name in _artifact_names():
                if name not in remote_files:
                    continue
                transport.download_file(sandbox, f"{remote_out}/{name}", out_dir / name)
                downloaded.append(name)
            if "report.json" not in downloaded:
                raise DaytonaExecutionError(
                    f"Daytona experiment produced no report.json (files={sorted(remote_files)})"
                )
            artifact_hashes = {
                name: hashlib.sha256((out_dir / name).read_bytes()).hexdigest()
                for name in downloaded
            }
            metadata = {
                "provider": "daytona",
                "daytona_sdk_version": DAYTONA_SDK_VERSION,
                "sandbox_id": sandbox_id,
                "source_snapshot_sha256": source_hash.hexdigest(),
                "requested_resources": {
                    "cpu_cores": cfg.cpu,
                    "memory_mib": cfg.memory_mib,
                    "disk_mib": cfg.disk_mib,
                    "spot": cfg.spot,
                    "region": cfg.region,
                },
                "duration_s": duration_s,
                "artifact_sha256": artifact_hashes,
            }
            (out_dir / "execution_metadata.json").write_text(
                json.dumps(metadata, indent=2, sort_keys=True) + "\n", encoding="utf-8"
            )
            emit_event(
                "daytona_artifacts_downloaded",
                status="completed",
                sandbox_id=sandbox_id,
                artifact_count=len(downloaded),
                artifacts=downloaded,
            )
            return DaytonaExecutionResult(
                sandbox_id=sandbox_id,
                exit_code=exit_code,
                reason=reason,
                stdout=stdout,
                stderr=stderr,
                duration_s=duration_s,
                artifact_names=tuple(downloaded),
            )
        finally:
            if sandbox is not None:
                try:
                    transport.delete(sandbox, cfg.delete_timeout_s)
                    emit_event(
                        "daytona_sandbox_deleted",
                        status="completed",
                        sandbox_id=transport.sandbox_id(sandbox),
                    )
                except Exception as exc:
                    emit_event(
                        "daytona_sandbox_delete_failed",
                        severity="warning",
                        status="warning",
                        error_type=type(exc).__name__,
                        error=_tail(str(exc)),
                    )
