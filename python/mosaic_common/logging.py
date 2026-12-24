"""Structured JSONL logging and MOSAIC error hierarchy."""

from __future__ import annotations

import json
import time
from collections.abc import Iterable
from pathlib import Path
from typing import Any

from mosaic_common.errors import (
    ConfigError,
    GroundTruthIsolationError,
    MosaicError,
    SchemaValidationError,
)

__all__ = [
    "ConfigError",
    "GroundTruthIsolationError",
    "JsonlLogger",
    "MosaicError",
    "SchemaValidationError",
    "Timer",
]


class JsonlLogger:
    """Deterministic-order JSON Lines writer."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.path.open("w", encoding="utf-8", newline="\n")
        self.count = 0

    def write(self, record: dict[str, Any]) -> None:
        line = json.dumps(record, sort_keys=True, separators=(",", ":"), default=str)
        self._fh.write(line + "\n")
        self.count += 1

    def write_all(self, records: Iterable[dict[str, Any]]) -> None:
        for record in records:
            self.write(record)

    def flush(self) -> None:
        self._fh.flush()

    def close(self) -> None:
        if not self._fh.closed:
            self.flush()
            self._fh.close()

    def __enter__(self) -> JsonlLogger:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()


class Timer:
    """Wall-clock latency measurement for diagnostics (never affects sim time)."""

    def __init__(self) -> None:
        self._start = 0.0
        self.elapsed_ms = 0.0

    def __enter__(self) -> Timer:
        self._start = time.perf_counter()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.elapsed_ms = (time.perf_counter() - self._start) * 1000.0
