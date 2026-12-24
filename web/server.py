"""Read-only HTTP adapter for MOSAIC's recorded evaluation artifacts."""

from __future__ import annotations

import argparse
import json
import mimetypes
import os
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, unquote, urlparse

ROOT = Path(__file__).resolve().parents[1]
WEB_ROOT = Path(__file__).resolve().parent
EVALUATION_ROOT = Path(
    os.environ.get(
        "MOSAIC_EVALUATION_ROOT", str(ROOT / "outputs" / "evaluations" / "autonomous_system_v1")
    )
).expanduser().resolve()


def experiment_key(record: dict[str, Any]) -> str:
    return "|".join(
        str(record[k]) for k in ("variant", "scenario_id", "seed", "requested_execution_mode")
    )


@lru_cache(maxsize=1)
def records() -> tuple[dict[str, Any], ...]:
    found = []
    for path in EVALUATION_ROOT.glob("runs/**/evaluation_record.json"):
        row = json.loads(path.read_text(encoding="utf-8"))
        found.append({**row, "_record_path": str(path)})
    return tuple(sorted(found, key=lambda x: (x["scenario_id"], x["seed"], x["variant"])))


def find_record(key: str) -> dict[str, Any]:
    for row in records():
        if experiment_key(row) == key:
            return row
    raise KeyError("Recorded experiment not found")


@lru_cache(maxsize=1)
def replay_rows(path_text: str) -> tuple[dict[str, Any], ...]:
    path = Path(path_text)
    if not path.resolve().is_relative_to(EVALUATION_ROOT.resolve()):
        raise ValueError("Replay path is outside the evaluation directory")
    return tuple(
        json.loads(line)
        for line in (path.parent / "run_log.jsonl").read_text(encoding="utf-8").splitlines()
        if line.strip()
    )


def public_record(row: dict[str, Any]) -> dict[str, Any]:
    return {
        "id": experiment_key(row),
        "variant": row["variant"],
        "treatment": row["treatment"],
        "scenario_id": row["scenario_id"],
        "scenario_file": row["scenario_file"],
        "seed": row["seed"],
        "evaluation_mode": row["autonomy_mode"],
        "requested_execution_mode": row["requested_execution_mode"],
        "actual_execution_provenance": row["actual_execution_provenance"],
        "config_hash": row["config_hash"],
        "num_frames": row["num_frames"],
        "duration_s": row["duration_s"],
        "metrics": row["metrics"],
        "wall_time_s": row["wall_time_s"],
    }


def frame_view(row: dict[str, Any]) -> dict[str, Any]:
    plan = row.get("plan") or {}
    selected = next(
        (x for x in plan.get("candidates", []) if x.get("candidate_id") == plan.get("selected_id")),
        None,
    )
    return {
        "frame_id": row["frame_id"],
        "timestamp_s": row["timestamp_s"],
        "ego": row["ego_gt"],
        "ego_estimate": row.get("ego_odometry"),
        "agents": [
            {
                "id": x["id"],
                "class_label": x["object_class"],
                "pose": x["pose"],
                "velocity": x["velocity"],
                "speed_m_s": x["speed_m_s"],
                "shape": x["shape"],
                "visible": x["visible"],
            }
            for x in row.get("gt_objects", [])
        ],
        "sensors": [
            {
                "sensor_id": x["sensor_id"],
                "modality": x["modality"],
                "mount_pose": x["mount_pose"],
                "observations": x.get("observations", []),
                "degraded": x.get("degraded", False),
                "diagnostics": x.get("diagnostics"),
            }
            for x in row.get("sensor_frames", [])
        ],
        "tracks": row.get("tracks", []),
        "world_state": row.get("world_state"),
        "predictions": (row.get("predictions") or {}).get("predictions", []),
        "risk": row.get("risk"),
        "decision": row.get("decision"),
        "plan": {
            "planning_status": plan.get("planning_status"),
            "selected_id": plan.get("selected_id"),
            "selected_candidate": selected,
            "candidate_count": len(plan.get("candidates", [])),
            "rejected": plan.get("rejected", []),
        }
        if plan
        else None,
        "proposed_command": row.get("proposed_command"),
        "applied_command": row.get("applied_command"),
        "safety_verdict": row.get("safety_verdict"),
        "events": row.get("events", []),
    }


def replay_data(key: str) -> dict[str, Any]:
    rec = find_record(key)
    rec_path = Path(rec["_record_path"])
    run_dir = rec_path.parent
    config = json.loads((run_dir / "config.resolved.json").read_text(encoding="utf-8"))
    frames = replay_rows(str(rec_path))
    return {
        "experiment": public_record(rec),
        "config": {
            "name": config.get("name"),
            "description": config.get("description"),
            "map": config.get("map", {}),
            "ego": config.get("ego", {}),
            "agents": config.get("agents", []),
            "sensors": config.get("sensors", []),
        },
        "frames": [frame_view(row) for row in frames],
    }


class Handler(BaseHTTPRequestHandler):
    server_version = "MOSAICReplay/1.0"

    def _json(self, value: Any, status: int = 200) -> None:
        body = json.dumps(value, separators=(",", ":")).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        parsed = urlparse(self.path)
        params = parse_qs(parsed.query)
        try:
            if parsed.path == "/api/health":
                if not EVALUATION_ROOT.is_dir():
                    self._json(
                        {"status": "unavailable", "detail": "Evaluation output folder is missing"},
                        503,
                    )
                    return
                self._json({"status": "ready", "source": "recorded_simulation_replay"})
            elif parsed.path == "/api/summary":
                self._json(
                    json.loads(
                        (EVALUATION_ROOT / "evaluation_summary.json").read_text(encoding="utf-8")
                    )
                )
            elif parsed.path == "/api/coverage":
                self._json(
                    json.loads(
                        (EVALUATION_ROOT / "scenario_coverage_matrix.json").read_text(
                            encoding="utf-8"
                        )
                    )
                )
            elif parsed.path == "/api/experiments":
                self._json([public_record(row) for row in records()])
            elif parsed.path == "/api/experiment":
                key = params.get("id", [""])[0]
                self._json(public_record(find_record(key)))
            elif parsed.path == "/api/replay":
                key = params.get("id", [""])[0]
                self._json(replay_data(key))
            elif parsed.path == "/" or parsed.path.startswith(
                ("/simulator", "/experiments", "/method")
            ):
                self._static(WEB_ROOT / "index.html")
            else:
                relative = unquote(parsed.path.lstrip("/"))
                target = (WEB_ROOT / relative).resolve()
                if not target.is_relative_to(WEB_ROOT.resolve()) or not target.is_file():
                    self._json({"error": "Not found"}, 404)
                    return
                self._static(target)
        except KeyError as exc:
            self._json({"error": str(exc)}, 404)
        except (FileNotFoundError, json.JSONDecodeError, OSError) as exc:
            self._json(
                {"error": "Recorded evaluation data is unavailable", "detail": str(exc)}, 503
            )

    def _static(self, path: Path) -> None:
        body = path.read_bytes()
        self.send_response(200)
        self.send_header(
            "Content-Type", mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        )
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt: str, *args: Any) -> None:
        print(f"[mosaic-web] {self.address_string()} {fmt % args}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Serve the local MOSAIC recorded replay frontend")
    parser.add_argument(
        "--host",
        default=os.environ.get("MOSAIC_HOST", "0.0.0.0" if "PORT" in os.environ else "127.0.0.1"),
    )
    parser.add_argument("--port", type=int, default=int(os.environ.get("PORT", "8000")))
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"MOSAIC recorded-replay frontend: http://{args.host}:{args.port}")
    print("Data source: outputs/evaluations/autonomous_system_v1/ (read-only)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopping MOSAIC frontend")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
