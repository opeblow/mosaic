"""Generate JSON Schema contract files from the versioned Python contracts."""

from __future__ import annotations

import json
from pathlib import Path

from mosaic_common import types

MODELS = {
    "ground_truth.schema.json": types.GroundTruthState,
    "sensor_frame.schema.json": types.SensorFrame,
    "detection.schema.json": types.DetectionSet,
    "track.schema.json": types.TrackSet,
    "control_command.schema.json": types.ControlCommand,
    "experiment_report.schema.json": types.ExperimentReport,
    "ego_odometry.schema.json": types.EgoOdometry,
    "world_state.schema.json": types.WorldState,
    "prediction_set.schema.json": types.PredictionSet,
    "risk_assessment.schema.json": types.RiskAssessment,
    "decision.schema.json": types.Decision,
    "plan.schema.json": types.Plan,
    "safety_verdict.schema.json": types.SafetyVerdict,
}


def generate(out_dir: str | Path) -> list[Path]:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    written = []
    for filename, model in MODELS.items():
        schema = model.model_json_schema()
        schema["$id"] = f"mosaic://schemas/{filename}"
        path = out / filename
        path.write_text(json.dumps(schema, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        written.append(path)
    return written


if __name__ == "__main__":
    for p in generate(Path(__file__).resolve().parents[1] / "schemas"):
        print(p)
