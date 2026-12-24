# MOSAIC Schemas

This directory is the contract source of truth for cross-module payloads.

## Planned Schemas (v1.0.0)

- `scenario.schema.json` — scenario/config inputs
- `ground_truth.schema.json` — simulation ground truth state
- `sensor_frame.schema.json` — camera/lidar/radar observations
- `detection.schema.json` — normalized detections
- `track.schema.json` — tracked object states
- `world_model.schema.json` — world snapshot + memory objects
- `prediction.schema.json` — behavior predictions
- `risk.schema.json` — risk assessment
- `trajectory.schema.json` — planned trajectory
- `control_command.schema.json` — actuation command
- `safety_status.schema.json` — monitor/fallback status
- `experiment_report.schema.json` — evaluation output

## Rules

- Include `schema_version`, `run_id`, `frame_id`, `timestamp_s` where applicable.
- Use SI units and explicit coordinate frames.
- Keep backward-compatible changes additive within a major version.
- Validate Python/TS payloads in tests before integration.
