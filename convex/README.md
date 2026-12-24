# Convex Backend (Planned)

Convex stores application-facing state (not the simulation loop):
- scenarios (configs/templates)
- runs (status, mode, seed, git SHA)
- telemetry chunks (downsampled timeline)
- metrics/reports
- artifacts metadata

Planned functions:
- `scenarios.*` CRUD/list
- `runs.*` create/start/updateStatus/appendTelemetry/finalize
- `metrics.*` record/getByRun
- `artifacts.*` register/getByRun

Implementation starts after Python local runner emits stable schema-validated outputs.
