# MOSAIC Frontend Architecture

## Scope

The frontend is a read-only visualization and inspection layer for the recorded campaign in `outputs/evaluations/autonomous_system_v1/`. Python simulation and evaluation remain the source of truth. The repository had no implemented web framework or source files, so this implementation uses dependency-free ES modules and Canvas 2D, with Python's standard-library HTTP server as the local data adapter. This avoids introducing a build tool, UI framework or rendering dependency for a 2D recorded replay.

## Routes and components

- `/` — premium engineering landing page with a continuously advancing D1 seed-101 replay canvas, actual campaign result summaries, scenario table and architecture overview.
- `/simulator?id=…` — replay selector, Canvas viewport, overlays, playback timeline/speed, object inspector and current-frame telemetry.
- `/experiments` — 65 recorded experiments and paired metric comparison, with direct links to replay each run.
- `/method` — data source, synchronization and limitations.

`web/src/app.js` owns route rendering and UI event handling. `web/src/replay.js` owns recorded-time bracketing, measured-pose interpolation and sensor range/bearing projection. The Canvas renderer draws only values in the API payload. CSS is responsive. The landing page follows the supplied blue autonomous-car reference: a dark electric-blue vehicle scene, oversized editorial heading, sparse telemetry callouts, blue action button, and right-side expandable benefit list. The same blue-and-white palette carries through the replay, evidence, and system views. No stock images or invented scenario entities are used.

## Reference mapping

- The blue autonomous-car reference becomes a local electric-blue vehicle illustration with restrained replay telemetry sourced from saved D1 frames. The page labels it as a recorded simulation replay.
- Their oversized editorial headlines and compact supporting copy become the landing page's engineering narrative and campaign evidence.
- Freight capacity and vehicle callouts become selectable replay overlays and a live-in-replay telemetry panel populated from recorded sensor, track, prediction, risk, planning and safety outputs.
- The references' clean contrast and generous spacing are retained, while the frontend uses the Day 5 brief's charcoal, neutral and restrained amber palette.

## Frontend data contracts

`web/server.py` reads:

- `evaluation_record.json` for scenario, seed, evaluation mode, actual execution provenance, config hash, metrics and runtime.
- `config.resolved.json` for scenario name/map/ego context.
- `run_log.jsonl` for synchronized frame-level ego state, simulation agents, raw sensor observations, tracks, world state, predictions, risk, planner selection, proposed/applied control, safety verdict and events.

The frame adapter trims planner candidates to the selected candidate while retaining its logged states. Open-loop fields remain null/empty. Safety-disabled experiments retain a missing safety verdict; the UI does not fabricate one. Negative evaluator sentinels display as `not evaluated`; open-loop TTC displays as `not assessed`.

The adapter does not compute perception, tracks, prediction, risk, planning, control, safety or evaluation metrics. It only maps recorded Python artifacts to JSON.

## Backend API

The local server binds to `127.0.0.1` by default and serves static frontend assets and read-only JSON endpoints:

- `GET /api/health` — adapter/evaluation folder status and explicit recorded-replay source.
- `GET /api/summary` — campaign summary.
- `GET /api/coverage` — scenario and ablation coverage.
- `GET /api/experiments` — compact listing for all saved runs.
- `GET /api/experiment?id=…` — one saved experiment record.
- `GET /api/replay?id=…` — resolved config and compact frame array for a saved run.

The requested ID is matched against discovered records. Replay JSONL paths are resolved beneath the evaluation root before reading. A one-run LRU cache caps parsed replay retention. The adapter does not call Convex, Daytona, Sentry or the native extension. There is no write endpoint.

## Playback and timestamp synchronization

Replay frames contain their actual `timestamp_s`. The timeline spans the first and last recorded timestamps. At display refresh, `interpolateReplay` brackets the requested time by adjacent saved timestamps and linearly interpolates only ego and ground-truth agent pose/speed. It does not extrapolate beyond recorded frames and does not synthesize detection, track, prediction, risk, decision, plan or safety outputs; those stay attached to the earlier recorded frame until the next observation. At the final timestamp playback stops. Restart is provided by moving the timeline to the first frame and pressing play.

Sensor observations are projected for drawing using each recorded mount pose, range and bearing. Track overlays use actual `state_mean` and logged track IDs. Prediction paths and covariance ellipses use recorded prediction positions/covariances. The plan overlay renders the actual selected planner candidate. The optional simulation-state layer uses the saved simulator ground-truth agents, clearly labeled as simulation state.

## Error handling and empty data

Missing or malformed artifacts produce explicit JSON errors (404 for an unknown run, 503 for unavailable artifacts). The landing, experiment and replay views show loading/error/empty states. The frontend is usable without the evaluation directory for static navigation, but replay and evidence data show as unavailable rather than substituting demo values.

## Performance and accessibility

Canvas rendering avoids per-agent DOM updates. The canvas scales for device pixel ratio up to 2, uses a `ResizeObserver`-independent layout draw on each replay refresh, and uses a single requestAnimationFrame loop per active view. Replay JSON is cached for one run in Python. The interface adds no dependency or package install. Controls use native buttons, selects, checkboxes and range input; labels, focus outlines, high contrast, and mobile single-column layout are included.

The campaign files are large. The API reads one selected run and filters planner candidates, but browser memory still grows with the selected replay payload. Large phones may need shorter/selective frame endpoints if future artifacts grow substantially.

## Live simulation and external integrations

No live run transport is available in the repository, so all canvases explicitly say recorded simulation replay. The frontend does not imply current Convex availability, cloud deployment, Daytona execution or remote Sentry delivery. Existing road simulation supports scripted vehicles/pedestrians and synthetic sensors for the saved scenarios. It does not supply traffic lights, traffic signs, lane-change agents or dense traffic in this campaign, so those are not rendered.

## Verification

- Python adapter tests: `python -m pytest tests/python/test_web_replay_api.py`.
- Browser replay time/projection tests: `node --test web/tests/replay.test.mjs`.
- Local HTTP smoke: `/api/health`, `/api/experiments`, and `/api/summary` returned HTTP 200 and exposed 65 run records.

## Known limitations

- Recorded replay only; no live simulation, run creation or Convex client.
- Synthetic sensors and simulation-derived class labels; no real camera/LiDAR perception evidence.
- Frame interpolation affects only measured position/speed. Discrete subsystem artifacts remain at recorded frame timestamps.
- Object selection is by the actual track/world-object list; free-form map click picking is not implemented.
- Traffic signal, sign, lane-change and dense-traffic features are unsupported by the evaluated scenarios and are intentionally omitted.
