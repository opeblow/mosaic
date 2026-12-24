# MOSAIC web experience

This folder contains a dependency-free browser frontend and a read-only Python adapter for the local recorded autonomous-system evaluation.

From the repository root:

```powershell
python -m web.server --port 8000
```

Open `http://127.0.0.1:8000`. The home page is a cinematic recorded replay, `/simulator` provides timestamped playback and subsystem inspection, `/experiments` lists and compares saved runs, and `/method` describes the frontend architecture.

The app reads `outputs/evaluations/autonomous_system_v1/`. It does not launch a simulation, call Convex or Daytona, or claim that replay is live. If evaluation artifacts are absent, the app shows a data-unavailable state.

The renderer uses browser Canvas 2D and modern ES modules. No frontend packages or build step are required. Run its playback tests with `node --test web/tests/replay.test.mjs`; run adapter checks with `python -m pytest tests/python/test_web_replay_api.py`.
