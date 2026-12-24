# MOSAIC Autonomous-System Evaluation ? v1

Evaluation date: 2026-12-24  
Campaign: `outputs/evaluations/autonomous_system_v1/`  
Status: completed local simulation campaign; no external backend or real-world evaluation.

## 1. Executive summary

The campaign executed 65 individual runs: five deterministic seeds for each of the eight existing scenarios (40 baseline runs), then five paired seeds for each of five treatments (25 ablation/comparison runs). Original scenario YAML files were not changed. Each run retained its resolved config, config hash, report, run/track/runtime logs, requested and actual native provenance, and source snapshot hash.

All 30 closed-loop baseline runs completed with zero geometry collision events. This is bounded evidence on six small scripted scenarios, not a general safety result. The open-loop S2 lead-braking baseline collided in all five seeds: 10 collision events and 10 collision frames per run, one contiguous episode, and zero minimum OBB clearance. Open-loop does not run the controller/planner/safety response and is reported separately.

A paired, one-factor D5 simulation ablation disabled the safety monitor. All five safety-disabled runs collided (mean 20.4 collision events and frames (2.04 s collision duration), one episode, 0 m mean minimum clearance), versus zero collisions and 4.216 m mean minimum clearance with the monitor enabled on the same seeds. The disabled runs made more route progress, which is unsafe progress. This supports a safety-monitor contribution on D5 only; it says nothing about real roads.

The most concerning closed-loop results are low route completion in D5/D6 and degraded sensing in D3/D6. Their detection recall diagnostics averaged 0.384 and 0.284, respectively; the system also recorded 71.8 and 102.8 interventions per run. The repository?s `false_brake_count` is a heuristic label, not a validated false-alarm measure; it averaged 56.8 and 33.4 in those scenarios. D5 had 21.8 interventions per run and 4.6 ADE / 10.2 FDE over the configured prediction horizon. These results show conservative/uncertain behavior and substantial prediction error alongside zero collisions.

Paired D5 native and Python runs had identical reported metric dictionaries for all five seeds. Native mode invoked 1,307 planner candidate evaluations per run on average. Median paired end-to-end speedup was 2.90x (sample standard deviation 0.70x); this is local timing evidence with no warm-up exclusion, not a kernel-only or hardware-general claim.

Sensor observations are synthetic, and class labels are copied from simulation ground truth. The sensor precision/recall values below describe this simulator?s synthetic observation model and do not measure camera/LiDAR perception accuracy.

## 2. Methodology

- Used the existing S1/S2 open-loop and D1?D6 closed-loop scenario YAML definitions without changing their contents. Each scenario used its existing seed plus the next four integer seeds.
- Executed full-system runs with `--native-mode native` semantics through `VerticalSliceRunner(native_mode="native")`. Ran five paired Python-forced D5 seeds for comparison. Actual mode, extension version, invoked operation counts and fallback fields are retained per run.
- Ablations changed one factor: D4 memory off; D2 prediction model CTRV to CV; D3 fusion bypassed; D5 safety monitor off (simulation-only); D5 Python instead of native. Matching scenario and seed are paired to the full-system native run.
- Config hashes are generated from each resolved scenario config. Each record also has a SHA-256 snapshot over runtime Python source, C++ source/header files, and scenario YAML files. Git revision was unavailable because this workspace is not a Git checkout.
- `mean ? SD` uses sample standard deviation across five seeds. Report medians and raw per-run evidence are in `evaluation_summary.json` and each run directory. No significance tests are claimed.
- Collisions use the repository?s shared yaw-aware OBB and swept geometry (`obb_swept_v2`). Collision events, collision frames and contiguous episodes remain separate. Collision duration is collision frames ? 0.1 s. Geometric near-miss frames use the protocol threshold of positive clearance <2 m on non-collision frames; risk-reported near misses use a distinct configured threshold.
- TTC time is accumulated from each frame?s logged risk `min_ttc_s` for thresholds 1, 2, 3 and 3.5 seconds. Open-loop runs have no risk assessment; their sentinel 999 s is not interpreted as a measured TTC.
- `route_completion` is the existing progress proxy, not a route success/arrival guarantee. The per-run `false_brake_count` is the existing heuristic (braking while TTC >5 s and separation >10 m), not independently adjudicated unnecessary intervention.
- Sensor diagnostic precision/recall is based on the simulator?s `true_emitted`, `false_positives`, and `missed` counters. Configured false-positive rates are zero, so this campaign cannot evaluate false-positive robustness.
- No process RSS measurement was available. Runtime is `VerticalSliceRunner.run()` wall time; subsystem timings are logged per frame. No multi-agent scale sweep was made.

Reproduction commands:

```powershell
python scripts/evaluate_autonomous_system_v1.py
python scripts/summarize_autonomous_evaluation_v1.py
```

## 3. Scenario coverage

The full coverage matrix distinguishes implemented, executed, repeated, passed, failed, blocked, and not evaluated categories in `outputs/evaluations/autonomous_system_v1/scenario_coverage_matrix.json`.

| Scenario | Mode | Seeds | Collision result | Status |
|---|---|---:|---|---|
| S1 straight clear | Open-loop | 42?46 | 0 events/frames; 15.50 m mean minimum OBB clearance | Executed baseline; not closed-loop evidence |
| S2 lead vehicle brake | Open-loop | 42?46 | 10 events/frames, 1 episode, 1.0 s collision duration, 0 m clearance per run | Failed zero-collision criterion; retained |
| D1 bus occluded pedestrian | Closed-loop | 101?105 | 0 collisions; 4.02 ?0.28 m clearance | Passed the scenario?s zero-collision criterion |
| D2 crossing motorcycle | Closed-loop | 102?106 | 0 collisions; 11.35 ?0.40 m clearance | Passed; crossing agent, not an intersection-control test |
| D3 camera/LiDAR degradation | Closed-loop | 103?107 | 0 collisions; 19.64 ?0.18 m clearance | Passed zero-collision criterion; poor degraded-sensor tracking |
| D4 temporary occlusion loss | Closed-loop | 104?108 | 0 collisions; 3.15 ?0.25 m clearance | Passed zero-collision criterion |
| D5 emergency braking | Closed-loop | 105?109 | 0 collisions; 4.22 ?0.31 m clearance | Passed zero-collision criterion; high intervention and prediction error |
| D6 combined uncertainty/occlusion | Closed-loop | 106?110 | 0 collisions; 6.36 ?0.70 m clearance | Passed zero-collision criterion; high intervention and low completion |

Unsupported or untested categories: traffic lights/signs; multiple pedestrians; false-positive robustness; delayed sensor observations; dense traffic; lane changes/merging; explicit unexpected dynamic obstacles. D2 is a crossing motorcycle but not a full intersection scenario. Existing traffic is at most two agents. Occlusion-reasoning and uncertainty-aware-planning disabled ablations are blocked because there is no independent runtime switch; memory-off is measured separately.

## 4. Open-loop versus closed-loop

S1 and S2 apply zero command and omit prediction, risk, decision, planning, controller and safety. S1?s no-collision result is only a clear-scene baseline. S2?s repeated collision is an expected limitation of this open-loop setup and must not be used to characterize the closed-loop controller.

D1?D6 execute the causal runtime path and log world state, predictions, risk, plan, proposed/applied command, safety verdict and resulting simulation state. All 55 closed-loop baseline/treatment runs changed applied command values over time; all 55 contain logged prediction/risk/plan outputs. Safety overrides were present in 46 runs. Ground truth is used by simulation/sensor generation and evaluator only; source keeps runtime autonomy boundaries typed and guarded, with a runtime guard that is not a complete recursive object-graph taint checker. Evaluation artifacts intentionally contain ground truth.

## 5. Safety results

Closed-loop full-system native baseline results, mean ? sample SD over five seeds:

| Scenario | Collision events | Collision frames | Episodes | Min OBB clearance (m) | Min TTC (s) | Safety interventions/run | Route completion |
|---|---:|---:|---:|---:|---:|---:|---:|
| D1 | 0 | 0 | 0 | 4.02 ?0.28 | 2.13 ?0.39 | 2.2 ?2.4 | 0.799 ?0.042 |
| D2 | 0 | 0 | 0 | 11.35 ?0.40 | 2.84 ?0.09 | 0.6 ?0.9 | 1.000 ?0.000 |
| D3 | 0 | 0 | 0 | 19.64 ?0.18 | 10.36 ?4.61 | 71.8 ?1.1 | 0.445 ?0.023 |
| D4 | 0 | 0 | 0 | 3.15 ?0.25 | 2.32 ?0.04 | 5.6 ?1.8 | 0.500 ?0.025 |
| D5 | 0 | 0 | 0 | 4.22 ?0.31 | 4.04 ?0.28 | 21.8 ?8.1 | 0.418 ?0.003 |
| D6 | 0 | 0 | 0 | 6.36 ?0.70 | 2.57 ?1.39 | 102.8 ?0.4 | 0.281 ?0.016 |

No closed-loop baseline had a geometric near-miss frame at the protocol?s <2 m threshold. D1 spent 0.12 s/run below 2 s TTC on average; D6 spent 0.34 s/run below 2 s. D6 spent 1.6 s/run below 3.5 s. D3/D6 high `false_brake_count` values (56.8/33.4 per run) are heuristic candidates for review, not verified false alarms. Emergency safe-hold (`EMERGENCY_STOP`) frames averaged 2.2/run in D1, 5.6 in D4, and 47.2 in D6; see detailed per-run verdicts.

The paired D5 safety-disabled research-only ablation changed mean collision events/frames from 0/0 to 20.4/20.4, episodes from 0 to 1, and minimum clearance from 4.216 m to 0 m. Route completion increased by 0.237 while collisions occurred. On these same deterministic seeds, the comparison supports the monitor?s contribution to collision avoidance in D5. It is not an operational mode and does not establish general safety.

## 6. Perception and tracking

| Scenario | Synthetic sensor diagnostic precision | Synthetic sensor recall | Position RMSE (m) | Track completeness | ID switches | Velocity RMSE (m/s) |
|---|---:|---:|---:|---:|---:|---:|
| S1 | 1.000 | 0.983 | 0.078 | 1.000 | 0 | 1.669 |
| S2 | 1.000 | 0.992 | 0.084 | 0.990 | 0 | 1.263 |
| D1 | 1.000 | 0.984 | 0.104 | 0.890 | 0 | 2.080 |
| D2 | 1.000 | 0.993 | 0.120 | 0.669 | 0 | 1.644 |
| D3 | 1.000 | 0.384 | 1.032 | 0.414 | 0 | 4.891 |
| D4 | 1.000 | 0.992 | 0.079 | 0.617 | 0 | 3.050 |
| D5 | 1.000 | 0.984 | 0.075 | 1.000 | 0 | 2.168 |
| D6 | 1.000 | 0.284 | 1.064 | 0.267 | 0.2 | 5.631 |

The diagnostic precision of 1.0 reflects zero configured false-positive rate, not tested precision under false positives. Labels are derived from simulated truth. The tracking proxy associates nearest tracks within 4 m; velocity RMSE and association precision/recall are documented in the JSON summary. Fragmentation and independent real-sensor classification were not measured. These numbers do not establish camera or LiDAR perception accuracy.

## 7. World model, memory and occlusion

The evaluator recorded memory-source object frames, stale-object frames, memory reacquisition event counts, false-persistence counts, confidence and position covariance in the preserved run logs. D1 averaged 5 memory-occluded frames/run and 0.8 reacquisition events; D4 averaged 3 and 1.0; D6 averaged 10.2 and 10.6. D6 averaged 3.8 memory false-persistence frames/run and 88.2 stale-object frames/run. Mean confidence on memory-source states was 0.760 in D1, 0.818 in D4, and 0.476 in D6, with mean freshness around 0.38?0.43 s. Memory-source position covariance trace averaged about 0.25 m? in D1, 0.21 m? in D4, and 6.59 m? in D6, showing much larger uncertainty under combined degradation. These are observed state summaries, not a fitted confidence-decay calibration. Reacquisition delay cannot be reliably derived from the current `last_observation_s` field and is marked not measured. No scenario has multiple simultaneous pedestrians/occluded agents.

Disabling memory in paired D4 runs had nearly no effect on position RMSE (?0.000001 m) or route completion (+0.0004), and reduced ADE/FDE by 0.072/0.112 m. This test provides no evidence of a material memory benefit on this D4 setup. It does not invalidate memory outside this limited scenario.

## 8. Behaviour prediction

Prediction errors are present for closed-loop scenarios only; open-loop prediction metrics are unavailable. ADE/FDE (m, mean over seeds): D1 0.514/0.897; D2 0.690/1.215; D3 degradation 3.504/6.037; D4 occlusion 0.486/0.865; D5 braking 4.632/10.235; D6 combined 4.231/7.411. The configured horizon is 3 s. Error is materially higher for D3, D5 and D6. Object-type-specific and horizon-stratified errors are not emitted by the current evaluator and remain unmeasured.

Prediction is passed into risk assessment and planner calls in the runtime loop and is present in every closed-loop artifact. The D2 CTRV-to-CV paired baseline reduced ADE/FDE by 0.101/0.195 m but reduced minimum clearance by 0.248 m and added 2.2 interventions/run; neither variant collided. The result is a tradeoff, not evidence that one predictor is generally better.

## 9. Uncertainty and risk

World-model covariance and risk/TTC values grow or change under sensor degradation. D3 and D6 sensor diagnostic recall fell to 0.384 and 0.284. D6?s logged memory-position covariance trace averaged 6.59 m? versus 0.21?0.25 m? in D1/D4. D6 also had low track completeness (0.267), 0.2 mean ID switches and 4.23/7.41 m ADE/FDE. These are useful degradation signals, not calibrated uncertainty evidence.

The campaign did not measure calibration curves, coverage, Brier scores, or uncertainty-to-risk sensitivity under a controlled parameter sweep. It cannot establish calibrated uncertainty, false-alarm rates, or missed-danger rates. No false-positive sensor condition was present.

## 10. Planning and control

Closed-loop reports show controller proposals, safety-applied commands, and subsequent simulation frames. D2 completed the configured progress proxy in all five seeds; D3, D5 and D6 averaged 0.445, 0.418 and 0.281. D5 and D6 combine high safety intervention counts with low route progress. The safety-disabled D5 arm moved farther but collided in every seed, showing why progress alone is not a safety measure.

Safety override events are directly logged. A representative D5 seed-105 frame has a proposed braking command rejected because the safety monitor?s geometry check reports insufficient braking clearance; the applied fallback is `EMERGENCY_STOP`. The paired D5 ablation provides stronger causal evidence than the frame example.

## 11. Ablations

Mean paired treatment-minus-full-system-native deltas over five matching seeds:

| Treatment | ? collisions | ? minimum clearance (m) | ? route completion | ? position RMSE (m) | ? ADE/FDE (m) | Finding |
|---|---:|---:|---:|---:|---:|---|
| D4 memory off | 0 | +0.022 | +0.0004 | ~0 | ?0.072/?0.112 | No material measured change; prediction error slightly lower |
| D2 CTRV?CV | 0 | ?0.248 | 0 | ~?0.0001 | ?0.101/?0.195 | Prediction error lower, clearance/interventions worse |
| D3 fusion bypass | 0 | +0.015 | ?0.0136 | +0.0247 | ?0.454/?0.784 | Mixed; slightly worse tracking/progress but lower prediction error |
| D5 safety off (sim only) | +20.4 | ?4.216 | +0.237 | ?0.0044 | ?0.066/?0.134 | More progress, but collisions in all five seeds |
| D5 Python vs native | 0 | 0 | 0 | 0 | 0/0 | Reported metric dictionaries identical by seed |

No statistical significance is claimed. Occlusion reasoning and uncertainty-aware planning could not be independently switched off without changing additional behavior, so those ablations are blocked rather than approximated.

## 12. Native/Python comparison

D5 seeds 105?109 were run in both explicitly forced modes. Each native run invoked 1,301?1,320 native candidate evaluations and zero Python candidate evaluations; each Python run invoked the same count of Python evaluations and zero native operations. Extension version was 0.1.0. All reported metric dictionaries matched exactly per seed.

Across paired runs, mean end-to-end wall time was 2.752 ?0.347 s native and 8.682 ?1.617 s Python; the mean paired Python/native speedup was 3.18x (SD 0.70x), median 2.90x. The timer includes runner execution and artifact writing, excludes runner construction, and had no explicit warm-up exclusion. Historical kernel/batch benchmarks report larger speedups (e.g. D5 batch evaluator 57.19x) in `docs/NATIVE_BENCHMARK_RESULTS.md`; those are separate measurements and are not re-run campaign evidence.

## 13. Runtime

All 65 runs were serial on the same Windows/Python 3.14.10 host. Campaign `run()` wall time averaged 2.73 s across mixed scenarios/treatments; this pooled value is descriptive only. Closed-loop planning dominates in the prior component profile, while per-run subsystem timings are retained in `runtime_log.jsonl` and summarized by scenario. Throughput varied with scenario and mode; D5 seed-level values are included in `evaluation_summary.json`.

Process memory/RSS and scaling with agent count were not measured. Existing scenarios only cover one or two scripted agents. Performance numbers are local prototype results, not deployment capacity claims.

## 14. Failure analysis

`outputs/evaluations/autonomous_system_v1/failure_cases.json` captures the first collision frame from each of 10 failed runs, including timestamp/frame, sensor observations, tracks, world model, prediction, risk, decision, plan, proposed/applied commands, safety verdict and actual event. Five are open-loop S2 baseline collisions; five are safety-disabled D5 simulation ablation collisions. The full output of every run remains under `runs/`.

Failure taxonomy:

1. **Open-loop lead collision (S2):** zero command persists through scripted lead braking; no closed-loop planner/controller/safety response is active.
2. **Safety-disabled D5 collision:** removing the monitor allows the proposed controller path to continue into geometric overlap. Paired seeds show this treatment-specific failure.
3. **Degraded observation quality (D3/D6, no collision):** sensor miss/dropout diagnostics reduce recall and track completeness; intervention and heuristic false-brake counts rise while route progress falls.
4. **Forecast degradation (D5/D6):** large FDE despite collision-free safety-managed runs; safety outcome does not imply accurate prediction.

## 15. Limitations

- This is a deterministic, 2D scripted simulator with synthetic noisy range/bearing sensors and simulation-derived semantic labels.
- Five seeds per cell are a small sample; no statistical significance or generalization is claimed.
- Sensor false positives, signals/signs, multi-pedestrian traffic, dense traffic, lane changes, merges, delayed sensors and dynamic surprise obstacles were not exercised.
- Memory-off and prediction/fusion treatments are limited to one scenario each. No independent occlusion or uncertainty-aware planning switch exists.
- Some metric proxies have narrow definitions: route progress is not arrival; false-brake count is heuristic; track association uses a 4 m nearest-neighbor gate.
- Reacquisition delay, track fragmentation, object-type prediction errors, calibration, process memory, agent-count scaling, and high-fidelity dynamics were not measured.
- Convex was tested only with local function tests in Day 4A; no live backend is claimed. Daytona remains fake-transport verified only. No remote resources were used here.

## 16. Research conclusions

MOSAIC demonstrates an integrated closed-loop simulation stack that can keep the ego vehicle collision-free in these six tested scripted scenarios across five seeds each, with logged interventions and safety overrides. The paired safety-disabled D5 condition strengthens the narrow claim that the safety monitor matters for that scenario. It does not justify a system-wide safety claim.

The same evidence shows weaknesses: the open-loop brake baseline collides; D3/D6 sensing degradation produces poor recall/tracking and many interventions; D5/D6 prediction errors are large; and safety-managed route progress is low in difficult scenarios. Memory?s measured D4 benefit was negligible, and prediction/fusion ablations show metric tradeoffs rather than uniform gains. Native execution preserves outputs while reducing measured end-to-end runtime on D5.

MOSAIC is a research simulation prototype, not validated autonomous driving, real-world perception, or calibrated risk technology.

## 17. Future work

Add independently generated sensor observations and perception labels; real signalized-intersection, multi-pedestrian, dense traffic, false-positive, delayed-sensor, lane-change and surprise-obstacle scenarios; metric support for prediction by type/horizon and reacquisition delay; independent switches for occlusion reasoning and uncertainty-aware planning; larger paired seed counts; repeated-run determinism and memory/RSS/runtime scaling; and controlled sensor/risk sweeps. Preserve safety-disabled experiments as simulation-only.

## Evidence and figures

- Per-run records: `outputs/evaluations/autonomous_system_v1/runs/`
- Machine summary: `outputs/evaluations/autonomous_system_v1/evaluation_summary.json`
- Coverage matrix: `outputs/evaluations/autonomous_system_v1/scenario_coverage_matrix.json`
- Failure evidence: `outputs/evaluations/autonomous_system_v1/failure_cases.json`
- Figures (all are actual run data; titles identify scenario, seed and mode, axes include units): `outputs/evaluations/autonomous_system_v1/figures/D5_seed105_trajectories.png`, `D5_seed105_ttc.png`, `D6_seed106_uncertainty.png`, and `D5_safety_ablation_collision_frames.png`.
