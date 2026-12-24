# Day 3B Native Benchmark Results

Source: `outputs/baselines/day3b_native_cpp/benchmark_summary.json` and `.md` (5 measured end-to-end runs, 20 batch, 200 micro).

## Microbenchmarks

| kernel | python median ms | native median ms | median speedup |
|---|---:|---:|---:|
| obb_clearance | 0.010300 | 0.000800 | 12.88x |
| obb_overlap | 0.010400 | 0.000800 | 13.00x |
| swept_obb_overlap | 0.022200 | 0.001300 | 17.08x |
| uncertainty_radius | 0.016150 | 0.000600 | 26.92x |

## Batch evaluator (including Python->C++ boundary construction)

| scenario | python median ms | native median ms | median speedup | boundary overhead ms |
|---|---:|---:|---:|---:|
| D1_bus_occluded_pedestrian | 29.631 | 0.485 | 61.13x | 0.176 |
| D5_emergency_braking | 37.485 | 0.655 | 57.19x | 0.205 |
| D6_combined_uncertainty_occlusion | 28.446 | 0.434 | 65.48x | 0.191 |

## End-to-End

| scenario | python median ms | native median ms | end-to-end speedup | planning speedup | raw run_log hash identical |
|---|---:|---:|---:|---:|---|
| S2_lead_vehicle_brake | 216.796 | 225.860 | 0.96x | 0.00x | True |
| D1_bus_occluded_pedestrian | 10213.124 | 4008.582 | 2.55x | 35.84x | False |
| D5_emergency_braking | 5919.627 | 2189.069 | 2.70x | 29.32x | False |
| D6_combined_uncertainty_occlusion | 6401.254 | 2336.863 | 2.74x | 27.53x | False |

## Notes
- Raw `run_log.jsonl` SHA-256 differs for closed-loop scenarios only due to timing/latency fields and ~5e-16 `cost_total` summation-order rounding; semantic determinism is enforced by `tests/python/test_native_parity.py`.
- Independent audit rerun (`outputs/baselines/day3b_native_cpp_audit/`): scalar 9.12–53.67x, batch 68.78–72.69x, planning 28.94–36.52x, end-to-end 2.52–2.81x. See `docs/DAY3B_INDEPENDENT_AUDIT.md`.

## Known measurement limitation (retained after Day 3B independent audit)
- The benchmark harness has **no explicit warmup exclusion**: all timed invocations, including the first, are included in measured samples (200 micro, 20 batch, 5 end-to-end). This limitation remains unresolved; do not claim it was fixed without new evidence.
