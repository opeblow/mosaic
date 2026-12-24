# Native Equivalence (Day 3B)

## Declared tolerances
- Scalar OBB clearance / projected clearance: `<= 1e-9`.
- OBB overlap / swept OBB overlap: exact boolean parity (no false negatives vs Python reference).
- Uncertainty radius: `<= 1e-9`.
- Batch candidate `cost_total`, `min_separation_m`, `min_ttc_s`: `<= 1e-6`; `valid` and `rejection_reason` exact parity.
- End-to-end metrics: `<= 1e-9`; per-frame selected candidate and planning status exact parity. `run_log.jsonl` differs only by floating-point summation order in `cost_total` (max observed `~5e-16`) and timing/latency fields.

## Coverage (`tests/python/test_native_parity.py`)
- Scalar parity on aligned, rotated, touching (`4.5` vs `4.5+1e-6`), separated, and degenerate configurations; `tol` in `{0.0, 1e-9, 1e-6}`.
- 900 seeded randomized OBB pairs (3 seeds x 300): clearance and overlap parity, explicit no-false-negative check.
- 160 seeded randomized swept-OBB cases and uncertainty-radius cases (2 seeds x 80).
- Invalid input rejection: zero-length OBB, NaN covariance, empty `BatchEvalSpec` -> `ValueError`.
- Full closed-loop scenario differential on D1-D6: forces native path (asserts no fallback warning), compares report metrics, `day2` block, frame count, per-frame selected ID/status, and every candidate's `valid`, `cost_total`, `min_separation_m`, `min_ttc_s`.

## Result
All 14 executed parity tests passed (S1/S2 open-loop skipped by design); full suite `65 passed, 2 skipped`; Ruff clean. No collision false negatives observed. Native path is verified to execute rather than silently fall back.
