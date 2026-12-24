from __future__ import annotations

import math
import random
from pathlib import Path

import pytest
from mosaic_common import load_scenario
from mosaic_common.geometry import obb_clearance, obb_overlap, swept_obb_overlap
from mosaic_common.native import (
    native_available,
    native_module,
    native_version,
)
from mosaic_eval.runner import VerticalSliceRunner
from mosaic_planning.costs import _uncertainty_radius

pytestmark = pytest.mark.skipif(
    not native_available(), reason="mosaic_native C++ extension not built"
)

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = sorted((ROOT / "configs" / "scenarios").glob("*.yaml"))


def test_native_module_metadata():
    mod = native_module()
    assert mod is not None
    assert native_version() == "0.1.0"


@pytest.mark.parametrize(
    "args",
    [
        (0, 0, 0, 4.5, 2.0, 0, 0, 0, 4.5, 2.0),
        (0, 0, 0, 4.5, 2.0, 10, 0, 0, 4.5, 2.0),
        (0, 0, 0, 4.5, 2.0, 4.5, 0, 0, 4.5, 2.0),
        (0, 0, 0, 4.5, 2.0, 4.5 + 1e-6, 0, 0, 4.5, 2.0),
        (0, 0, 0.3, 4.5, 2.0, 8, 1, -0.4, 4.0, 1.8),
        (0, 0, math.pi / 2, 4.5, 2.0, 0, 6, 0.2, 4.5, 2.0),
        (1, 2, -0.7, 3.2, 1.6, -2, -3, 1.1, 5.0, 2.2),
    ],
)
def test_obb_scalar_parity(args):
    mod = native_module()
    assert mod.obb_clearance(*args) == pytest.approx(
        obb_clearance(*args), abs=1e-9
    )
    assert mod.obb_overlap(*args) == obb_overlap(*args)
    for tol in (0.0, 1e-9, 1e-6):
        assert mod.obb_overlap(*args, tol=tol) == obb_overlap(*args, tol=tol)


@pytest.mark.parametrize("seed", [1, 7, 42])
def test_obb_random_parity_no_false_negatives(seed):
    mod = native_module()
    rng = random.Random(seed)
    for _ in range(300):
        args = (
            rng.uniform(-10, 10),
            rng.uniform(-10, 10),
            rng.uniform(-math.pi, math.pi),
            rng.uniform(1.0, 6.0),
            rng.uniform(0.8, 3.0),
            rng.uniform(-10, 10),
            rng.uniform(-10, 10),
            rng.uniform(-math.pi, math.pi),
            rng.uniform(1.0, 6.0),
            rng.uniform(0.8, 3.0),
        )
        py_clearance = obb_clearance(*args)
        native_clearance = mod.obb_clearance(*args)
        assert native_clearance == pytest.approx(py_clearance, abs=1e-9)
        py_overlap = obb_overlap(*args)
        native_overlap = mod.obb_overlap(*args)
        assert native_overlap == py_overlap
        if py_overlap:
            assert native_overlap


@pytest.mark.parametrize("seed", [3, 11])
def test_swept_and_uncertainty_parity(seed):
    mod = native_module()
    rng = random.Random(seed)
    for _ in range(80):
        prev_a = (rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-1, 1))
        curr_a = (rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-1, 1))
        prev_b = (rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-1, 1))
        curr_b = (rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-1, 1))
        dims_a = mod.VehicleDimensions(rng.uniform(1.5, 5.0), rng.uniform(1.0, 2.5))
        dims_b = mod.VehicleDimensions(rng.uniform(1.5, 5.0), rng.uniform(1.0, 2.5))
        native = mod.swept_obb_overlap(
            mod.Pose2(*prev_a),
            mod.Pose2(*curr_a),
            dims_a,
            mod.Pose2(*prev_b),
            mod.Pose2(*curr_b),
            dims_b,
            12,
        )
        expected = swept_obb_overlap(
            prev_a, curr_a, (dims_a.length_m, dims_a.width_m),
            prev_b, curr_b, (dims_b.length_m, dims_b.width_m), 12,
        )
        assert native == expected

        cxx = rng.uniform(-0.5, 4.0)
        cxy = rng.uniform(-2.0, 2.0)
        cyy = rng.uniform(-0.5, 4.0)
        k = rng.choice((1.0, 2.0, 3.0))
        assert mod.uncertainty_radius(cxx, cxy, cyy, k) == pytest.approx(
            _uncertainty_radius((cxx, cxy, cyy), k), abs=1e-9
        )


def test_invalid_native_inputs_rejected():
    mod = native_module()
    with pytest.raises(ValueError):
        mod.obb_clearance(0, 0, 0, 0.0, 2.0, 1, 1, 0, 4.5, 2.0)
    with pytest.raises(ValueError):
        mod.uncertainty_radius(float("nan"), 0.0, 1.0, 2.0)
    with pytest.raises(ValueError):
        spec = mod.BatchEvalSpec()
        mod.evaluate_candidates_batch(spec)


@pytest.mark.parametrize("scenario_path", SCENARIOS, ids=lambda p: p.stem)
def test_scenario_native_planner_parity(scenario_path, tmp_path):
    config = load_scenario(scenario_path)
    if config.autonomy.mode != "closed_loop":
        pytest.skip("native planner acceleration applies to closed-loop scenarios")

    def run(use_native: bool):
        runner = VerticalSliceRunner(config, tmp_path / f"run_{use_native}")
        runner.planner.use_native = use_native
        report = runner.run()
        return report, runner._frame_rows

    py_report, py_rows = run(False)
    native_report, native_rows = run(True)
    assert not any(
        "native evaluation fallback" in w
        for row in native_rows
        for w in row["plan"]["diagnostics"].get("warnings", [])
    )
    assert native_report.metrics == pytest.approx(py_report.metrics, abs=1e-9)
    assert native_report.num_frames == py_report.num_frames
    assert native_report.duration_s == py_report.duration_s
    assert native_report.day2 == pytest.approx(py_report.day2, abs=1e-9)
    assert len(native_rows) == len(py_rows)
    for py_row, native_row in zip(py_rows, native_rows, strict=True):
        assert native_row["plan"]["selected_id"] == py_row["plan"]["selected_id"]
        assert native_row["plan"]["planning_status"] == py_row["plan"]["planning_status"]
        for py_cand, native_cand in zip(
            py_row["plan"]["candidates"], native_row["plan"]["candidates"], strict=True
        ):
            assert native_cand["valid"] == py_cand["valid"]
            assert native_cand["cost_total"] == pytest.approx(
                py_cand["cost_total"], abs=1e-6
            )
            assert native_cand["min_separation_m"] == pytest.approx(
                py_cand["min_separation_m"], abs=1e-6
            )
            assert native_cand["min_ttc_s"] == pytest.approx(
                py_cand["min_ttc_s"], abs=1e-6
            )

