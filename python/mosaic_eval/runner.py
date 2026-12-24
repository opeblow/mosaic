"""Headless experiment runner for Day 1 baseline and Day 2 closed-loop autonomy.

GroundTruthState is consumed only by simulation, sensor modelling, and evaluation.
Autonomy modules receive only SensorFrame/DetectionSet/TrackSet/WorldState and
ego odometry derived from applied commands (no other-agent ground truth).
"""

from __future__ import annotations

import json
import math
import platform
import sys
import time
from pathlib import Path
from typing import Any

from mosaic_common import (
    SCHEMA_VERSION,
    ControlCommand,
    DetectionSet,
    EgoOdometry,
    ExperimentReport,
    GroundTruthState,
    HealthStatus,
    JsonlLogger,
    Pose2D,
    SeededRNG,
    SensorFrame,
    Timer,
)
from mosaic_common.config import ScenarioConfig
from mosaic_common.errors import GroundTruthIsolationError
from mosaic_control import VehicleController
from mosaic_fusion import HeterogeneousFusionBaseline
from mosaic_perception import DetectionPipeline
from mosaic_planning import TrajectoryPlanner
from mosaic_prediction import PredictionEngine, PredictionEvaluator
from mosaic_risk import DecisionStateMachine, RiskAssessor
from mosaic_safety import SafetyMonitor
from mosaic_sim import SensorSuite, SimulationEngine
from mosaic_tracking import MultiObjectTracker
from mosaic_world_model import WorldModel

from mosaic_eval.metrics import EvalAccumulator


def assert_no_ground_truth(value: Any, module: str) -> None:
    """Runtime guard enforcing the ground-truth isolation boundary."""
    if isinstance(value, GroundTruthState):
        raise GroundTruthIsolationError(f"GroundTruthState passed into {module}")
    if isinstance(value, (list, tuple)):
        for item in value:
            assert_no_ground_truth(item, module)
    if isinstance(value, dict):
        for item in value.values():
            assert_no_ground_truth(item, module)


class VerticalSliceRunner:
    def __init__(
        self,
        config: ScenarioConfig,
        out_dir: str | Path,
        native_mode: str = "auto",
    ) -> None:
        if native_mode not in ("auto", "native", "python"):
            raise ValueError(f"unsupported native mode: {native_mode}")
        self.native_mode = native_mode
        self.config = config
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.run_id = f"run_{config.scenario_id}_{config.seed}"
        self.sim = SimulationEngine(config)
        self.sensor_rng = SeededRNG(config.seed)
        self.sensor_suite = SensorSuite(
            config.sensors, self.sensor_rng, self.sim.environment.obstacles
        )
        self.perception = DetectionPipeline()
        self.fusion = HeterogeneousFusionBaseline()
        self.tracker = MultiObjectTracker(run_id=self.run_id)
        self.eval = EvalAccumulator(
            ego_dims=(config.ego.length_m, config.ego.width_m)
        )
        self._frame_rows: list[dict[str, Any]] = []
        self._track_rows: list[dict[str, Any]] = []
        self._runtime_rows: list[dict[str, Any]] = []
        self._prediction_rows: list[dict[str, Any]] = []
        self._decision_rows: list[dict[str, Any]] = []
        self._safety_rows: list[dict[str, Any]] = []

        lane_centers = self.sim.environment.lane_centers_y_m
        self.world_model = WorldModel(
            run_id=self.run_id,
            config=config.memory,
            memory_enabled=config.memory_enabled,
            static_obstacles=self.sim.environment.obstacles,
        )
        self.predictor = PredictionEngine(lane_centers_y_m=lane_centers)
        ego_dims = (config.ego.length_m, config.ego.width_m)
        self.risk_assessor = RiskAssessor(ego_dims=ego_dims)
        self.decision_machine = DecisionStateMachine(
            desired_speed_m_s=config.autonomy.desired_speed_m_s
        )
        self.planner = TrajectoryPlanner(
            lane_centers_y_m=lane_centers,
            ego_dims=ego_dims,
            emergency_decel_m_s2=config.safety.emergency_decel_m_s2,
            use_native={"auto": None, "native": True, "python": False}[native_mode],
        )
        self.controller = VehicleController(
            config=config.control, wheelbase_m=config.ego.wheelbase_m
        )
        self.safety_monitor = SafetyMonitor(config.safety, ego_dims=ego_dims)
        self.prediction_eval = PredictionEvaluator()
        self._last_command = ControlCommand(
            run_id=self.run_id,
            frame_id=0,
            timestamp_s=0.0,
            accel_m_s2=0.0,
            steer_rad=0.0,
            source="open_loop",
        )
        self._ego_odom = self._ego_odometry_from_config()
        self._safety_interventions = 0
        self._false_brake_count = 0
        self._route_completed = False

    def _ego_odometry_from_config(self) -> EgoOdometry:
        start = self.config.ego.start
        return EgoOdometry(
            run_id=self.run_id,
            frame_id=0,
            timestamp_s=0.0,
            pose=Pose2D(x_m=start.x_m, y_m=start.y_m, yaw_rad=start.yaw_rad),
            speed_m_s=start.speed_m_s,
            accel_m_s2=0.0,
            steer_rad=0.0,
        )

    @staticmethod
    def _strip_latency(diag: dict[str, Any] | None) -> dict[str, Any] | None:
        if diag is None:
            return None
        return {k: v for k, v in diag.items() if k != "latency_ms"}

    def _update_ego_odometry(self, command: ControlCommand, dt_s: float) -> EgoOdometry:
        # Proprioceptive ego estimate from applied command; no other-agent ground truth.
        from mosaic_common import VehicleState
        from mosaic_sim.dynamics import bicycle_step

        ego_state = VehicleState(
            pose=self._ego_odom.pose.model_copy(),
            speed_m_s=self._ego_odom.speed_m_s,
            accel_m_s2=self._ego_odom.accel_m_s2,
            steer_rad=self._ego_odom.steer_rad,
        )
        stepped = bicycle_step(
            ego_state,
            command.accel_m_s2,
            command.steer_rad,
            dt_s,
            wheelbase_m=self.config.ego.wheelbase_m,
            max_accel_m_s2=self.config.ego.max_accel_m_s2,
            max_decel_m_s2=self.config.ego.max_decel_m_s2,
            max_speed_m_s=self.config.ego.max_speed_m_s,
            max_steer_rad=self.config.ego.max_steer_rad,
        )
        self._ego_odom = EgoOdometry(
            run_id=command.run_id,
            frame_id=self.sim.clock.frame_id,
            timestamp_s=self.sim.clock.time_s,
            pose=stepped.pose,
            speed_m_s=stepped.speed_m_s,
            accel_m_s2=stepped.accel_m_s2,
            steer_rad=stepped.steer_rad,
        )
        return self._ego_odom

    def _sensor_health(self, sensor_frames: list[SensorFrame]) -> HealthStatus:
        if not sensor_frames:
            return HealthStatus.FAILED
        statuses = []
        for frame in sensor_frames:
            if frame.diagnostics is None:
                statuses.append(HealthStatus.OK)
            else:
                statuses.append(frame.diagnostics.health)
        if any(s == HealthStatus.FAILED for s in statuses):
            return HealthStatus.FAILED
        if any(s == HealthStatus.DEGRADED for s in statuses) or any(
            f.degraded for f in sensor_frames
        ):
            return HealthStatus.DEGRADED
        return HealthStatus.OK

    def _autonomy_step(
        self, sensor_frames: list[SensorFrame], dt_s: float
    ) -> DetectionSet:
        assert_no_ground_truth(sensor_frames, "perception")
        raw_detections = self.perception.process(sensor_frames)
        assert_no_ground_truth(raw_detections, "fusion")
        detections = self.fusion.fuse(raw_detections)
        assert_no_ground_truth(detections, "tracking")
        tracks = self.tracker.update(detections, dt_s)
        track_dump = tracks.model_dump(mode="json")
        track_dump["diagnostics"] = self._strip_latency(track_dump["diagnostics"])
        self._track_rows.append(track_dump)
        return detections

    def _process_frame(self, gt: GroundTruthState, dt_s: float, tick_time_ms: float) -> None:
        with Timer() as sensor_timer:
            sensor_frames = self.sensor_suite.observe(gt)
        with Timer() as autonomy_timer:
            detections = self._autonomy_step(sensor_frames, dt_s)
        tracks = self.tracker.get_tracks()
        assert tracks is not None
        self.eval.update(gt, tracks, tick_time_ms)

        world = None
        prediction_set = None
        risk = None
        decision = None
        plan = None
        proposed_cmd = self._last_command
        safety_verdict = None
        diag = tracks.diagnostics

        if self.config.autonomy.mode == "closed_loop":
            assert_no_ground_truth(tracks, "world_model")
            assert_no_ground_truth(self._ego_odom, "world_model")
            with Timer() as world_timer:
                world = self.world_model.update(tracks, sensor_frames, self._ego_odom, dt_s)
            assert_no_ground_truth(world, "prediction")
            with Timer() as pred_timer:
                prediction_set = self.predictor.predict(world, self.config.autonomy)
            sensor_health = self._sensor_health(sensor_frames)
            with Timer() as risk_timer:
                risk = self.risk_assessor.assess(
                    world, prediction_set, self.config.risk, sensor_health
                )
            with Timer() as decision_timer:
                world_stale = (
                    world.timestamp_s - world.ego.timestamp_s
                ) > self.config.safety.max_stale_s
                decision = self.decision_machine.step(
                    risk, self.config.autonomy.desired_speed_m_s, self.config.risk, world_stale
                )
            with Timer() as plan_timer:
                plan = self.planner.plan(world, prediction_set, decision)
            with Timer() as control_timer:
                proposed_cmd, control_diag = self.controller.compute(
                    self._ego_odom,
                    decision,
                    plan,
                    self.config.dt_s,
                    self.run_id,
                    self.sim.clock.frame_id,
                    self.sim.clock.time_s,
                )
            if self.config.autonomy.safety_monitor_enabled:
                safety_verdict = self.safety_monitor.evaluate(
                    proposed=proposed_cmd,
                    plan=plan,
                    risk=risk,
                    world=world,
                    sensor_health=sensor_health,
                    ego=self._ego_odom,
                )
                command = safety_verdict.command
                if command.source == "fallback" or not safety_verdict.approved:
                    self._safety_interventions += 1
                    # false brake: emergency/degraded brake while no close risk object
                    if (
                        command.accel_m_s2 < -1.0
                        and risk.min_ttc_s > 5.0
                        and risk.min_separation_m > 10.0
                    ):
                        self._false_brake_count += 1
            else:
                command = proposed_cmd
            self._last_command = command

            # log day2 artifacts
            prediction_dump = prediction_set.model_dump(mode="json")
            prediction_dump["diagnostics"] = self._strip_latency(
                prediction_dump.get("diagnostics")
            )
            self._prediction_rows.append(prediction_dump)
            self._decision_rows.append(decision.model_dump(mode="json"))
            if safety_verdict is not None:
                self._safety_rows.append(safety_verdict.model_dump(mode="json"))

            world_dump = world.model_dump(mode="json")
            world_dump["diagnostics"] = self._strip_latency(world_dump.get("diagnostics"))
            plan_dump = plan.model_dump(mode="json")
            plan_dump["diagnostics"] = self._strip_latency(plan_dump.get("diagnostics"))
            risk_dump = risk.model_dump(mode="json")
            risk_dump["diagnostics"] = self._strip_latency(risk_dump.get("diagnostics"))
            decision_dump = decision.model_dump(mode="json")
            decision_dump["diagnostics"] = self._strip_latency(decision_dump.get("diagnostics"))
            proposed_dump = proposed_cmd.model_dump(mode="json")
            applied_dump = command.model_dump(mode="json")
            safety_dump = (
                safety_verdict.model_dump(mode="json") if safety_verdict is not None else None
            )
            if safety_dump is not None:
                safety_dump["diagnostics"] = self._strip_latency(safety_dump.get("diagnostics"))
            control_dump = control_diag.model_dump(mode="json")
            control_dump = self._strip_latency(control_dump)
            timing_extras = {
                "world_model": world_timer.elapsed_ms,
                "prediction": pred_timer.elapsed_ms,
                "risk": risk_timer.elapsed_ms,
                "decision": decision_timer.elapsed_ms,
                "planning": plan_timer.elapsed_ms,
                "control": control_timer.elapsed_ms,
            }
        else:
            timing_extras = {}
            world_dump = None
            risk_dump = None
            decision_dump = None
            plan_dump = None
            proposed_dump = self._last_command.model_dump(mode="json")
            applied_dump = self._last_command.model_dump(mode="json")
            safety_dump = None
            control_dump = None

        row = {
            "frame_id": gt.frame_id,
            "timestamp_s": gt.timestamp_s,
            "ego_gt": gt.ego.model_dump(mode="json"),
            "ego_odometry": self._ego_odom.model_dump(mode="json"),
            "gt_object_count": len(gt.objects),
            "gt_objects": [o.model_dump(mode="json") for o in gt.objects],
            "sensor_frames": [
                {
                    **f.model_dump(mode="json"),
                    "diagnostics": self._strip_latency(
                        f.diagnostics.model_dump(mode="json") if f.diagnostics else None
                    ),
                }
                for f in sensor_frames
            ],
            "detection_count": len(detections.detections),
            "fusion_diagnostics": self._strip_latency(
                detections.diagnostics.model_dump(mode="json")
                if detections.diagnostics
                else None
            ),
            "track_count": len(tracks.tracks),
            "tracks": [t.model_dump(mode="json") for t in tracks.tracks],
            "tracker_diagnostics": (
                self._strip_latency(diag.model_dump(mode="json")) if diag else None
            ),
            "world_state": world_dump,
            "predictions": prediction_dump if prediction_set else None,
            "risk": risk_dump,
            "decision": decision_dump,
            "plan": plan_dump,
            "proposed_command": proposed_dump,
            "applied_command": applied_dump,
            "safety_verdict": safety_dump,
            "control_diagnostics": control_dump,
            "events": [e.model_dump(mode="json") for e in gt.events],
        }
        self._frame_rows.append(row)
        self._runtime_rows.append(
            {
                "frame_id": gt.frame_id,
                "timestamp_s": gt.timestamp_s,
                "timings_ms": {
                    "total": tick_time_ms,
                    "sensors": sensor_timer.elapsed_ms,
                    "perception_tracking": autonomy_timer.elapsed_ms,
                    **timing_extras,
                },
                "diagnostics_latency_ms": {
                    "sensors": {
                        f.sensor_id: (f.diagnostics.latency_ms if f.diagnostics else 0.0)
                        for f in sensor_frames
                    },
                    "fusion": detections.diagnostics.latency_ms if detections.diagnostics else 0.0,
                    "tracker": diag.latency_ms if diag else 0.0,
                },
            }
        )

        # route completion
        goal = self.config.ego.goal
        goal_x = float(goal.get("x_m", float("inf")))
        if goal.get("type") == "reach_x" and gt.ego.pose.x_m >= goal_x:
            self._route_completed = True

    def run(self) -> ExperimentReport:
        with Timer() as t0:
            gt = self.sim.get_state()
            self._update_ego_odometry(self._last_command, dt_s=0.0)
            self._process_frame(gt, dt_s=0.0, tick_time_ms=0.0)
            while not self.sim.clock.done:
                tick_start = time.perf_counter()
                if self.config.autonomy.mode == "closed_loop":
                    command = ControlCommand(
                        run_id=self.run_id,
                        frame_id=self.sim.clock.frame_id,
                        timestamp_s=self.sim.clock.time_s + self.config.dt_s,
                        accel_m_s2=self._last_command.accel_m_s2,
                        steer_rad=self._last_command.steer_rad,
                        source=self._last_command.source,
                    )
                else:
                    command = ControlCommand(
                        run_id=self.run_id,
                        frame_id=self.sim.clock.frame_id,
                        timestamp_s=self.sim.clock.time_s + self.config.dt_s,
                        accel_m_s2=0.0,
                        steer_rad=0.0,
                        source="open_loop",
                    )
                gt = self.sim.step(command)
                self._update_ego_odometry(command, dt_s=self.config.dt_s)
                self._process_frame(gt, dt_s=self.config.dt_s, tick_time_ms=0.0)
                tick_ms = (time.perf_counter() - tick_start) * 1000.0
                self._runtime_rows[-1]["timings_ms"]["total"] = tick_ms
                self.eval.tick_times_ms[-1] = tick_ms
        total_wall_ms = t0.elapsed_ms

        with JsonlLogger(self.out_dir / "run_log.jsonl") as log:
            log.write_all(self._frame_rows)
        with JsonlLogger(self.out_dir / "tracks.jsonl") as log:
            log.write_all(self._track_rows)
        with JsonlLogger(self.out_dir / "runtime_log.jsonl") as log:
            log.write_all(self._runtime_rows)
        if self._prediction_rows:
            with JsonlLogger(self.out_dir / "predictions.jsonl") as log:
                log.write_all(self._prediction_rows)
        if self._decision_rows:
            with JsonlLogger(self.out_dir / "decisions.jsonl") as log:
                log.write_all(self._decision_rows)
        if self._safety_rows:
            with JsonlLogger(self.out_dir / "safety.jsonl") as log:
                log.write_all(self._safety_rows)

        metrics = self.eval.summary()
        runtime = self.eval.runtime_summary()
        metrics.update(self._day2_metrics())
        num_frames = len(self._frame_rows)
        metadata = {
            "run_id": self.run_id,
            "scenario_id": self.config.scenario_id,
            "scenario_name": self.config.name,
            "seed": self.config.seed,
            "config_hash": self.config.config_hash(),
            "schema_version": SCHEMA_VERSION,
            "python_version": sys.version.split()[0],
            "platform": platform.platform(),
            "mode": "headless_local",
            "autonomy_mode": self.config.autonomy.mode,
            "pipeline": (
                "simulation->sensors->perception->fusion->tracking->evaluation"
                if self.config.autonomy.mode == "open_loop"
                else (
                    "simulation->sensors->perception->fusion->tracking->world_model->"
                    "prediction->risk->decision->planning->control->safety->simulation"
                )
            ),
            "controller": (
                "open_loop_zero_command"
                if self.config.autonomy.mode == "open_loop"
                else "pid_pure_pursuit_with_safety_monitor"
            ),
            "memory_enabled": self.config.memory_enabled,
            "prediction_model": self.config.autonomy.prediction_model,
            "safety_monitor_enabled": self.config.autonomy.safety_monitor_enabled,
            "collision_semantics": "obb_swept_v2",
            "ego_dimensions_m": {
                "length_m": self.config.ego.length_m,
                "width_m": self.config.ego.width_m,
            },
            "sensors": [s.id for s in self.config.sensors],
            "wall_time_ms": total_wall_ms,
            "execution_provenance": self.planner.execution_provenance,
        }
        (self.out_dir / "metadata.json").write_text(
            json.dumps(metadata, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )

        warnings: list[str] = []
        for row in self._frame_rows:
            for sf in row["sensor_frames"]:
                d = sf.get("diagnostics")
                if d and d.get("warnings"):
                    warnings.extend(d["warnings"])
            td = row.get("tracker_diagnostics")
            if td and td.get("warnings"):
                warnings.extend(td["warnings"])

        report = ExperimentReport(
            run_id=self.run_id,
            scenario_id=self.config.scenario_id,
            seed=self.config.seed,
            config_hash=metadata["config_hash"],
            num_frames=num_frames,
            duration_s=self.config.duration_s,
            metrics=metrics,
            diagnostics={
                "warnings": sorted(set(warnings)),
                "runtime": {**runtime, "wall_time_ms": total_wall_ms},
                "sensor_configs": [s.model_dump(mode="json") for s in self.config.sensors],
            },
            metadata=metadata,
            day2={
                "autonomy_mode": self.config.autonomy.mode,
                "memory_enabled": self.config.memory_enabled,
                "safety_monitor_enabled": self.config.autonomy.safety_monitor_enabled,
                "prediction_model": self.config.autonomy.prediction_model,
            },
        )
        (self.out_dir / "report.json").write_text(
            json.dumps(report.model_dump(mode="json"), indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        self._write_report_md(report)
        return report

    def _day2_metrics(self) -> dict[str, float]:
        # world-model memory metrics
        stale_objects = 0
        occluded_frames = 0
        reacquisitions = 0
        false_persistence = 0
        for row in self._frame_rows:
            ws = row.get("world_state")
            if not ws:
                continue
            for obj in ws.get("objects", []):
                if obj.get("status") == "occluded":
                    occluded_frames += 1
                if obj.get("freshness_s", 0.0) > 0.0:
                    stale_objects += 1
            for tr in ws.get("transitions", []):
                if tr.get("reason") == "reacquired_after_occlusion":
                    reacquisitions += 1
            # false persistence: remembered object far from any GT object for long
            gt = {(o["id"], o["pose"]["x_m"], o["pose"]["y_m"]) for o in row.get("gt_objects", [])}
            for obj in ws.get("objects", []):
                if obj.get("information_source") != "memory":
                    continue
                ox, oy = obj["state_mean"][0], obj["state_mean"][1]
                if gt and min(math.hypot(ox - gx, oy - gy) for _, gx, gy in gt) > 6.0:
                    false_persistence += 1

        pred_metrics = self.prediction_eval.evaluate(self._frame_rows, self._prediction_rows)

        min_ttc = float("inf")
        min_sep = float("inf")
        near_misses = 0
        for row in self._frame_rows:
            risk = row.get("risk")
            if not risk:
                continue
            min_ttc = min(min_ttc, float(risk.get("min_ttc_s", float("inf"))))
            min_sep = min(min_sep, float(risk.get("min_separation_m", float("inf"))))
            has_collision = any(
                e.get("type") in ("collision_proxy", "collision_aabb")
                for e in row.get("events", [])
            )
            if not has_collision:
                near_misses += int(risk.get("near_miss_count", 0))

        route = 1.0 if self._route_completed else 0.0
        if not self._frame_rows:
            route = 0.0
        # if no explicit goal reach, use progress proxy
        goal = self.config.ego.goal
        if goal.get("type") == "reach_x" and self._frame_rows:
            end_x = float(self._frame_rows[-1]["ego_gt"]["pose"]["x_m"])
            route = min(1.0, max(0.0, end_x / max(float(goal.get("x_m", 1.0)), 1e-6)))

        min_pred_sep = min_sep if math.isfinite(min_sep) else 999.0
        min_center_dist = self.eval.min_ego_gt_distance_m
        out = {
            "min_ttc_s": min_ttc if math.isfinite(min_ttc) else 999.0,
            # Backward-compatible key: predicted minimum separation from risk assessment.
            "min_separation_m": min_pred_sep,
            "min_predicted_separation_m": min_pred_sep,
            "min_center_distance_m": min_center_dist if math.isfinite(min_center_dist) else 999.0,
            "near_miss_count": float(near_misses),
            "safety_interventions": float(self._safety_interventions),
            "false_brake_count": float(self._false_brake_count),
            "route_completion": route,
            "memory_occluded_frames": float(occluded_frames),
            "memory_reacquisitions": float(reacquisitions),
            "memory_false_persistence_frames": float(false_persistence),
            "memory_stale_object_frames": float(stale_objects),
        }
        out.update(pred_metrics)
        return out

    def _write_report_md(self, report: ExperimentReport) -> None:
        lines = [
            f"# MOSAIC Experiment Report: {report.scenario_id}",
            "",
            f"- Run ID: `{report.run_id}`",
            f"- Seed: `{report.seed}`",
            f"- Config hash: `{report.config_hash}`",
            f"- Frames: `{report.num_frames}` / duration `{report.duration_s}s`",
            f"- Autonomy mode: `{report.metadata.get('autonomy_mode', 'open_loop')}`",
            f"- Memory enabled: `{report.metadata.get('memory_enabled', False)}`",
            "",
            "## Metrics",
            "",
            "| Metric | Value |",
            "|---|---:|",
        ]
        for key, value in sorted(report.metrics.items()):
            lines.append(f"| {key} | {value:.4f} |")
        lines.extend(["", "## Runtime (CPU wall-clock)", "", "| Metric | Value |", "|---|---:|"])
        for key, value in sorted(report.diagnostics.get("runtime", {}).items()):
            lines.append(f"| {key} | {value:.4f} |")
        mode = report.metadata.get("autonomy_mode", "open_loop")
        scope = (
            "Day 1 open-loop baseline (no planner/controller/safety/world model active)."
            if mode == "open_loop"
            else (
                "Day 2 closed-loop stack active (world model, memory, prediction, risk, "
                "decision, planning, control, safety monitor)."
            )
        )
        lines.extend(
            [
                "",
                "## Scope",
                "",
                scope,
                "Simulation-only results; these do not establish real-world vehicle safety.",
                "",
            ]
        )
        (self.out_dir / "report.md").write_text("\n".join(lines), encoding="utf-8")
