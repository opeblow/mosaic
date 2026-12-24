"""Deterministic 2D simulation engine producing ground truth only."""

from __future__ import annotations

import math

from mosaic_common import SeededRNG, SimulationClock
from mosaic_common.config import AgentConfig, ScenarioConfig
from mosaic_common.geometry import obb_overlap, swept_obb_overlap
from mosaic_common.types import (
    ControlCommand,
    GroundTruthObject,
    GroundTruthState,
    ObjectClass,
    ObjectShape,
    Pose2D,
    SimEvent,
    VehicleState,
    Velocity2D,
)

from mosaic_sim.dynamics import bicycle_step, scripted_speed_update
from mosaic_sim.environment import RoadEnvironment


class SimulationEngine:
    """Ground-truth owner. Never passed to perception/tracking/prediction/planning.

    Sensor models may consume `get_state()`; evaluation may consume recorded logs.
    """

    def __init__(self, config: ScenarioConfig) -> None:
        self.config = config
        self.clock = SimulationClock(config.dt_s, config.duration_s)
        self.rng = SeededRNG(config.seed)
        self.environment = RoadEnvironment(config.map)
        self._ego: VehicleState
        self._agents: list[AgentConfig]
        self._agent_states: dict[str, tuple[VehicleState, float]] = {}
        self._events: list[SimEvent] = []
        self.reset(config)

    def reset(self, config: ScenarioConfig | None = None) -> GroundTruthState:
        if config is not None:
            self.config = config
        cfg = self.config
        self.clock = SimulationClock(cfg.dt_s, cfg.duration_s)
        self.rng = SeededRNG(cfg.seed)
        self.environment = RoadEnvironment(cfg.map)
        self._ego_shape = (cfg.ego.length_m, cfg.ego.width_m)
        self._ego = VehicleState(
            pose=Pose2D(
                x_m=cfg.ego.start.x_m,
                y_m=cfg.ego.start.y_m,
                yaw_rad=cfg.ego.start.yaw_rad,
            ),
            speed_m_s=cfg.ego.start.speed_m_s,
        )
        self._agents = list(cfg.agents)
        self._agent_states = {}
        for agent in self._agents:
            state = VehicleState(
                pose=Pose2D(
                    x_m=agent.start.x_m,
                    y_m=agent.start.y_m,
                    yaw_rad=agent.start.yaw_rad,
                ),
                speed_m_s=agent.start.speed_m_s,
            )
            self._agent_states[agent.id] = (state, agent.start.speed_m_s)
        self._events = []
        return self.get_state()

    def get_state(self) -> GroundTruthState:
        objects = [
            GroundTruthObject(
                id=agent.id,
                object_class=(
                    ObjectClass.PEDESTRIAN if agent.type == "pedestrian" else ObjectClass.VEHICLE
                ),
                pose=self._agent_states[agent.id][0].pose.model_copy(),
                velocity=Velocity2D(
                    vx_m_s=self._agent_states[agent.id][0].speed_m_s
                    * math.cos(self._agent_states[agent.id][0].pose.yaw_rad),
                    vy_m_s=self._agent_states[agent.id][0].speed_m_s
                    * math.sin(self._agent_states[agent.id][0].pose.yaw_rad),
                ),
                speed_m_s=self._agent_states[agent.id][0].speed_m_s,
                shape=ObjectShape(length_m=agent.length_m, width_m=agent.width_m),
                visible=True,
                behavior=agent.behavior,
            )
            for agent in self._agents
        ]
        return GroundTruthState(
            run_id=f"run_{self.config.scenario_id}_{self.config.seed}",
            frame_id=self.clock.frame_id,
            timestamp_s=self.clock.time_s,
            ego=self._ego.model_copy(),
            objects=objects,
            events=list(self._events),
        )

    def step(self, command: ControlCommand, dt_s: float | None = None) -> GroundTruthState:
        dt = self.config.dt_s if dt_s is None else dt_s
        timestamp_s = self.clock.time_s + dt
        self._events = []
        prev_ego_pose = self._ego.pose.model_copy()
        prev_agent_poses = {aid: st[0].pose.model_copy() for aid, st in self._agent_states.items()}

        self._ego = bicycle_step(
            self._ego,
            command.accel_m_s2,
            command.steer_rad,
            dt,
            wheelbase_m=self.config.ego.wheelbase_m,
            max_accel_m_s2=self.config.ego.max_accel_m_s2,
            max_decel_m_s2=self.config.ego.max_decel_m_s2,
            max_speed_m_s=self.config.ego.max_speed_m_s,
            max_steer_rad=self.config.ego.max_steer_rad,
        )

        for agent in self._agents:
            state, target_speed = self._agent_states[agent.id]
            speed = state.speed_m_s
            for script_step in agent.script:
                if timestamp_s >= script_step.at_s:
                    speed = scripted_speed_update(
                        speed,
                        script_step.at_s,
                        timestamp_s,
                        dt,
                        script_step.action,
                        script_step.speed_m_s,
                        script_step.accel_m_s2,
                    )
                    target_speed = speed
            speed = max(0.0, speed)
            yaw = state.pose.yaw_rad
            new_state = VehicleState(
                pose=Pose2D(
                    x_m=state.pose.x_m + speed * math.cos(yaw) * dt,
                    y_m=state.pose.y_m + speed * math.sin(yaw) * dt,
                    yaw_rad=yaw,
                ),
                speed_m_s=speed,
                accel_m_s2=(speed - state.speed_m_s) / dt,
            )
            self._agent_states[agent.id] = (new_state, target_speed)

        for agent in self._agents:
            obj_state = self._agent_states[agent.id][0]
            prev_obj_pose = prev_agent_poses[agent.id]
            ego_l, ego_w = self._ego_shape
            overlap = obb_overlap(
                self._ego.pose.x_m,
                self._ego.pose.y_m,
                self._ego.pose.yaw_rad,
                ego_l,
                ego_w,
                obj_state.pose.x_m,
                obj_state.pose.y_m,
                obj_state.pose.yaw_rad,
                agent.length_m,
                agent.width_m,
            )
            swept = False
            if not overlap:
                swept = swept_obb_overlap(
                    (prev_ego_pose.x_m, prev_ego_pose.y_m, prev_ego_pose.yaw_rad),
                    (self._ego.pose.x_m, self._ego.pose.y_m, self._ego.pose.yaw_rad),
                    self._ego_shape,
                    (prev_obj_pose.x_m, prev_obj_pose.y_m, prev_obj_pose.yaw_rad),
                    (obj_state.pose.x_m, obj_state.pose.y_m, obj_state.pose.yaw_rad),
                    (agent.length_m, agent.width_m),
                    samples=12,
                )
            if overlap or swept:
                mode = "swept" if swept and not overlap else "overlap"
                self._events.append(
                    SimEvent(
                        type="collision_aabb",
                        timestamp_s=timestamp_s,
                        detail=f"ego geometry collision with {agent.id} ({mode})",
                    )
                )
        self.clock.tick()
        state = self.get_state()
        return GroundTruthState(
            run_id=state.run_id,
            frame_id=state.frame_id,
            timestamp_s=state.timestamp_s,
            ego=state.ego,
            objects=state.objects,
            events=list(self._events),
        )
