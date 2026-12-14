from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Tuple

import numpy as np
import yaml

from .communications import CommunicationNetwork
from .controller import SwarmController
from .dynamics import RigidBodyDynamics
from .models import DroneSpec, FlightMode, Squad, SwarmState, Task, TaskKind, Team
from .physics_checks import PhysicsMonitor


@dataclass(frozen=True)
class ScenarioConfig:
    name: str
    seed: int
    duration_s: float
    time_step_s: float
    control_period_s: float
    red_count: int
    blue_count: int
    squads_per_team: int
    red_airframe: str
    blue_airframe: str
    high_fidelity_per_team: int
    asset_position_m: np.ndarray
    red_home_m: np.ndarray
    blue_home_m: np.ndarray
    wind_mps: np.ndarray
    communication: Dict[str, float]
    nonkinetic_tag: Dict[str, float]

    @classmethod
    def load(cls, path: Path) -> "ScenarioConfig":
        with path.open("r", encoding="utf-8") as stream:
            values = yaml.safe_load(stream)
        for key in ("asset_position_m", "red_home_m", "blue_home_m", "wind_mps"):
            values[key] = np.asarray(values[key], dtype=np.float64)
        return cls(**values)


class Simulation:
    def __init__(self, config: ScenarioConfig, airframes: Dict[str, DroneSpec], llm=None, vision=None) -> None:
        self.config = config
        self.random = np.random.default_rng(config.seed)
        self.specs = [airframes[config.red_airframe], airframes[config.blue_airframe]]
        self.state = SwarmState.allocate(config.red_count + config.blue_count)
        self.squads: List[Squad] = []
        self.homes = np.zeros((self.state.count, 3))
        self.events: List[Dict[str, float | int | str]] = []
        self.tags = 0
        self._tag_timers: Dict[Tuple[int, int], float] = {}
        self._control_accumulator = 0.0
        self._deploy()
        tasks = self._make_tasks()
        network = CommunicationNetwork(
            reliability=config.communication["reliability"],
            base_latency_s=config.communication["base_latency_s"],
            seed=config.seed + 1,
            bitrate_bps=config.communication["bitrate_bps"],
            packet_overhead_bytes=int(config.communication["packet_overhead_bytes"]),
        )
        self.controller = SwarmController(
            self.state,
            self.squads,
            tasks,
            self.homes,
            self.specs,
            network,
            config.wind_mps,
            config.seed + 2,
            llm,
            vision,
        )
        self.llm = llm
        self.vision = vision
        self.dynamics = RigidBodyDynamics(self.specs)
        self.physics = PhysicsMonitor(self.state, self.specs)
        self.last_commands = np.zeros((self.state.count, 3))
        self._previous_modes = self.state.modes.copy()

    def _deploy(self) -> None:
        red_indices = np.arange(self.config.red_count)
        blue_indices = np.arange(self.config.red_count, self.state.count)
        self.state.teams[red_indices] = Team.RED
        self.state.teams[blue_indices] = Team.BLUE
        self.state.spec_indices[red_indices] = 0
        self.state.spec_indices[blue_indices] = 1
        self.state.battery_wh[red_indices] = self.specs[0].battery_wh * self.random.uniform(0.86, 1.0, red_indices.size)
        self.state.battery_wh[blue_indices] = self.specs[1].battery_wh * self.random.uniform(0.86, 1.0, blue_indices.size)
        self.homes[red_indices] = self.config.red_home_m
        self.homes[blue_indices] = self.config.blue_home_m
        self.state.positions[red_indices, 0] = self.config.red_home_m[0] + self.random.uniform(-30, 70, red_indices.size)
        self.state.positions[red_indices, 1] = self.random.uniform(-460, 460, red_indices.size)
        self.state.positions[red_indices, 2] = self.random.uniform(55, 150, red_indices.size)
        angles = self.random.uniform(0, 2 * np.pi, blue_indices.size)
        radii = self.random.uniform(100, 260, blue_indices.size)
        self.state.positions[blue_indices, 0] = self.config.asset_position_m[0] + np.cos(angles) * radii
        self.state.positions[blue_indices, 1] = np.sin(angles) * radii
        self.state.positions[blue_indices, 2] = self.random.uniform(65, 160, blue_indices.size)

        for team, indices in ((Team.RED, red_indices), (Team.BLUE, blue_indices)):
            for team_squad_id, members in enumerate(np.array_split(indices, self.config.squads_per_team)):
                squad_id = team_squad_id + (0 if team == Team.RED else self.config.squads_per_team)
                member_array = members.astype(np.int32)
                self.state.squad_ids[member_array] = squad_id
                self.squads.append(Squad(squad_id, team, member_array, int(member_array[0])))
            external_ids = indices[: self.config.high_fidelity_per_team]
            self.state.external[external_ids] = True

    def _make_tasks(self) -> List[Task]:
        tasks: List[Task] = []
        for index in range(self.config.squads_per_team):
            angle = index * 2.399963229728653
            red_position = self.config.asset_position_m + np.asarray([
                np.cos(angle) * 24.0,
                np.sin(angle) * 48.0,
                (index % 4) * 14.0,
            ])
            tasks.append(Task(index, Team.RED, TaskKind.SURVEY, red_position, 30.0, 3.0, 0.0, self.config.duration_s))
            blue_position = self.config.asset_position_m + np.asarray([
                np.cos(angle) * 175.0,
                np.sin(angle) * 175.0,
                25.0 + (index % 4) * 18.0,
            ])
            tasks.append(Task(100 + index, Team.BLUE, TaskKind.SCREEN, blue_position, 45.0, 2.0, 0.0, self.config.duration_s))
        return tasks

    def _update_tags(self, dt_s: float) -> None:
        active_pairs = set()
        blue_ids = np.flatnonzero((self.state.teams == Team.BLUE) & self.state.active)
        for blue_id in blue_ids:
            if self.vision is not None:
                engagement = self.vision.engagement_for(int(blue_id), self.state)
                if engagement is None:
                    continue
                red_id, _ = engagement
            else:
                task_id = int(self.state.task_ids[blue_id])
                if task_id < 10000:
                    continue
                red_id = task_id - 10000
            if red_id >= self.config.red_count or not self.state.active[red_id]:
                continue
            distance = float(np.linalg.norm(self.state.positions[blue_id] - self.state.positions[red_id]))
            pair = (int(blue_id), red_id)
            active_pairs.add(pair)
            elapsed = self._tag_timers.get(pair, 0.0) + dt_s if distance <= self.config.nonkinetic_tag["radius_m"] else 0.0
            self._tag_timers[pair] = elapsed
            if elapsed >= self.config.nonkinetic_tag["dwell_s"]:
                self.state.modes[red_id] = FlightMode.DISABLED
                self.state.velocities[red_id] = 0.0
                self.tags += 1
                self.events.append({"time_s": round(self.state.time_s, 2), "event": "nonkinetic_tag", "blue_id": int(blue_id), "red_id": red_id})
        for pair in list(self._tag_timers):
            if pair not in active_pairs:
                del self._tag_timers[pair]

    def _record_mode_events(self) -> None:
        changed = self.state.modes != self._previous_modes
        for agent_id in np.flatnonzero(changed & (self.state.modes == FlightMode.COMPLETE)):
            self.events.append({"time_s": round(self.state.time_s, 2), "event": "survey_complete", "agent_id": int(agent_id)})
        for agent_id in np.flatnonzero(changed & (self.state.modes == FlightMode.RETURN)):
            self.events.append({"time_s": round(self.state.time_s, 2), "event": "safety_return", "agent_id": int(agent_id)})
        depleted = self.state.modes == FlightMode.DISABLED
        depleted &= self.state.battery_wh <= 0.0
        for agent_id in np.flatnonzero(changed & depleted):
            self.events.append({"time_s": round(self.state.time_s, 2), "event": "depleted", "agent_id": int(agent_id)})

    def step(self, adapter=None) -> None:
        dt_s = self.config.time_step_s
        self._control_accumulator += dt_s
        if self._control_accumulator + 1e-9 >= self.config.control_period_s:
            self.last_commands = self.controller.control_step()
            self._control_accumulator = 0.0
            control_tick = True
        else:
            control_tick = False
        if adapter is not None:
            adapter.apply(self.state, self.last_commands)
        self.dynamics.step(self.state, self.last_commands, self.config.wind_mps, dt_s)
        self.physics.observe(self.state, self.dynamics, dt_s, control_tick)
        self._record_mode_events()
        self._update_tags(dt_s)
        self._previous_modes[:] = self.state.modes
        if self.llm is not None:
            for event in self.llm.drain_events():
                self.events.append({"time_s": round(self.state.time_s, 2), **event})

    @property
    def finished(self) -> bool:
        red = self.state.teams == Team.RED
        red_pending = red & (self.state.modes != FlightMode.DISABLED) & (self.state.modes != FlightMode.COMPLETE)
        return self.state.time_s >= self.config.duration_s or not np.any(red_pending)

    def summary(self) -> Dict[str, Any]:
        red = self.state.teams == Team.RED
        blue = ~red
        return {
            "scenario": self.config.name,
            "time_s": round(self.state.time_s, 2),
            "red_active": int(np.sum(red & self.state.active)),
            "red_complete": int(np.sum(red & (self.state.modes == FlightMode.COMPLETE))),
            "red_disabled": int(np.sum(red & (self.state.modes == FlightMode.DISABLED))),
            "blue_active": int(np.sum(blue & self.state.active)),
            "nonkinetic_tags": self.tags,
            "red_mean_battery_wh": round(float(np.mean(self.state.battery_wh[red])), 2),
            "blue_mean_battery_wh": round(float(np.mean(self.state.battery_wh[blue])), 2),
            "messages_sent": self.controller.network.sent,
            "messages_delivered": self.controller.network.delivered,
            "messages_dropped": self.controller.network.dropped,
            "bandwidth_dropped": self.controller.network.bandwidth_dropped,
            "link_dropped": self.controller.network.link_dropped,
            "range_dropped": self.controller.network.range_dropped,
            "bytes_queued": self.controller.network.bytes_queued,
            "physics": self.physics.summary(self.state),
            "llm": self.llm.metrics() if self.llm is not None else None,
            "vision": self.vision.metrics() if self.vision is not None else None,
            "external_agents": [
                {
                    "agent_id": int(agent_id),
                    "position_m": self.state.positions[agent_id].round(2).tolist(),
                    "velocity_mps": self.state.velocities[agent_id].round(2).tolist(),
                    "battery_wh": round(float(self.state.battery_wh[agent_id]), 2),
                    "mode": FlightMode(int(self.state.modes[agent_id])).name,
                }
                for agent_id in np.flatnonzero(self.state.external)
            ],
        }

    def close(self) -> None:
        if self.llm is not None:
            self.llm.close()
