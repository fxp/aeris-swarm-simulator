from __future__ import annotations

from typing import Dict, List, Optional, Sequence

import numpy as np
import numpy.typing as npt

from .allocation import DistributedAuction
from .autonomy import OnboardAutonomy, SafetyEnvelope
from .avoidance import PredictiveAvoidance
from .communications import CommunicationNetwork
from .models import DroneSpec, Squad, SwarmState, Task, TaskKind, Team
from .index import SpatialIndex
from .llm import LLMDecisionEngine
from .tracking import ConstantVelocityTrack


class SwarmController:
    def __init__(
        self,
        state: SwarmState,
        squads: Sequence[Squad],
        tasks: Sequence[Task],
        homes: npt.NDArray[np.float64],
        specs: Sequence[DroneSpec],
        network: CommunicationNetwork,
        wind_mps: npt.NDArray[np.float64],
        seed: int,
        llm: Optional[LLMDecisionEngine] = None,
        vision=None,
    ) -> None:
        self.state = state
        self.squads = list(squads)
        self.static_tasks = {task.task_id: task for task in tasks}
        self.observed_tasks: Dict[int, Task] = {}
        self.tracks: Dict[int, ConstantVelocityTrack] = {}
        self.homes = homes
        self.specs = specs
        self.network = network
        self.wind_mps = wind_mps
        self.random = np.random.default_rng(seed)
        self.spatial = SpatialIndex()
        self.index_time_s = -1.0
        self.envelope = SafetyEnvelope()
        self.predictive_avoidance = PredictiveAvoidance(specs, self.envelope)
        self.autonomy = [OnboardAutonomy(i, specs[int(state.spec_indices[i])], self.envelope, seed + 101 + i) for i in range(state.count)]
        self.auction = DistributedAuction(specs, network)
        self.squad_by_id = {squad.squad_id: squad for squad in squads}
        self.formation_offsets = self._make_formation_offsets()
        self.last_observation_s = -1.0
        self.last_commands = np.zeros((state.count, 3))
        self.llm = llm
        self.vision = vision

    def _make_formation_offsets(self) -> npt.NDArray[np.float64]:
        offsets = np.zeros((self.state.count, 3))
        for squad in self.squads:
            for local_index, agent_id in enumerate(squad.member_ids):
                angle = local_index * 2.399963229728653
                radius = 3.0 * np.sqrt(local_index)
                offsets[agent_id] = (np.cos(angle) * radius, np.sin(angle) * radius, (local_index % 5 - 2) * 2.5)
        return offsets

    def tasks(self) -> List[Task]:
        active_observations = [task for task in self.observed_tasks.values() if task.expires_at > self.state.time_s]
        return [*self.static_tasks.values(), *active_observations]

    def update_observations(self) -> None:
        self.spatial.rebuild(self.state.positions, self.state.active)
        self.index_time_s = self.state.time_s
        for target_id in [target_id for target_id, track in self.tracks.items() if self.state.time_s - track.timestamp_s > 5.0]:
            self.tracks.pop(target_id, None)
            self.observed_tasks.pop(target_id, None)
        for squad in self.squads:
            if squad.team != Team.BLUE or not self.state.active[squad.leader_id]:
                continue
            if self.vision is not None:
                continue
            spec = self.specs[int(self.state.spec_indices[squad.leader_id])]
            candidates = self.spatial.query(
                self.state.positions,
                squad.leader_id,
                spec.cooperative_sensor_range_m,
                self.state.teams,
                Team.RED,
            )
            if candidates.size == 0:
                continue
            delta = self.state.positions[candidates] - self.state.positions[squad.leader_id]
            distances = np.linalg.norm(delta, axis=1)
            target_id = int(candidates[np.argmin(distances)])
            detection_probability = np.clip(1.0 - float(np.min(distances)) / spec.cooperative_sensor_range_m, 0.05, 0.95)
            if self.random.random() > detection_probability:
                continue
            noise = self.random.normal(0.0, 2.0, 3)
            measurement = self.state.positions[target_id] + noise
            track = self.tracks.get(target_id)
            if track is None:
                track = ConstantVelocityTrack(measurement, self.state.time_s)
                self.tracks[target_id] = track
            else:
                track.update(measurement, self.state.time_s)
            task_id = 10000 + target_id
            previous = self.observed_tasks.get(target_id)
            task = Task(
                task_id=task_id,
                team=Team.BLUE,
                kind=TaskKind.OBSERVE,
                position=track.position,
                radius_m=18.0,
                value=4.0,
                created_at=previous.created_at if previous else self.state.time_s,
                expires_at=self.state.time_s + 2.5,
                velocity=track.velocity,
            )
            self.observed_tasks[target_id] = task
            self.auction.publish_observation(squad, task, self.squads, self.state)
        if self.vision is not None:
            for squad, task in self.vision.update(self.state, self.squads, self.tasks()):
                self.observed_tasks[task.task_id] = task
                self.auction.publish_observation(squad, task, self.squads, self.state)

    def control_step(self) -> npt.NDArray[np.float64]:
        now = self.state.time_s
        if now + 1e-9 - self.last_observation_s >= (0.2 if self.vision is not None else 0.5):
            self.update_observations()
            self.last_observation_s = now
        if self.index_time_s != now:
            self.spatial.rebuild(self.state.positions, self.state.active)
            self.index_time_s = now
        self.auction.run_round(self.tasks(), self.squads, self.state)
        if self.llm is not None:
            self.llm.update(self.state, self.squads, self.tasks(), self.homes, self.auction.known_tasks)
        neighbor_lists = self.spatial.query_all(self.state.positions, 48.0)
        avoidance = self.predictive_avoidance.compute(self.state, neighbor_lists)
        task_by_id = {task.task_id: task for task in self.tasks()}
        for agent_id in range(self.state.count):
            if not self.state.active[agent_id]:
                continue
            squad = self.squad_by_id[int(self.state.squad_ids[agent_id])]
            task = task_by_id.get(squad.task_id) if squad.task_id is not None else None
            neighbor_ids = neighbor_lists[agent_id]
            command = self.autonomy[agent_id].decide(
                self.state,
                task,
                neighbor_ids,
                self.formation_offsets[agent_id],
                self.homes[agent_id],
                self.wind_mps,
                avoidance[agent_id],
                self.llm.command_for(agent_id) if self.llm is not None else None,
            )
            self.last_commands[agent_id] = command.velocity_mps
            self.state.modes[agent_id] = command.mode
            self.state.task_ids[agent_id] = command.task_id if command.task_id is not None else -1
        self.last_commands[~self.state.active] = 0.0
        return self.last_commands.copy()
