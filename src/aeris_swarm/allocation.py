from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Sequence

import numpy as np

from .communications import CommunicationNetwork
from .models import DroneSpec, Squad, SwarmState, Task, TaskKind


@dataclass(frozen=True)
class Bid:
    task_id: int
    squad_id: int
    score: float
    created_at_s: float


class DistributedAuction:
    def __init__(self, specs: Sequence[DroneSpec], network: CommunicationNetwork) -> None:
        self.specs = specs
        self.network = network
        self.winners: Dict[int, Dict[int, Bid]] = {}
        self.known_tasks: Dict[int, Dict[int, Task]] = {}
        self.round = 0

    def _score(self, squad: Squad, task: Task, state: SwarmState) -> float:
        spec = self.specs[int(state.spec_indices[squad.leader_id])]
        distance = float(np.linalg.norm(state.positions[squad.leader_id] - task.position))
        travel_time_s = distance / (spec.max_horizontal_speed_mps * 0.65)
        energy_wh = spec.nominal_cruise_power_w * travel_time_s / 3600.0
        battery_fraction = state.battery_wh[squad.leader_id] / spec.battery_wh
        age_penalty = max(0.0, state.time_s - task.created_at) * 0.02
        return task.value - travel_time_s * 0.08 - energy_wh * 0.15 - age_penalty + battery_fraction

    def _accept(self, squad_id: int, bid: Bid) -> None:
        local = self.winners.setdefault(squad_id, {})
        incumbent = local.get(bid.task_id)
        candidate_key = (bid.score, -bid.squad_id, -bid.created_at_s)
        incumbent_key = (incumbent.score, -incumbent.squad_id, -incumbent.created_at_s) if incumbent else None
        if incumbent is None or candidate_key > incumbent_key:
            local[bid.task_id] = bid

    def publish_observation(self, source: Squad, task: Task, squads: Sequence[Squad], state: SwarmState) -> None:
        self.known_tasks.setdefault(source.squad_id, {})[task.task_id] = task
        radio_range = self.specs[int(state.spec_indices[source.leader_id])].radio_range_m
        for peer in squads:
            if peer.team != source.team or peer.squad_id == source.squad_id:
                continue
            distance = float(np.linalg.norm(state.positions[source.leader_id] - state.positions[peer.leader_id]))
            self.network.send(source.squad_id, peer.squad_id, distance, radio_range, task, state.time_s)

    def _receive(self, squad: Squad, state: SwarmState) -> None:
        for message in self.network.receive(squad.squad_id, state.time_s):
            if isinstance(message, Bid):
                self._accept(squad.squad_id, message)
            elif isinstance(message, Task):
                self.known_tasks.setdefault(squad.squad_id, {})[message.task_id] = message

    def run_round(self, tasks: Sequence[Task], squads: Sequence[Squad], state: SwarmState) -> None:
        self.round += 1
        for squad in squads:
            self._receive(squad, state)
            known_tasks = self.known_tasks.setdefault(squad.squad_id, {})
            for task_id in [task_id for task_id, task in known_tasks.items() if task.expires_at <= state.time_s]:
                del known_tasks[task_id]
            local = self.winners.setdefault(squad.squad_id, {})
            for task_id in [task_id for task_id in local if task_id >= 10000 and task_id not in known_tasks]:
                del local[task_id]
        for squad in squads:
            local = self.winners.setdefault(squad.squad_id, {})
            known_tasks = self.known_tasks.setdefault(squad.squad_id, {})
            if self.round % 5 == 2:
                reports = sorted(known_tasks.values(), key=lambda task: task.created_at, reverse=True)[:2]
                for report in reports:
                    self.publish_observation(squad, report, squads, state)
            candidates = [
                task for task in tasks
                if task.team == squad.team
                and task.expires_at > state.time_s
                and (task.kind != TaskKind.OBSERVE or task.task_id in known_tasks)
                and (task.task_id not in local or local[task.task_id].squad_id == squad.squad_id)
            ]
            if not candidates:
                squad.task_id = None
                continue
            scored = [(self._score(squad, task, state), task) for task in candidates]
            score, selected = max(scored, key=lambda item: item[0])
            bid = Bid(selected.task_id, squad.squad_id, score, state.time_s)
            self._accept(squad.squad_id, bid)
            announcements = list(self.winners[squad.squad_id].values()) if self.round % 5 == 0 else [bid]
            for peer in squads:
                if peer.team != squad.team or peer.squad_id == squad.squad_id:
                    continue
                distance = float(np.linalg.norm(state.positions[squad.leader_id] - state.positions[peer.leader_id]))
                radio_range = self.specs[int(state.spec_indices[squad.leader_id])].radio_range_m
                for announcement in announcements:
                    self.network.send(squad.squad_id, peer.squad_id, distance, radio_range, announcement, state.time_s)

        for squad in squads:
            self._receive(squad, state)
            local = self.winners.setdefault(squad.squad_id, {})
            owned = [bid for bid in local.values() if bid.squad_id == squad.squad_id]
            squad.task_id = max(owned, key=lambda bid: bid.score).task_id if owned else None
