from __future__ import annotations

import json
import os
import time
import urllib.request
from concurrent.futures import Future, ThreadPoolExecutor, wait
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Sequence

import numpy as np

from .models import AgentCommand, DroneSpec, FlightMode, Squad, SwarmState, Task, TaskKind, Team


@dataclass(frozen=True)
class LLMConfig:
    model: str
    endpoint: str = "http://127.0.0.1:11434/api/chat"
    timeout_s: float = 45.0
    workers: int = 2
    team_period_s: float = 30.0
    squad_period_s: float = 20.0
    bootstrap_timeout_s: float = 600.0


@dataclass(frozen=True)
class ProviderResponse:
    payload: Dict[str, Any]
    latency_s: float
    usage: Dict[str, int]


class OpenAICompatibleProvider:
    def __init__(self, config: LLMConfig) -> None:
        self.config = config

    def complete_json(self, system_prompt: str, user_payload: Dict[str, Any]) -> ProviderResponse:
        native_ollama = self.config.endpoint.rstrip("/").endswith("/api/chat")
        if native_ollama:
            body = {
                "model": self.config.model,
                "messages": [
                    {"role": "system", "content": system_prompt},
                    {"role": "user", "content": json.dumps(user_payload, ensure_ascii=False)},
                ],
                "format": "json",
                "think": False,
                "stream": False,
                "options": {"num_ctx": 8192, "num_predict": 3000, "temperature": 0.1},
            }
        else:
            body = {
                "model": self.config.model,
                "messages": [
                    {"role": "system", "content": system_prompt},
                    {"role": "user", "content": json.dumps(user_payload, ensure_ascii=False)},
                ],
                "response_format": {"type": "json_object"},
                "think": False,
                "temperature": 0.1,
                "max_tokens": 3000,
                "stream": False,
                "options": {"num_ctx": 8192, "num_predict": 3000},
            }
        headers = {"Content-Type": "application/json"}
        api_key = os.environ.get("AERIS_LLM_API_KEY")
        if api_key:
            headers["Authorization"] = f"Bearer {api_key}"
        request = urllib.request.Request(
            self.config.endpoint,
            data=json.dumps(body).encode("utf-8"),
            headers=headers,
            method="POST",
        )
        started = time.monotonic()
        with urllib.request.urlopen(request, timeout=self.config.timeout_s) as response:
            raw = json.loads(response.read().decode("utf-8"))
        content = (raw["message"]["content"] if native_ollama else raw["choices"][0]["message"]["content"]).strip()
        if content.startswith("```"):
            content = content.strip("`").removeprefix("json").strip()
        try:
            payload = json.loads(content)
        except json.JSONDecodeError as error:
            excerpt = content[max(0, error.pos - 180): error.pos + 180]
            raise RuntimeError(f"LLM returned invalid JSON at {error.pos}: {excerpt}") from error
        usage = raw if native_ollama else raw.get("usage", {})
        prompt_tokens = usage.get("prompt_eval_count", 0) if native_ollama else usage.get("prompt_tokens", 0)
        completion_tokens = usage.get("eval_count", 0) if native_ollama else usage.get("completion_tokens", 0)
        return ProviderResponse(
            payload=payload,
            latency_s=time.monotonic() - started,
            usage={
                "prompt_tokens": int(prompt_tokens),
                "completion_tokens": int(completion_tokens),
            },
        )


class OfflineContractProvider:
    def complete_json(self, system_prompt: str, user_payload: Dict[str, Any]) -> ProviderResponse:
        started = time.monotonic()
        if "drones" in user_payload:
            commands = []
            for drone in user_payload["drones"]:
                task = min(
                    user_payload["tasks"],
                    key=lambda item: float(np.linalg.norm(np.asarray(item["position"]) - np.asarray(drone["position"]))),
                )
                local_index = user_payload["drones"].index(drone)
                angle = local_index * 2.399963229728653
                radius = 3.0 * np.sqrt(local_index)
                formation = np.asarray([
                    np.cos(angle) * radius,
                    np.sin(angle) * radius,
                    (local_index % 5 - 2) * 2.5,
                ])
                offset = np.asarray(task["position"]) + formation - np.asarray(drone["position"])
                distance = float(np.linalg.norm(offset))
                limits = user_payload["limits"]
                if distance > 1e-6:
                    speed = min(limits["horizontal_speed_mps"] * 0.65, np.sqrt(2.0 * 1.5 * distance) * 0.7)
                    velocity = offset / distance * speed
                else:
                    velocity = np.zeros(3)
                velocity[2] = np.clip(velocity[2], -limits["descent_mps"], limits["ascent_mps"])
                if distance > task["radius_m"]:
                    mode = FlightMode.TRANSIT
                elif task["kind"] == "SURVEY":
                    mode = FlightMode.COMPLETE
                else:
                    mode = FlightMode.SEARCH
                commands.append({"id": drone["id"], "mode": int(mode), "v": velocity.round(3).tolist(), "task": task["id"]})
            payload = {"commands": commands}
        else:
            payload = {
                "directives": [
                    {"squad_id": squad["id"], "task_id": user_payload["tasks"][0]["id"], "objective": "offline contract"}
                    for squad in user_payload["squads"]
                ]
            }
        return ProviderResponse(payload, time.monotonic() - started, {"prompt_tokens": 0, "completion_tokens": 0})


class LLMDecisionEngine:
    def __init__(self, config: LLMConfig, specs: Sequence[DroneSpec], provider=None) -> None:
        self.config = config
        self.specs = specs
        self.provider = provider or (
            OfflineContractProvider() if config.model == "offline-contract" else OpenAICompatibleProvider(config)
        )
        self.executor = ThreadPoolExecutor(max_workers=config.workers, thread_name_prefix="aeris-llm")
        self.pending: Dict[str, Future[ProviderResponse]] = {}
        self.commands: Dict[int, AgentCommand] = {}
        self.command_times: Dict[int, float] = {}
        self.directives: Dict[int, Dict[str, Any]] = {}
        self.team_task_ids: Dict[int, set] = {}
        self.last_team_schedule_s = float("-inf")
        self.last_squad_schedule_s: Dict[int, float] = {}
        self.calls = 0
        self.failures = 0
        self.invalid_commands = 0
        self.valid_commands = 0
        self.prompt_tokens = 0
        self.completion_tokens = 0
        self.last_call_latency_s = 0.0
        self.last_error = ""
        self.fallback_agents = 0
        self.events: List[Dict[str, Any]] = []

    @staticmethod
    def _task_payload(task: Task) -> Dict[str, Any]:
        return {
            "id": task.task_id,
            "kind": task.kind.name,
            "position": task.position.round(1).tolist(),
            "velocity": task.velocity.round(2).tolist(),
            "radius_m": task.radius_m,
            "expires_s": task.expires_at,
        }

    def _team_payload(self, team: Team, squads: Sequence[Squad], tasks: Sequence[Task], state: SwarmState, observation_ids=None) -> Dict[str, Any]:
        team_tasks = [
            self._task_payload(task)
            for task in tasks
            if task.team == team and (task.kind != TaskKind.OBSERVE or observation_ids is None or task.task_id in observation_ids)
        ]
        return {
            "time_s": state.time_s,
            "team": team.name,
            "squads": [
                {
                    "id": squad.squad_id,
                    "leader_position": state.positions[squad.leader_id].round(1).tolist(),
                    "active_agents": int(np.sum(state.active[squad.member_ids])),
                    "mean_battery_wh": round(float(np.mean(state.battery_wh[squad.member_ids])), 1),
                }
                for squad in squads if squad.team == team
            ],
            "tasks": team_tasks,
        }

    def _squad_payload(self, squad: Squad, tasks: Sequence[Task], state: SwarmState, homes: np.ndarray, observation_ids=None) -> Dict[str, Any]:
        spec = self.specs[int(state.spec_indices[squad.leader_id])]
        return {
            "time_s": state.time_s,
            "team": squad.team.name,
            "squad_id": squad.squad_id,
            "directive": self.directives.get(squad.squad_id),
            "home": homes[squad.leader_id].round(1).tolist(),
            "limits": {
                "horizontal_speed_mps": spec.max_horizontal_speed_mps,
                "ascent_mps": spec.max_ascent_mps,
                "descent_mps": spec.max_descent_mps,
            },
            "tasks": [
                self._task_payload(task)
                for task in tasks
                if task.team == squad.team and (task.kind != TaskKind.OBSERVE or observation_ids is None or task.task_id in observation_ids)
            ],
            "drones": [
                {
                    "id": int(agent_id),
                    "position": state.positions[agent_id].round(1).tolist(),
                    "battery_pct": round(float(100.0 * state.battery_wh[agent_id] / spec.battery_wh), 1),
                }
                for agent_id in squad.member_ids
            ],
        }

    def _schedule_teams(self, squads: Sequence[Squad], tasks: Sequence[Task], state: SwarmState, observations=None) -> None:
        for team in (Team.RED, Team.BLUE):
            key = f"team:{int(team)}"
            if key in self.pending:
                continue
            observation_ids = None if observations is None else {
                task_id for squad in squads if squad.team == team for task_id in observations.get(squad.squad_id, {})
            }
            payload = self._team_payload(team, squads, tasks, state, observation_ids)
            self.team_task_ids[int(team)] = {task["id"] for task in payload["tasks"]}
            system = (
                f"You are the {team.name} swarm commander. Coordinate squads using only the supplied tasks. "
                "Return JSON with directives: [{squad_id, task_id, objective}]. "
                "Use only supplied squad and task IDs. Do not control individual aircraft and do not add text."
            )
            self.pending[key] = self.executor.submit(self.provider.complete_json, system, payload)
            self.calls += 1
        self.last_team_schedule_s = state.time_s

    def _schedule_squads(self, squads: Sequence[Squad], tasks: Sequence[Task], state: SwarmState, homes: np.ndarray, observations=None) -> None:
        for squad in squads:
            key = f"squad:{squad.squad_id}"
            if key in self.pending:
                continue
            observation_ids = None if observations is None else set(observations.get(squad.squad_id, {}))
            payload = self._squad_payload(squad, tasks, state, homes, observation_ids)
            system = (
                f"You control every drone in squad {squad.squad_id}. Output only this JSON shape: "
                "{\"groups\":[{\"ids\":[0,1],\"mode\":1,\"v\":[10,0,0],\"task\":0}]}. "
                "Use 1 to 5 groups and put every supplied drone ID in exactly one group. "

                "mode: 1=TRANSIT,2=SEARCH,3=TRACK,4=RETURN,5=HOLD,6=COMPLETE. task is a supplied task ID or null. Respect the supplied speed limits and directive. Do not add text."
            )
            self.pending[key] = self.executor.submit(self.provider.complete_json, system, payload)
            self.calls += 1
            self.last_squad_schedule_s[squad.squad_id] = state.time_s

    def _record_usage(self, response: ProviderResponse) -> None:
        self.last_call_latency_s = response.latency_s
        self.prompt_tokens += response.usage.get("prompt_tokens", 0)
        self.completion_tokens += response.usage.get("completion_tokens", 0)

    def _collect(self, squads: Sequence[Squad], state: SwarmState) -> None:
        squad_by_key = {f"squad:{squad.squad_id}": squad for squad in squads}
        for key, future in list(self.pending.items()):
            if not future.done():
                continue
            self.pending.pop(key)
            try:
                response = future.result()
                self._record_usage(response)
                if key.startswith("team:"):
                    team = Team(int(key.split(":")[1]))
                    valid_ids = {squad.squad_id for squad in squads if squad.team == team}
                    for directive in response.payload.get("directives", []):
                        squad_id = int(directive["squad_id"])
                        task_id = directive.get("task_id")
                        if squad_id not in valid_ids or (task_id is not None and int(task_id) not in self.team_task_ids[int(team)]):
                            self.invalid_commands += 1
                            continue
                        self.directives[squad_id] = directive
                else:
                    squad = squad_by_key[key]
                    self._accept_commands(squad, response.payload, state)
                self.events.append({
                    "event": "llm_decision",
                    "scope": key,
                    "model": self.config.model,
                    "latency_s": round(response.latency_s, 3),
                    "active_agents": len(self.commands),
                })
            except Exception as error:
                self.failures += 1
                self.last_error = f"{type(error).__name__}: {error}"

    def _accept_commands(self, squad: Squad, payload: Dict[str, Any], state: SwarmState) -> None:
        member_ids = {int(agent_id) for agent_id in squad.member_ids}
        raw_commands = list(payload.get("commands", []))
        for group in payload.get("groups", []):
            try:
                for agent_id in group["ids"]:
                    raw_commands.append([agent_id, group["mode"], *group["v"], group.get("task")])
            except (KeyError, TypeError, ValueError, IndexError):
                self.invalid_commands += 1
        accepted = 0
        seen = set()
        for item in raw_commands:
            try:
                if isinstance(item, list):
                    agent_id = int(item[0])
                    mode = FlightMode(int(item[1]))
                    velocity = np.asarray(item[2:5], dtype=np.float64)
                    task_id = item[5] if len(item) > 5 else None
                else:
                    agent_id = int(item["id"])
                    mode = FlightMode(int(item["mode"]))
                    velocity = np.asarray(item["v"], dtype=np.float64)
                    task_id = item.get("task")
                if agent_id not in member_ids:
                    raise ValueError("Agent is outside the squad")
                if agent_id in seen:
                    raise ValueError("Duplicate agent command")
                spec = self.specs[int(state.spec_indices[agent_id])]
                if mode not in (
                    FlightMode.TRANSIT, FlightMode.SEARCH, FlightMode.TRACK,
                    FlightMode.RETURN, FlightMode.HOLD, FlightMode.COMPLETE,
                ):
                    raise ValueError("Invalid mode")
                if velocity.shape != (3,) or not np.all(np.isfinite(velocity)):
                    raise ValueError("Invalid velocity")
                if np.linalg.norm(velocity[:2]) > spec.max_horizontal_speed_mps + 1e-6:
                    raise ValueError("Horizontal speed limit")
                if velocity[2] > spec.max_ascent_mps + 1e-6 or velocity[2] < -spec.max_descent_mps - 1e-6:
                    raise ValueError("Vertical speed limit")
                self.commands[agent_id] = AgentCommand(velocity, mode, int(task_id) if task_id is not None else None)
                self.command_times[agent_id] = state.time_s
                seen.add(agent_id)
                accepted += 1
            except (KeyError, TypeError, ValueError, IndexError):
                self.invalid_commands += 1
        self.valid_commands += accepted

    def update(self, state: SwarmState, squads: Sequence[Squad], tasks: Sequence[Task], homes: np.ndarray, observations=None) -> None:
        self._collect(squads, state)
        max_age_s = self.config.squad_period_s * 2.0
        for agent_id in [agent_id for agent_id, timestamp in self.command_times.items() if state.time_s - timestamp > max_age_s]:
            self.commands.pop(agent_id, None)
            self.command_times.pop(agent_id, None)
        if state.time_s - self.last_team_schedule_s >= self.config.team_period_s:
            self._schedule_teams(squads, tasks, state, observations)
        for squad in squads:
            last_s = self.last_squad_schedule_s.get(squad.squad_id, float("-inf"))
            if state.time_s - last_s >= self.config.squad_period_s:
                self._schedule_squads([squad], tasks, state, homes, observations)
        self._collect(squads, state)
        self.fallback_agents = state.count - len(self.commands)

    def command_for(self, agent_id: int) -> Optional[AgentCommand]:
        return self.commands.get(agent_id)

    def bootstrap(self, state: SwarmState, squads: Sequence[Squad], tasks: Sequence[Task], homes: np.ndarray) -> None:
        self._schedule_teams(squads, tasks, state)
        wait(self.pending.values(), timeout=self.config.bootstrap_timeout_s)
        self._collect(squads, state)
        if self.pending:
            raise RuntimeError("Team LLM bootstrap timed out")
        self._schedule_squads(squads, tasks, state, homes)
        wait(self.pending.values(), timeout=self.config.bootstrap_timeout_s)
        self._collect(squads, state)
        missing = state.count - len(self.commands)
        if self.pending or missing:
            detail = f"; last error: {self.last_error}" if self.last_error else ""
            raise RuntimeError(f"Squad LLM bootstrap incomplete: {missing} agents without valid commands{detail}")
        self.fallback_agents = 0

    def metrics(self) -> Dict[str, Any]:
        return {
            "provider": "offline-contract" if self.config.model == "offline-contract" else "openai-compatible",
            "model": self.config.model,
            "endpoint": self.config.endpoint,
            "calls": self.calls,
            "failures": self.failures,
            "invalid_commands": self.invalid_commands,
            "valid_commands": self.valid_commands,
            "active_agents": len(self.commands),
            "fallback_agents": self.fallback_agents,
            "pending_requests": len(self.pending),
            "prompt_tokens": self.prompt_tokens,
            "completion_tokens": self.completion_tokens,
            "last_call_latency_s": round(self.last_call_latency_s, 3),
            "last_error": self.last_error,
            "team_directives": len(self.directives),
        }

    def drain_events(self) -> List[Dict[str, Any]]:
        events = self.events
        self.events = []
        return events

    def close(self) -> None:
        self.executor.shutdown(wait=False, cancel_futures=True)
