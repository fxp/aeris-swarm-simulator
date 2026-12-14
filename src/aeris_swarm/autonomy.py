from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np
import numpy.typing as npt

from .models import AgentCommand, DroneSpec, FlightMode, SwarmState, Task, TaskKind


@dataclass(frozen=True)
class SafetyEnvelope:
    minimum_altitude_m: float = 15.0
    maximum_altitude_m: float = 240.0
    boundary_xy_m: float = 1200.0
    boundary_margin_m: float = 60.0
    separation_multiplier: float = 8.0
    prediction_horizon_s: float = 3.0
    energy_reserve_factor: float = 1.35


class OnboardAutonomy:
    def __init__(self, agent_id: int, spec: DroneSpec, envelope: SafetyEnvelope, seed: int = 0) -> None:
        self.agent_id = agent_id
        self.spec = spec
        self.envelope = envelope
        self.last_mode = FlightMode.LAUNCH
        self.navigation_random = np.random.default_rng(seed)
        self.navigation_position = None
        self.last_navigation_s = 0.0

    def _navigation_position(self, state: SwarmState) -> npt.NDArray[np.float64]:
        true_position = state.positions[self.agent_id]
        if self.navigation_position is None:
            self.navigation_position = true_position.copy()
            self.last_navigation_s = state.time_s
            return self.navigation_position
        dt_s = max(0.0, state.time_s - self.last_navigation_s)
        if dt_s > 0.0:
            measurement = true_position + self.navigation_random.normal(0.0, self.spec.navigation_position_sigma_m, 3)
            alpha = 1.0 - np.exp(-dt_s / self.spec.navigation_filter_tau_s)
            self.navigation_position += alpha * (measurement - self.navigation_position)
            self.last_navigation_s = state.time_s
        return self.navigation_position

    def _avoidance(
        self,
        state: SwarmState,
        neighbor_ids: npt.NDArray[np.int32],
    ) -> npt.NDArray[np.float64]:
        if neighbor_ids.size == 0:
            return np.zeros(3)
        agent_id = self.agent_id
        relative_position = state.positions[neighbor_ids] - state.positions[agent_id]
        relative_velocity = state.velocities[neighbor_ids] - state.velocities[agent_id]
        distance = np.linalg.norm(relative_position, axis=1)
        safe_distance = max(8.0, self.spec.wheelbase_m * self.envelope.separation_multiplier)
        repulsion = np.zeros(3)
        close = (distance < safe_distance * 3.0) & (distance > 1e-6)
        if np.any(close):
            direction = relative_position[close] / distance[close, None]
            strength = (safe_distance * 3.0 - distance[close]) / (safe_distance * 3.0)
            repulsion -= np.sum(direction * strength[:, None], axis=0) * self.spec.max_horizontal_speed_mps
        relative_speed_sq = np.einsum("ij,ij->i", relative_velocity, relative_velocity)
        valid = relative_speed_sq > 0.1
        time_to_closest = np.zeros_like(distance)
        time_to_closest[valid] = np.clip(
            -np.einsum("ij,ij->i", relative_position[valid], relative_velocity[valid]) / relative_speed_sq[valid],
            0.0,
            self.envelope.prediction_horizon_s,
        )
        predicted = relative_position + relative_velocity * time_to_closest[:, None]
        predicted_distance = np.linalg.norm(predicted, axis=1)
        risky = valid & (time_to_closest > 0.0) & (predicted_distance < safe_distance) & (predicted_distance > 1e-6)
        if np.any(risky):
            repulsion -= np.sum(
                predicted[risky] / predicted_distance[risky, None]
                * ((safe_distance - predicted_distance[risky]) / safe_distance)[:, None],
                axis=0,
            ) * self.spec.max_horizontal_speed_mps * 1.5
        return repulsion

    def _return_energy_wh(self, state: SwarmState, home: npt.NDArray[np.float64]) -> float:
        position = self.navigation_position if self.navigation_position is not None else state.positions[self.agent_id]
        distance = float(np.linalg.norm(position - home))
        cruise_speed = self.spec.max_horizontal_speed_mps * 0.65
        travel_time_h = distance / cruise_speed / 3600.0
        reserve = self.spec.battery_wh * 0.1
        return (self.spec.nominal_cruise_power_w + self.spec.companion_compute_power_w) * travel_time_h * self.envelope.energy_reserve_factor + reserve

    def decide(
        self,
        state: SwarmState,
        task: Optional[Task],
        neighbor_ids: npt.NDArray[np.int32],
        formation_offset: npt.NDArray[np.float64],
        home: npt.NDArray[np.float64],
        wind_mps: npt.NDArray[np.float64],
        avoidance: Optional[npt.NDArray[np.float64]] = None,
        llm_command: Optional[AgentCommand] = None,
    ) -> AgentCommand:
        agent_id = self.agent_id
        mode = FlightMode(state.modes[agent_id])
        if mode == FlightMode.DISABLED:
            return AgentCommand(np.zeros(3), mode, None)
        position = self._navigation_position(state)
        return_required = (
            np.linalg.norm(wind_mps) > self.spec.max_wind_mps
            or state.battery_wh[agent_id] <= self._return_energy_wh(state, home)
        )
        if return_required:
            mode = FlightMode.RETURN
            target = home
            task_id = None
            offset = target - position
            distance = float(np.linalg.norm(offset))
            if distance > 1e-6:
                arrival_speed = np.sqrt(2.0 * self.spec.operational_deceleration_mps2 * distance) * 0.7
                desired_velocity = offset / distance * arrival_speed
            else:
                desired_velocity = np.zeros(3)
        elif llm_command is not None:
            mode = llm_command.mode
            task_id = llm_command.task_id
            desired_velocity = llm_command.velocity_mps.copy()
        elif task is None:
            mode = FlightMode.HOLD
            target = position.copy()
            target[2] = np.clip(target[2], self.envelope.minimum_altitude_m, self.envelope.maximum_altitude_m)
            task_id = None
        else:
            task_id = task.task_id
            task_distance = float(np.linalg.norm(task.position - position))
            prediction_time = min(2.0, task_distance / self.spec.max_horizontal_speed_mps)
            target = task.position + task.velocity * prediction_time + formation_offset
            distance = float(np.linalg.norm(target - position))
            if task.kind == TaskKind.SURVEY and distance < task.radius_m:
                mode = FlightMode.COMPLETE
            elif distance < task.radius_m:
                mode = FlightMode.SEARCH
            else:
                mode = FlightMode.TRANSIT

        if llm_command is None or return_required:
            offset = target - position
            distance = float(np.linalg.norm(offset))
            if distance > 1e-6:
                arrival_speed = np.sqrt(2.0 * self.spec.operational_deceleration_mps2 * distance) * 0.7
                desired_velocity = offset / distance * arrival_speed
            else:
                desired_velocity = np.zeros(3)
        if mode in (FlightMode.COMPLETE, FlightMode.HOLD):
            desired_velocity *= 0.15
        desired_velocity += self._avoidance(state, neighbor_ids) if avoidance is None else avoidance

        margin = self.envelope.boundary_margin_m
        boundary = self.envelope.boundary_xy_m
        for axis in (0, 1):
            if position[axis] > boundary - margin:
                desired_velocity[axis] = min(desired_velocity[axis], -self.spec.max_horizontal_speed_mps)
            elif position[axis] < -boundary + margin:
                desired_velocity[axis] = max(desired_velocity[axis], self.spec.max_horizontal_speed_mps)
        if position[2] < self.envelope.minimum_altitude_m:
            desired_velocity[2] = max(desired_velocity[2], self.spec.max_ascent_mps)
        elif position[2] > self.envelope.maximum_altitude_m:
            desired_velocity[2] = min(desired_velocity[2], -self.spec.max_descent_mps)
        else:
            braking_altitude = max(0.0, position[2] - self.envelope.minimum_altitude_m - 3.0)
            safe_descent = np.sqrt(2.0 * self.spec.operational_deceleration_mps2 * braking_altitude) * 0.7
            desired_velocity[2] = max(desired_velocity[2], -safe_descent)

        horizontal_speed = float(np.linalg.norm(desired_velocity[:2]))
        if horizontal_speed > self.spec.max_horizontal_speed_mps:
            desired_velocity[:2] *= self.spec.max_horizontal_speed_mps / horizontal_speed
        desired_velocity[2] = np.clip(desired_velocity[2], -self.spec.max_descent_mps, self.spec.max_ascent_mps)
        self.last_mode = mode
        return AgentCommand(desired_velocity, mode, task_id)
