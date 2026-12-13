from __future__ import annotations

from typing import Sequence

import numpy as np
import numpy.typing as npt

from .models import DroneSpec, FlightMode, SwarmState, clamp_norm


class PointMassDynamics:
    air_density_kg_m3 = 1.225

    def __init__(self, specs: Sequence[DroneSpec]) -> None:
        self.specs = specs
        self.mass = np.asarray([spec.simulated_takeoff_mass_kg for spec in specs])
        self.drag_area = np.asarray([spec.drag_area_m2 for spec in specs])
        self.max_acceleration = np.asarray([spec.max_acceleration_mps2 for spec in specs])
        self.max_speed = np.asarray([spec.max_horizontal_speed_mps for spec in specs])
        self.battery_capacity = np.asarray([spec.battery_wh for spec in specs])
        self.compute_power = np.asarray([spec.companion_compute_power_w for spec in specs])
        self.cruise_power = np.asarray([spec.nominal_cruise_power_w for spec in specs])

    def step(
        self,
        state: SwarmState,
        commanded_velocities: npt.NDArray[np.float64],
        wind_mps: npt.NDArray[np.float64],
        dt_s: float,
    ) -> None:
        movable = (state.modes != FlightMode.DISABLED) & ~state.external
        indices = state.spec_indices
        velocity_error = commanded_velocities - state.velocities
        control_acceleration = clamp_norm(velocity_error * 1.8, self.max_acceleration[indices])
        relative_wind = wind_mps[None, :] - state.velocities
        relative_speed = np.linalg.norm(relative_wind, axis=1)
        drag_coefficient = 0.5 * self.air_density_kg_m3 * self.drag_area[indices] / self.mass[indices]
        drag_acceleration = relative_wind * (drag_coefficient * relative_speed)[:, None]
        acceleration = control_acceleration + drag_acceleration
        acceleration[~movable] = 0.0
        state.velocities[movable] += acceleration[movable] * dt_s
        state.positions[movable] += state.velocities[movable] * dt_s
        state.positions[:, 2] = np.maximum(0.0, state.positions[:, 2])

        speed = np.linalg.norm(state.velocities, axis=1)
        speed_ratio = np.clip(speed / self.max_speed[indices], 0.0, 1.5)
        vertical_power = np.abs(state.velocities[:, 2]) * self.mass[indices] * 9.81 * 0.35
        power_w = self.cruise_power[indices] * (0.72 + 0.28 * speed_ratio**2) + vertical_power + self.compute_power[indices]
        state.battery_wh[movable] = np.maximum(0.0, state.battery_wh[movable] - power_w[movable] * dt_s / 3600.0)
        depleted = movable & (state.battery_wh <= 0.0)
        state.modes[depleted] = FlightMode.DISABLED
        state.velocities[depleted] = 0.0
        state.time_s += dt_s
