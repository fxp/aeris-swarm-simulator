from __future__ import annotations

from typing import Sequence

import numpy as np
import numpy.typing as npt

from .models import DroneSpec, FlightMode, SwarmState, clamp_norm


class RigidBodyDynamics:
    air_density_kg_m3 = 1.225
    gravity_mps2 = 9.80665

    def __init__(self, specs: Sequence[DroneSpec]) -> None:
        self.specs = specs
        self.mass = np.asarray([spec.simulated_takeoff_mass_kg for spec in specs])
        self.drag_area = np.asarray([spec.drag_area_m2 for spec in specs])
        self.max_acceleration = np.asarray([spec.max_acceleration_mps2 for spec in specs])
        self.operational_acceleration = np.asarray([spec.operational_acceleration_mps2 for spec in specs])
        self.operational_deceleration = np.asarray([spec.operational_deceleration_mps2 for spec in specs])
        self.max_speed = np.asarray([spec.max_horizontal_speed_mps for spec in specs])
        self.battery_capacity = np.asarray([spec.battery_wh for spec in specs])
        self.compute_power = np.asarray([spec.companion_compute_power_w for spec in specs])
        self.cruise_power = np.asarray([spec.nominal_cruise_power_w for spec in specs])
        self.max_thrust = self.mass * self.gravity_mps2 * np.asarray([spec.max_thrust_to_weight for spec in specs])
        self.wheelbase = np.asarray([spec.wheelbase_m for spec in specs])
        self.max_tilt = np.deg2rad(np.asarray([spec.max_tilt_deg for spec in specs]))
        self.thrust_tau = np.asarray([spec.thrust_time_constant_s for spec in specs])
        self.attitude_tau = np.asarray([spec.attitude_time_constant_s for spec in specs])
        self.figure_of_merit = np.asarray([spec.figure_of_merit for spec in specs])
        self.motor_efficiency = np.asarray([spec.motor_efficiency for spec in specs])
        self.disk_area = 4.0 * np.pi * np.asarray([spec.rotor_radius_m for spec in specs]) ** 2
        hover_thrust = self.mass * self.gravity_mps2
        hover_induced_velocity = np.sqrt(hover_thrust / (2.0 * self.air_density_kg_m3 * self.disk_area))
        hover_induced_power = hover_thrust * hover_induced_velocity
        self.profile_hover_power = np.maximum(
            5.0,
            (self.cruise_power - self.compute_power) * self.motor_efficiency - hover_induced_power / self.figure_of_merit,
        )
        self.inertia = np.asarray([
            self.mass * np.asarray([spec.wheelbase_m for spec in specs]) ** 2 / 10.0,
            self.mass * np.asarray([spec.wheelbase_m for spec in specs]) ** 2 / 10.0,
            self.mass * np.asarray([spec.wheelbase_m for spec in specs]) ** 2 / 16.0,
        ], dtype=np.float64).T
        self.initialized = False
        self.last_power_w = np.zeros(0)
        self.last_thrust_n = np.zeros(0)

    @staticmethod
    def _quaternion_multiply(left: npt.NDArray[np.float64], right: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        lw, lx, ly, lz = left.T
        rw, rx, ry, rz = right.T
        return np.column_stack((
            lw * rw - lx * rx - ly * ry - lz * rz,
            lw * rx + lx * rw + ly * rz - lz * ry,
            lw * ry - lx * rz + ly * rw + lz * rx,
            lw * rz + lx * ry - ly * rx + lz * rw,
        ))

    @staticmethod
    def _rotate_z(quaternions: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        w, x, y, z = quaternions.T
        return np.column_stack((
            2.0 * (x * z + w * y),
            2.0 * (y * z - w * x),
            1.0 - 2.0 * (x * x + y * y),
        ))

    @staticmethod
    def _rotate_x(quaternions: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
        w, x, y, z = quaternions.T
        return np.column_stack((
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y + w * z),
            2.0 * (x * z - w * y),
        ))

    def _desired_attitude(
        self,
        specific_force: npt.NDArray[np.float64],
        state: SwarmState,
    ) -> npt.NDArray[np.float64]:
        norms = np.maximum(np.linalg.norm(specific_force, axis=1), 1e-9)
        z_axis = specific_force / norms[:, None]
        horizontal_norm = np.linalg.norm(z_axis[:, :2], axis=1)
        tilt = np.arctan2(horizontal_norm, z_axis[:, 2])
        excessive = tilt > self.max_tilt[state.spec_indices]
        if np.any(excessive):
            limited_horizontal = np.tan(self.max_tilt[state.spec_indices][excessive]) * z_axis[excessive, 2]
            scale = limited_horizontal / np.maximum(horizontal_norm[excessive], 1e-9)
            z_axis[excessive, :2] *= scale[:, None]
            z_axis[excessive] /= np.linalg.norm(z_axis[excessive], axis=1)[:, None]

        heading = np.tile(np.asarray([1.0, 0.0]), (state.count, 1))
        forward = np.column_stack((heading, np.zeros(state.count)))
        x_axis = forward - z_axis * np.sum(forward * z_axis, axis=1)[:, None]
        x_axis /= np.maximum(np.linalg.norm(x_axis, axis=1), 1e-9)[:, None]
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= np.maximum(np.linalg.norm(y_axis, axis=1), 1e-9)[:, None]
        x_axis = np.cross(y_axis, z_axis)
        rotation = np.stack((x_axis, y_axis, z_axis), axis=2)
        m00, m11, m22 = rotation[:, 0, 0], rotation[:, 1, 1], rotation[:, 2, 2]
        trace = m00 + m11 + m22
        quaternion = np.zeros((state.count, 4))
        positive = trace > 0.0
        scale = np.sqrt(np.maximum(1.0 + trace[positive], 1e-12)) * 2.0
        quaternion[positive, 0] = 0.25 * scale
        quaternion[positive, 1] = (rotation[positive, 2, 1] - rotation[positive, 1, 2]) / scale
        quaternion[positive, 2] = (rotation[positive, 0, 2] - rotation[positive, 2, 0]) / scale
        quaternion[positive, 3] = (rotation[positive, 1, 0] - rotation[positive, 0, 1]) / scale
        remaining = ~positive
        x_largest = remaining & (m00 > m11) & (m00 > m22)
        scale = np.sqrt(np.maximum(1.0 + m00[x_largest] - m11[x_largest] - m22[x_largest], 1e-12)) * 2.0
        quaternion[x_largest, 0] = (rotation[x_largest, 2, 1] - rotation[x_largest, 1, 2]) / scale
        quaternion[x_largest, 1] = 0.25 * scale
        quaternion[x_largest, 2] = (rotation[x_largest, 0, 1] + rotation[x_largest, 1, 0]) / scale
        quaternion[x_largest, 3] = (rotation[x_largest, 0, 2] + rotation[x_largest, 2, 0]) / scale
        y_largest = remaining & ~x_largest & (m11 > m22)
        scale = np.sqrt(np.maximum(1.0 + m11[y_largest] - m00[y_largest] - m22[y_largest], 1e-12)) * 2.0
        quaternion[y_largest, 0] = (rotation[y_largest, 0, 2] - rotation[y_largest, 2, 0]) / scale
        quaternion[y_largest, 1] = (rotation[y_largest, 0, 1] + rotation[y_largest, 1, 0]) / scale
        quaternion[y_largest, 2] = 0.25 * scale
        quaternion[y_largest, 3] = (rotation[y_largest, 1, 2] + rotation[y_largest, 2, 1]) / scale
        z_largest = remaining & ~x_largest & ~y_largest
        scale = np.sqrt(np.maximum(1.0 + m22[z_largest] - m00[z_largest] - m11[z_largest], 1e-12)) * 2.0
        quaternion[z_largest, 0] = (rotation[z_largest, 1, 0] - rotation[z_largest, 0, 1]) / scale
        quaternion[z_largest, 1] = (rotation[z_largest, 0, 2] + rotation[z_largest, 2, 0]) / scale
        quaternion[z_largest, 2] = (rotation[z_largest, 1, 2] + rotation[z_largest, 2, 1]) / scale
        quaternion[z_largest, 3] = 0.25 * scale
        quaternion /= np.maximum(np.linalg.norm(quaternion, axis=1), 1e-12)[:, None]
        return quaternion

    def step(
        self,
        state: SwarmState,
        commanded_velocities: npt.NDArray[np.float64],
        wind_mps: npt.NDArray[np.float64],
        dt_s: float,
    ) -> None:
        substeps = max(1, int(np.ceil(dt_s / 0.0125)))
        substep_s = dt_s / substeps
        total_power_w = np.zeros(state.count)
        for _ in range(substeps):
            self._integrate(state, commanded_velocities, wind_mps, substep_s)
            total_power_w += self.last_power_w
        self.last_power_w = total_power_w / substeps
        state.time_s = round(state.time_s, 9)

    def _integrate(
        self,
        state: SwarmState,
        commanded_velocities: npt.NDArray[np.float64],
        wind_mps: npt.NDArray[np.float64],
        dt_s: float,
    ) -> None:
        indices = state.spec_indices
        movable = (state.modes != FlightMode.DISABLED) & ~state.external
        mass = self.mass[indices]
        if not self.initialized:
            state.thrust_n[movable] = mass[movable] * self.gravity_mps2
            self.initialized = True

        relative_air = state.velocities - wind_mps[None, :]
        airspeed = np.linalg.norm(relative_air, axis=1)
        drag_acceleration = (
            0.5 * self.air_density_kg_m3 * self.drag_area[indices] / mass
        )[:, None] * relative_air * airspeed[:, None]
        velocity_error = commanded_velocities - state.velocities
        decelerating = np.sum(velocity_error * state.velocities, axis=1) < 0.0
        operational_limits = np.where(
            decelerating,
            self.operational_deceleration[indices],
            self.operational_acceleration[indices],
        )
        control_acceleration = clamp_norm(velocity_error * 1.8, operational_limits)
        specific_force = control_acceleration - drag_acceleration
        specific_force[:, 2] += self.gravity_mps2
        desired_thrust = np.clip(
            mass * np.linalg.norm(specific_force, axis=1),
            0.0,
            self.max_thrust[indices],
        )
        desired_orientation = self._desired_attitude(specific_force, state)

        thrust_alpha = 1.0 - np.exp(-dt_s / self.thrust_tau[indices])
        state.thrust_n[movable] += thrust_alpha[movable] * (desired_thrust[movable] - state.thrust_n[movable])
        state.thrust_n[~movable & ~state.external] = 0.0

        conjugate = state.orientations.copy()
        conjugate[:, 1:] *= -1.0
        error = self._quaternion_multiply(conjugate, desired_orientation)
        error[error[:, 0] < 0.0] *= -1.0
        vector_norm = np.linalg.norm(error[:, 1:], axis=1)
        angle = 2.0 * np.arctan2(vector_norm, np.maximum(error[:, 0], 1e-9))
        rotation_vector = np.divide(
            error[:, 1:] * angle[:, None],
            vector_norm[:, None],
            out=np.zeros((state.count, 3)),
            where=vector_norm[:, None] > 1e-9,
        )
        desired_rates = rotation_vector / self.attitude_tau[indices, None]
        desired_rates = np.clip(desired_rates, -3.5, 3.5)
        inertia = self.inertia[indices]
        gyroscopic_torque = np.cross(state.angular_velocities, state.angular_velocities * inertia)
        torque = inertia * (desired_rates - 2.0 * state.angular_velocities) / self.attitude_tau[indices, None] + gyroscopic_torque
        maximum_torque = self.max_thrust[indices, None] * self.wheelbase[indices, None] * np.asarray([0.125, 0.125, 0.05])
        torque = np.clip(torque, -maximum_torque, maximum_torque)
        angular_acceleration = (torque - gyroscopic_torque) / inertia
        state.angular_velocities[movable] += angular_acceleration[movable] * dt_s
        state.angular_velocities[~movable] = 0.0
        body_rates = np.column_stack((np.zeros(state.count), state.angular_velocities))
        derivative = 0.5 * self._quaternion_multiply(state.orientations, body_rates)
        state.orientations[movable] += derivative[movable] * dt_s
        state.orientations[movable] /= np.linalg.norm(state.orientations[movable], axis=1)[:, None]

        thrust_vector = self._rotate_z(state.orientations) * state.thrust_n[:, None]
        acceleration = thrust_vector / mass[:, None] - drag_acceleration
        acceleration[:, 2] -= self.gravity_mps2
        state.accelerations[movable] = acceleration[movable]
        state.accelerations[~movable] = 0.0
        state.velocities[movable] += acceleration[movable] * dt_s
        state.positions[movable] += state.velocities[movable] * dt_s
        state.positions[:, 2] = np.maximum(0.0, state.positions[:, 2])
        grounded = (state.positions[:, 2] <= 0.0) & (state.velocities[:, 2] < 0.0)
        state.velocities[grounded, 2] = 0.0

        horizontal_airspeed = np.linalg.norm(relative_air[:, :2], axis=1)
        thrust = np.maximum(state.thrust_n, 0.1)
        hover_induced_velocity = np.sqrt(thrust / (2.0 * self.air_density_kg_m3 * self.disk_area[indices]))
        induced_velocity = hover_induced_velocity.copy()
        for _ in range(4):
            induced_velocity = hover_induced_velocity**2 / np.sqrt(
                (horizontal_airspeed / 2.0) ** 2 + induced_velocity**2 + 1e-9
            )
        induced_power = thrust * induced_velocity / self.figure_of_merit[indices]
        profile_power = self.profile_hover_power[indices]
        climb_power = thrust * np.maximum(state.velocities[:, 2], 0.0)
        parasite_power = 0.5 * self.air_density_kg_m3 * self.drag_area[indices] * airspeed**3
        power_w = (
            induced_power + profile_power + climb_power + parasite_power
        ) / self.motor_efficiency[indices] + self.compute_power[indices]
        state.battery_wh[movable] = np.maximum(0.0, state.battery_wh[movable] - power_w[movable] * dt_s / 3600.0)
        depleted = movable & (state.battery_wh <= 0.0)
        state.modes[depleted] = FlightMode.DISABLED
        state.velocities[depleted] = 0.0
        state.thrust_n[depleted] = 0.0
        self.last_power_w = power_w.copy()
        self.last_thrust_n = state.thrust_n.copy()
        state.time_s += dt_s


PointMassDynamics = RigidBodyDynamics
