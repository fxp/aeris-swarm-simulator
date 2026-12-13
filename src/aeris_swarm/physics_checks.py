from __future__ import annotations

from typing import Any, Dict, Sequence

import numpy as np
from scipy.spatial import cKDTree

from .models import DroneSpec, SwarmState


class PhysicsMonitor:
    def __init__(self, state: SwarmState, specs: Sequence[DroneSpec]) -> None:
        self.initial_battery_wh = state.battery_wh.copy()
        self.max_quaternion_error = 0.0
        self.max_tilt_deg = 0.0
        self.max_angular_rate_dps = 0.0
        self.max_speed_ratio = 0.0
        self.max_acceleration_ratio = 0.0
        self.minimum_altitude_m = float(np.min(state.positions[:, 2]))
        self.minimum_active_altitude_m = self.minimum_altitude_m
        self.minimum_distance_m = float("inf")
        self.minimum_clearance_m = float("inf")
        self.collision_count = 0
        self.ground_contacts = 0
        self.energy_consumed_wh = np.zeros(state.count)
        self.limits = np.asarray([spec.max_horizontal_speed_mps for spec in specs])
        self.acceleration_limits = np.asarray([spec.max_acceleration_mps2 for spec in specs])
        self.rotor_radii = np.asarray([spec.rotor_radius_m for spec in specs])

    def observe(self, state: SwarmState, dynamics, dt_s: float, check_separation: bool) -> None:
        if not all(np.all(np.isfinite(values)) for values in (state.positions, state.velocities, state.orientations, state.thrust_n)):
            raise RuntimeError("Non-finite state detected in rigid-body simulation")
        quaternion_norm = np.linalg.norm(state.orientations, axis=1)
        self.max_quaternion_error = max(self.max_quaternion_error, float(np.max(np.abs(quaternion_norm - 1.0))))
        if self.max_quaternion_error > 1e-8:
            raise RuntimeError("Quaternion normalization tolerance exceeded")
        if np.any(state.battery_wh < 0.0):
            raise RuntimeError("Negative battery energy detected")
        thrust_axis = dynamics._rotate_z(state.orientations)
        tilt = np.arccos(np.clip(thrust_axis[:, 2], -1.0, 1.0))
        self.max_tilt_deg = max(self.max_tilt_deg, float(np.rad2deg(np.max(tilt))))
        self.max_angular_rate_dps = max(
            self.max_angular_rate_dps,
            float(np.rad2deg(np.max(np.linalg.norm(state.angular_velocities, axis=1)))),
        )
        horizontal_speed = np.linalg.norm(state.velocities[:, :2], axis=1)
        self.max_speed_ratio = max(self.max_speed_ratio, float(np.max(horizontal_speed / self.limits[state.spec_indices])))
        horizontal_acceleration = np.linalg.norm(state.accelerations[:, :2], axis=1)
        self.max_acceleration_ratio = max(
            self.max_acceleration_ratio,
            float(np.max(horizontal_acceleration / self.acceleration_limits[state.spec_indices])),
        )
        self.minimum_altitude_m = min(self.minimum_altitude_m, float(np.min(state.positions[:, 2])))
        if np.any(state.active):
            self.minimum_active_altitude_m = min(
                self.minimum_active_altitude_m,
                float(np.min(state.positions[state.active, 2])),
            )
        self.ground_contacts += int(np.sum(state.positions[:, 2] <= 1e-6))
        movable = ~state.external & state.active
        self.energy_consumed_wh[movable] += dynamics.last_power_w[movable] * dt_s / 3600.0
        if check_separation:
            self._check_separation(state)

    def _check_separation(self, state: SwarmState) -> None:
        active_ids = np.flatnonzero(state.active)
        if active_ids.size < 2:
            return
        positions = state.positions[active_ids]
        distances, neighbors = cKDTree(positions).query(positions, k=2)
        nearest_distances = distances[:, 1]
        nearest_ids = active_ids[neighbors[:, 1]]
        self.minimum_distance_m = min(self.minimum_distance_m, float(np.min(nearest_distances)))
        radii = self.rotor_radii[state.spec_indices]
        clearance = nearest_distances - radii[active_ids] - radii[nearest_ids]
        self.minimum_clearance_m = min(self.minimum_clearance_m, float(np.min(clearance)))
        self.collision_count += int(np.sum(clearance < 0.0))

    def energy_balance_error_wh(self, state: SwarmState) -> float:
        internal = ~state.external
        consumed = self.initial_battery_wh[internal] - state.battery_wh[internal]
        return float(np.max(np.abs(consumed - self.energy_consumed_wh[internal])))

    def summary(self, state: SwarmState) -> Dict[str, Any]:
        return {
            "max_quaternion_error": self.max_quaternion_error,
            "max_tilt_deg": round(self.max_tilt_deg, 3),
            "max_angular_rate_dps": round(self.max_angular_rate_dps, 3),
            "max_speed_ratio": round(self.max_speed_ratio, 4),
            "max_acceleration_ratio": round(self.max_acceleration_ratio, 4),
            "minimum_altitude_m": round(self.minimum_altitude_m, 3),
            "minimum_active_altitude_m": round(self.minimum_active_altitude_m, 3),
            "minimum_distance_m": round(self.minimum_distance_m, 3) if np.isfinite(self.minimum_distance_m) else None,
            "minimum_clearance_m": round(self.minimum_clearance_m, 3) if np.isfinite(self.minimum_clearance_m) else None,
            "collision_count": self.collision_count,
            "ground_contacts": self.ground_contacts,
            "energy_balance_error_wh": self.energy_balance_error_wh(state),
        }

    def validate(self, state: SwarmState) -> None:
        metrics = self.summary(state)
        if self.max_tilt_deg > 35.0:
            raise RuntimeError(f"Attitude envelope exceeded: {self.max_tilt_deg:.2f} deg")
        if self.max_speed_ratio > 1.25:
            raise RuntimeError(f"Speed envelope exceeded: {self.max_speed_ratio:.3f}")
        if self.max_acceleration_ratio > 1.25:
            raise RuntimeError(f"Acceleration envelope exceeded: {self.max_acceleration_ratio:.3f}")
        if self.minimum_active_altitude_m < 12.0:
            raise RuntimeError(f"Operating altitude safety margin violated: {self.minimum_active_altitude_m:.3f} m")
        if self.minimum_altitude_m < 0.0:
            raise RuntimeError("Aircraft penetrated the ground")
        if self.minimum_clearance_m < 0.0:
            raise RuntimeError(f"Aircraft collision detected: {self.minimum_clearance_m:.3f} m clearance")
        if metrics["energy_balance_error_wh"] > 1e-6:
            raise RuntimeError("Battery energy balance check failed")
