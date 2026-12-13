from __future__ import annotations

from typing import Sequence

import numpy as np
import numpy.typing as npt

from .autonomy import SafetyEnvelope
from .models import DroneSpec, SwarmState


class PredictiveAvoidance:
    def __init__(self, specs: Sequence[DroneSpec], envelope: SafetyEnvelope) -> None:
        self.wheelbase = np.asarray([spec.wheelbase_m for spec in specs])
        self.max_speed = np.asarray([spec.max_horizontal_speed_mps for spec in specs])
        self.envelope = envelope

    def compute(
        self,
        state: SwarmState,
        neighbor_lists: Sequence[npt.NDArray[np.int32]],
    ) -> npt.NDArray[np.float64]:
        count = state.count
        max_neighbors = max((neighbors.size for neighbors in neighbor_lists), default=0)
        if max_neighbors == 0:
            return np.zeros((count, 3))
        neighbor_ids = np.zeros((count, max_neighbors), dtype=np.int32)
        valid = np.zeros((count, max_neighbors), dtype=bool)
        for agent_id, neighbors in enumerate(neighbor_lists):
            if neighbors.size:
                neighbor_ids[agent_id, : neighbors.size] = neighbors
                valid[agent_id, : neighbors.size] = True

        relative_position = state.positions[neighbor_ids] - state.positions[:, None, :]
        relative_velocity = state.velocities[neighbor_ids] - state.velocities[:, None, :]
        distance = np.linalg.norm(relative_position, axis=2)
        spec_indices = state.spec_indices
        safe_distance = np.maximum(8.0, self.wheelbase[spec_indices] * self.envelope.separation_multiplier)
        max_speed = self.max_speed[spec_indices]
        close = valid & (distance < safe_distance[:, None] * 3.0) & (distance > 1e-6)
        direction = np.divide(
            relative_position,
            distance[:, :, None],
            out=np.zeros_like(relative_position),
            where=distance[:, :, None] > 1e-6,
        )
        strength = np.clip((safe_distance[:, None] * 3.0 - distance) / (safe_distance[:, None] * 3.0), 0.0, None)
        repulsion = -np.sum(direction * (strength * close)[:, :, None], axis=1) * max_speed[:, None]

        relative_speed_sq = np.einsum("ijk,ijk->ij", relative_velocity, relative_velocity)
        moving = valid & (relative_speed_sq > 0.1)
        dot = np.einsum("ijk,ijk->ij", relative_position, relative_velocity)
        time_to_closest = np.divide(
            -dot,
            relative_speed_sq,
            out=np.zeros_like(relative_speed_sq),
            where=moving,
        )
        time_to_closest = np.clip(time_to_closest, 0.0, self.envelope.prediction_horizon_s)
        predicted = relative_position + relative_velocity * time_to_closest[:, :, None]
        predicted_distance = np.linalg.norm(predicted, axis=2)
        risky = moving & (time_to_closest > 0.0) & (predicted_distance < safe_distance[:, None]) & (predicted_distance > 1e-6)
        predicted_direction = np.divide(
            predicted,
            predicted_distance[:, :, None],
            out=np.zeros_like(predicted),
            where=predicted_distance[:, :, None] > 1e-6,
        )
        predicted_strength = (safe_distance[:, None] - predicted_distance) / safe_distance[:, None]
        repulsion -= np.sum(predicted_direction * (predicted_strength * risky)[:, :, None], axis=1) * max_speed[:, None] * 1.5
        return repulsion
