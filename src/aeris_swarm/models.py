from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path
from typing import Dict, Optional

import numpy as np
import numpy.typing as npt
import yaml


class Team(IntEnum):
    RED = 0
    BLUE = 1


class FlightMode(IntEnum):
    LAUNCH = 0
    TRANSIT = 1
    SEARCH = 2
    TRACK = 3
    RETURN = 4
    HOLD = 5
    COMPLETE = 6
    DISABLED = 7


class TaskKind(IntEnum):
    SURVEY = 0
    SCREEN = 1
    OBSERVE = 2


@dataclass(frozen=True)
class DroneSpec:
    key: str
    manufacturer: str
    model: str
    source: str
    mass_kg: float
    max_takeoff_mass_kg: float
    wheelbase_m: float
    max_horizontal_speed_mps: float
    max_ascent_mps: float
    max_descent_mps: float
    max_wind_mps: float
    battery_wh: float
    manufacturer_endurance_min: float
    obstacle_sensor_range_m: float
    max_acceleration_mps2: float
    operational_acceleration_mps2: float
    operational_deceleration_mps2: float
    drag_area_m2: float
    companion_compute_power_w: float
    companion_compute_mass_kg: float
    cooperative_sensor_range_m: float
    radio_range_m: float
    max_thrust_to_weight: float
    max_tilt_deg: float
    rotor_radius_m: float
    thrust_time_constant_s: float
    attitude_time_constant_s: float
    figure_of_merit: float
    motor_efficiency: float
    navigation_position_sigma_m: float
    navigation_filter_tau_s: float

    @property
    def nominal_cruise_power_w(self) -> float:
        return self.battery_wh * 60.0 / self.manufacturer_endurance_min

    @property
    def simulated_takeoff_mass_kg(self) -> float:
        return self.mass_kg + self.companion_compute_mass_kg


@dataclass(frozen=True)
class Task:
    task_id: int
    team: Team
    kind: TaskKind
    position: npt.NDArray[np.float64]
    radius_m: float
    value: float
    created_at: float
    expires_at: float
    velocity: npt.NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))


@dataclass
class Squad:
    squad_id: int
    team: Team
    member_ids: npt.NDArray[np.int32]
    leader_id: int
    task_id: Optional[int] = None
    formation_offset: npt.NDArray[np.float64] = field(default_factory=lambda: np.zeros(3))


@dataclass(frozen=True)
class AgentCommand:
    velocity_mps: npt.NDArray[np.float64]
    mode: FlightMode
    task_id: Optional[int]


@dataclass
class SwarmState:
    positions: npt.NDArray[np.float64]
    velocities: npt.NDArray[np.float64]
    teams: npt.NDArray[np.int8]
    spec_indices: npt.NDArray[np.int8]
    battery_wh: npt.NDArray[np.float64]
    modes: npt.NDArray[np.int8]
    task_ids: npt.NDArray[np.int32]
    squad_ids: npt.NDArray[np.int16]
    external: npt.NDArray[np.bool_]
    orientations: npt.NDArray[np.float64]
    angular_velocities: npt.NDArray[np.float64]
    thrust_n: npt.NDArray[np.float64]
    accelerations: npt.NDArray[np.float64]
    time_s: float = 0.0

    @classmethod
    def allocate(cls, count: int) -> "SwarmState":
        return cls(
            positions=np.zeros((count, 3), dtype=np.float64),
            velocities=np.zeros((count, 3), dtype=np.float64),
            teams=np.zeros(count, dtype=np.int8),
            spec_indices=np.zeros(count, dtype=np.int8),
            battery_wh=np.zeros(count, dtype=np.float64),
            modes=np.full(count, FlightMode.LAUNCH, dtype=np.int8),
            task_ids=np.full(count, -1, dtype=np.int32),
            squad_ids=np.full(count, -1, dtype=np.int16),
            external=np.zeros(count, dtype=np.bool_),
            orientations=np.tile(np.asarray([1.0, 0.0, 0.0, 0.0]), (count, 1)),
            angular_velocities=np.zeros((count, 3), dtype=np.float64),
            thrust_n=np.zeros(count, dtype=np.float64),
            accelerations=np.zeros((count, 3), dtype=np.float64),
        )

    @property
    def count(self) -> int:
        return int(self.teams.shape[0])

    @property
    def active(self) -> npt.NDArray[np.bool_]:
        return self.modes != FlightMode.DISABLED


def load_airframes(path: Path) -> Dict[str, DroneSpec]:
    with path.open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream)
    result: Dict[str, DroneSpec] = {}
    for key, values in raw.items():
        estimated = values.pop("estimated")
        result[key] = DroneSpec(key=key, **values, **estimated)
    return result


def clamp_norm(vectors: npt.NDArray[np.float64], limits: npt.ArrayLike) -> npt.NDArray[np.float64]:
    values = np.asarray(vectors, dtype=np.float64)
    scalar = values.ndim == 1
    rows = values.reshape(1, 3) if scalar else values
    bounds = np.broadcast_to(np.asarray(limits, dtype=np.float64), (rows.shape[0],))
    norms = np.linalg.norm(rows, axis=1)
    scale = np.minimum(1.0, bounds / np.maximum(norms, 1e-9))
    clipped = rows * scale[:, None]
    return clipped[0] if scalar else clipped
