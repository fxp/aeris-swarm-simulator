from __future__ import annotations

import gzip
import json
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, TextIO

import numpy as np

from .models import FlightMode, Team
from .simulation import Simulation


class ReplayWriter:
    def __init__(self, path: Path, simulation: Simulation, sample_period_s: float, runtime: str) -> None:
        if sample_period_s <= 0:
            raise ValueError("Replay sample period must be positive")
        self.path = path
        self.simulation = simulation
        self.sample_period_s = sample_period_s
        self.next_capture_s = sample_period_s
        self.last_capture_s = 0.0
        self.closed = False
        self.frame_count = 0
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.stream: TextIO = gzip.open(path, "wt", encoding="utf-8")
        state = simulation.state
        config = simulation.config
        red = state.teams == Team.RED
        self.capacities = np.asarray([simulation.specs[int(index)].battery_wh for index in state.spec_indices])
        self.red = red
        self.metadata: Dict[str, Any] = {
            "kind": "metadata",
            "format": "aeris-formal-replay",
            "version": 1,
            "recorded_at": datetime.now(timezone.utc).isoformat(),
            "source": "AERIS formal simulation state",
            "runtime": runtime,
            "llm": simulation.llm.metrics() if simulation.llm is not None else None,
            "vision": simulation.vision.metrics() if simulation.vision is not None else None,
            "dynamics_model": "six_dof_rigid_body",
            "fidelity": "mixed" if config.high_fidelity_per_team else "task-level",
            "scenario": config.name,
            "seed": config.seed,
            "duration_s": config.duration_s,
            "time_step_s": config.time_step_s,
            "control_period_s": config.control_period_s,
            "sample_period_s": sample_period_s,
            "red_count": config.red_count,
            "blue_count": config.blue_count,
            "squads_per_team": config.squads_per_team,
            "high_fidelity_per_team": config.high_fidelity_per_team,
            "wind_mps": config.wind_mps.tolist(),
            "communication": config.communication,
            "teams": state.teams.astype(int).tolist(),
            "external_agents": np.flatnonzero(state.external).astype(int).tolist(),
            "airframes": [asdict(spec) for spec in simulation.specs],
        }
        self._write(self.metadata)
        self.capture()

    def _write(self, record: Dict[str, Any]) -> None:
        self.stream.write(json.dumps(record, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n")

    def capture(self) -> None:
        state = self.simulation.state
        battery_percent = 100.0 * state.battery_wh / self.capacities
        red_active = int(np.sum(self.red & state.active))
        blue_active = int(np.sum(~self.red & state.active))
        summary = self.simulation.summary()
        record = {
            "kind": "frame",
            "time_s": round(state.time_s, 3),
            "positions": state.positions.round(3).tolist(),
            "velocities": state.velocities.round(3).tolist(),
            "orientations": state.orientations.round(5).tolist(),
            "thrust_n": state.thrust_n.round(3).tolist(),
            "battery_percent": battery_percent.round(2).tolist(),
            "modes": state.modes.astype(int).tolist(),
            "stats": {
                **summary,
                "red_battery_percent": round(float(np.mean(battery_percent[self.red])), 3),
                "blue_battery_percent": round(float(np.mean(battery_percent[~self.red])), 3),
                "blue_disabled": int(np.sum(~self.red & (state.modes == FlightMode.DISABLED))),
                "tracking": int(np.sum(state.modes == FlightMode.TRACK)),
                "red_active": red_active,
                "blue_active": blue_active,
                "finished": self.simulation.finished,
            },
        }
        self._write(record)
        self.frame_count += 1
        self.last_capture_s = state.time_s

    def after_step(self) -> None:
        if self.simulation.state.time_s + 1e-9 >= self.next_capture_s:
            self.capture()
            self.next_capture_s += self.sample_period_s

    def close(self) -> None:
        if self.closed:
            return
        if abs(self.simulation.state.time_s - self.last_capture_s) > 1e-9:
            self.capture()
        self._write({"kind": "events", "events": self.simulation.events})
        self.stream.close()
        self.closed = True
