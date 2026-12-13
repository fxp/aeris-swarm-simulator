from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
import rclpy

from aeris_swarm.adapters.mavros_sitl import MavrosSITLAdapter
from aeris_swarm.dynamics import RigidBodyDynamics
from aeris_swarm.models import SwarmState, load_airframes


def reference_response(specs, spec_index: int, command_mps: float, steps: int) -> np.ndarray:
    dynamics = RigidBodyDynamics(specs)
    state = SwarmState.allocate(1)
    state.spec_indices[0] = spec_index
    state.positions[0, 2] = 45.0
    state.battery_wh[0] = specs[spec_index].battery_wh
    values = []
    for step in range(steps):
        command = np.asarray([[command_mps if step < steps // 2 else 0.0, 0.0, 0.0]])
        dynamics.step(state, command, np.zeros(3), 0.05)
        values.append(float(state.velocities[0, 0]))
    return np.asarray(values)


def metrics(values: np.ndarray, command_mps: float) -> dict:
    half = values.size // 2
    target = command_mps * (1.0 - np.exp(-1.0))
    rising = np.flatnonzero(values[:half] >= target)
    stopping = np.flatnonzero(np.abs(values[half:]) <= 0.5)
    return {
        "t63_s": round(float((rising[0] + 1) * 0.05), 2) if rising.size else None,
        "speed_at_switch_mps": round(float(np.mean(values[half - 20 : half])), 2),
        "peak_speed_mps": round(float(np.max(values[:half])), 2),
        "stop_time_s": round(float((stopping[0] + 1) * 0.05), 2) if stopping.size else None,
    }


def main() -> None:
    command_mps = 10.0
    steps = 400
    spec_map = load_airframes(Path("config/airframes.yaml"))
    specs = [spec_map["matrice_350_rtk"], spec_map["mavic_3e"]]
    references = {0: reference_response(specs, 0, command_mps, steps), 600: reference_response(specs, 1, command_mps, steps)}
    state = SwarmState.allocate(1200)
    state.spec_indices[600:] = 1
    rclpy.init()
    adapter = MavrosSITLAdapter([0, 600], {0: specs[0].battery_wh, 600: specs[1].battery_wh})
    actual = {0: [], 600: []}
    try:
        adapter.prepare(45.0)
        commands = np.zeros((state.count, 3))
        commands[[0, 600], 0] = command_mps
        started = time.perf_counter()
        for step in range(steps):
            if step == steps // 2:
                commands[[0, 600], 0] = 0.0
            adapter.apply(state, commands)
            for agent_id in actual:
                actual[agent_id].append(float(state.velocities[agent_id, 0]))
            remaining = started + (step + 1) * 0.05 - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
    finally:
        adapter.close()
        rclpy.shutdown()
    results = []
    for agent_id in (0, 600):
        actual_values = np.asarray(actual[agent_id])
        reference_values = references[agent_id]
        actual_metrics = metrics(actual_values, command_mps)
        if actual_metrics["t63_s"] is None or actual_metrics["speed_at_switch_mps"] < 5.0:
            raise RuntimeError(f"SITL agent {agent_id} did not track the velocity step")
        results.append({
            "agent_id": agent_id,
            "reference": metrics(reference_values, command_mps),
            "sitl": actual_metrics,
            "rmse_mps": round(float(np.sqrt(np.mean((actual_values - reference_values) ** 2))), 3),
        })
    print(json.dumps({"sitl_airframe": "ArduPilot Iris proxy", "results": results}, indent=2))


if __name__ == "__main__":
    main()
