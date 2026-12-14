from __future__ import annotations

import argparse
import json
import time
from dataclasses import replace
from pathlib import Path

from .models import load_airframes
from .simulation import ScenarioConfig, Simulation


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the AERIS mixed-fidelity swarm simulation")
    parser.add_argument("--scenario", type=Path, default=Path("config/scenario.yaml"))
    parser.add_argument("--airframes", type=Path, default=Path("config/airframes.yaml"))
    parser.add_argument("--max-steps", type=int)
    parser.add_argument("--progress", action="store_true")
    parser.add_argument("--export", type=Path)
    parser.add_argument("--trace", type=Path, help="Write a gzip-compressed formal replay trajectory")
    parser.add_argument("--trace-period", type=float, default=0.2, help="Replay sampling period in seconds")
    parser.add_argument("--strict-physics", action="store_true", help="Fail on physical envelope, collision or energy balance violations")
    parser.add_argument("--ros2", action="store_true", help="Connect external agents to local MAVROS SITL namespaces")
    parser.add_argument("--prepare-sitl", action="store_true", help="Arm and take off local SITL agents")
    parser.add_argument("--high-fidelity", type=int, help="Override high-fidelity agents per team")
    parser.add_argument("--llm-model", help="Local or OpenAI-compatible model name; offline-contract is an explicit test double")
    parser.add_argument("--llm-endpoint", default="http://127.0.0.1:11434/api/chat")
    parser.add_argument("--llm-workers", type=int, default=2)
    parser.add_argument("--llm-timeout", type=float, default=45.0)
    parser.add_argument("--llm-bootstrap", action="store_true", help="Require valid LLM commands for every agent before starting")
    parser.add_argument("--vision", action="store_true", help="Use camera-image detection, optical flow and CV-lock engagement")
    args = parser.parse_args()

    config = ScenarioConfig.load(args.scenario)
    if args.high_fidelity is not None:
        if args.high_fidelity < 0:
            parser.error("--high-fidelity must be non-negative")
        config = replace(config, high_fidelity_per_team=args.high_fidelity)
    if args.llm_workers < 1:
        parser.error("--llm-workers must be positive")
    if args.llm_bootstrap and not args.llm_model:
        parser.error("--llm-bootstrap requires --llm-model")
    llm = None
    specs = load_airframes(args.airframes)
    if args.llm_model:
        from .llm import LLMConfig, LLMDecisionEngine

        llm_config = LLMConfig(
            model=args.llm_model,
            endpoint=args.llm_endpoint,
            timeout_s=args.llm_timeout,
            workers=args.llm_workers,
        )
        llm = LLMDecisionEngine(llm_config, [specs[config.red_airframe], specs[config.blue_airframe]])
    vision = None
    if args.vision:
        try:
            from .vision import VisionSystem
        except ImportError as error:
            parser.error(f"CV support requires the vision extra: {error}")
        vision = VisionSystem([specs[config.red_airframe], specs[config.blue_airframe]], config.seed + 3)
    simulation = Simulation(config, specs, llm, vision)
    if args.trace_period <= 0:
        parser.error("--trace-period must be positive")
    adapter = None
    rclpy = None
    if args.ros2:
        if config.high_fidelity_per_team < 1:
            parser.error("--ros2 requires high_fidelity_per_team >= 1")
        import rclpy
        from .adapters.mavros_sitl import MavrosSITLAdapter

        rclpy.init()
        external_ids = [index for index, external in enumerate(simulation.state.external) if external]
        capacities = {index: simulation.specs[int(simulation.state.spec_indices[index])].battery_wh for index in external_ids}
        adapter = MavrosSITLAdapter(external_ids, capacities)
    replay = None
    runtime = (
        "Gazebo Harmonic / ArduPilot Copter 4.6.3 SITL / ROS 2 Jazzy / MAVROS"
        if args.ros2
        else "Python task-level dynamics / distributed autonomy"
    )
    try:
        if adapter is not None and args.prepare_sitl:
            adapter.prepare()
        if llm is not None and args.llm_bootstrap:
            llm.bootstrap(simulation.state, simulation.squads, simulation.controller.tasks(), simulation.homes)
        if args.trace is not None:
            from .replay import ReplayWriter

            replay = ReplayWriter(args.trace, simulation, args.trace_period, runtime)
        started = time.perf_counter()
        steps = 0
        next_progress = 10.0
        while not simulation.finished and (args.max_steps is None or steps < args.max_steps):
            simulation.step(adapter)
            if replay is not None:
                replay.after_step()
            steps += 1
            if adapter is not None:
                remaining = started + simulation.state.time_s - time.perf_counter()
                if remaining > 0:
                    time.sleep(remaining)
            if args.progress and simulation.state.time_s >= next_progress:
                print(json.dumps(simulation.summary(), ensure_ascii=False), flush=True)
                next_progress += 10.0
        elapsed = time.perf_counter() - started
        if args.strict_physics:
            simulation.physics.validate(simulation.state)
        result = {
            **simulation.summary(),
            "steps": steps,
            "wall_time_s": round(elapsed, 3),
            "real_time_factor": round(simulation.state.time_s / elapsed, 3) if elapsed > 0 else 0.0,
        }
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if args.export:
            args.export.parent.mkdir(parents=True, exist_ok=True)
            args.export.write_text(json.dumps({"summary": result, "events": simulation.events}, indent=2), encoding="utf-8")
        if replay is not None:
            print(f"Formal replay: {args.trace} ({replay.frame_count} frames)", flush=True)
    finally:
        if replay is not None:
            replay.close()
        if adapter is not None:
            adapter.close()
        if rclpy is not None:
            rclpy.shutdown()
        simulation.close()


if __name__ == "__main__":
    main()
