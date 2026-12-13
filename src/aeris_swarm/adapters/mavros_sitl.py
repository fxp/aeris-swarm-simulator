from __future__ import annotations

import os
import time
from typing import Dict, Sequence

import numpy as np
import numpy.typing as npt

from ..models import SwarmState


class MavrosSITLAdapter:
    def __init__(self, external_ids: Sequence[int], battery_capacities_wh: Dict[int, float]) -> None:
        if os.environ.get("AERIS_SIMULATION_ONLY") != "1":
            raise RuntimeError("Set AERIS_SIMULATION_ONLY=1 before starting the local SITL adapter")
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
        from mavros_msgs.msg import State
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import BatteryState, NavSatFix

        self.rclpy = rclpy
        self.TwistStamped = TwistStamped
        self.CommandBool = CommandBool
        self.CommandTOL = CommandTOL
        self.SetMode = SetMode
        self.StreamRate = StreamRate
        self.external_ids = tuple(int(value) for value in external_ids)
        self.battery_capacities_wh = battery_capacities_wh
        self.node = rclpy.create_node("aeris_swarm_sitl_bridge")
        self.publishers = {}
        self.mode_clients = {}
        self.arm_clients = {}
        self.takeoff_clients = {}
        self.stream_clients = {}
        self.telemetry: Dict[int, Dict[str, np.ndarray | float]] = {}
        for slot, agent_id in enumerate(self.external_ids):
            namespace = f"/agent_{slot}/mavros"
            self.publishers[agent_id] = self.node.create_publisher(TwistStamped, f"{namespace}/setpoint_velocity/cmd_vel", 10)
            self.mode_clients[agent_id] = self.node.create_client(SetMode, f"{namespace}/set_mode")
            self.arm_clients[agent_id] = self.node.create_client(CommandBool, f"{namespace}/cmd/arming")
            self.takeoff_clients[agent_id] = self.node.create_client(CommandTOL, f"{namespace}/cmd/takeoff")
            self.stream_clients[agent_id] = self.node.create_client(StreamRate, f"{namespace}/set_stream_rate")
            self.node.create_subscription(
                Odometry,
                f"{namespace}/local_position/odom",
                lambda message, agent_id=agent_id: self._on_odometry(agent_id, message),
                qos_profile_sensor_data,
            )
            self.node.create_subscription(
                BatteryState,
                f"{namespace}/battery",
                lambda message, agent_id=agent_id: self._on_battery(agent_id, message),
                qos_profile_sensor_data,
            )
            self.node.create_subscription(
                NavSatFix,
                f"{namespace}/global_position/raw/fix",
                lambda message, agent_id=agent_id: self._on_gps(agent_id, message),
                qos_profile_sensor_data,
            )
            self.node.create_subscription(
                State,
                f"{namespace}/state",
                lambda message, agent_id=agent_id: self._on_state(agent_id, message),
                qos_profile_sensor_data,
            )

    def _on_odometry(self, agent_id: int, message) -> None:
        position = message.pose.pose.position
        velocity = message.twist.twist.linear
        entry = self.telemetry.setdefault(agent_id, {})
        entry["position"] = np.asarray([position.x, position.y, position.z])
        entry["velocity"] = np.asarray([velocity.x, velocity.y, velocity.z])
        orientation = message.pose.pose.orientation
        entry["orientation"] = np.asarray([orientation.w, orientation.x, orientation.y, orientation.z])

    def _on_battery(self, agent_id: int, message) -> None:
        if np.isfinite(message.percentage):
            self.telemetry.setdefault(agent_id, {})["battery_fraction"] = float(message.percentage)

    def _on_gps(self, agent_id: int, message) -> None:
        self.telemetry.setdefault(agent_id, {})["gps_fix"] = bool(message.status.status >= 0)

    def _on_state(self, agent_id: int, message) -> None:
        entry = self.telemetry.setdefault(agent_id, {})
        entry["connected"] = bool(message.connected)
        entry["armed"] = bool(message.armed)
        entry["mode"] = str(message.mode)

    def _wait_for_connection(self, timeout_s: float = 60.0) -> None:
        deadline = time.monotonic() + timeout_s
        stable_since = None
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            connected = all(self.telemetry.get(agent_id, {}).get("connected", False) for agent_id in self.external_ids)
            now = time.monotonic()
            if connected:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= 3.0:
                    return
            else:
                stable_since = None
        raise RuntimeError("SITL agents did not establish stable MAVLink connections")

    def _wait_until_ready(self, timeout_s: float = 90.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            ready = all(
                self.telemetry.get(agent_id, {}).get("connected", False)
                and self.telemetry.get(agent_id, {}).get("gps_fix", False)
                and "position" in self.telemetry.get(agent_id, {})
                for agent_id in self.external_ids
            )
            if ready:
                time.sleep(2.0)
                return
        raise RuntimeError("SITL agents did not reach connected GPS/position readiness")

    def _call(self, client, request) -> None:
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"SITL service unavailable: {client.srv_name}")
        future = client.call_async(request)
        self.rclpy.spin_until_future_complete(self.node, future, timeout_sec=30.0)
        if not future.done():
            raise RuntimeError(f"SITL service timed out: {client.srv_name}")
        response = future.result()
        if response is None:
            raise RuntimeError(f"SITL service returned no response: {client.srv_name}")
        for field_name in ("success", "mode_sent"):
            if hasattr(response, field_name) and not getattr(response, field_name):
                raise RuntimeError(f"SITL service rejected command: {client.srv_name}")

    def prepare(self, takeoff_altitude_m: float = 45.0) -> None:
        self._wait_for_connection()
        for agent_id in self.external_ids:
            for attempt in range(30):
                try:
                    self._call(
                        self.stream_clients[agent_id],
                        self.StreamRate.Request(stream_id=0, message_rate=10, on_off=True),
                    )
                    break
                except RuntimeError:
                    if attempt == 29:
                        raise
                    time.sleep(2.0)
        self._wait_until_ready()
        for agent_id in self.external_ids:
            for attempt in range(30):
                try:
                    self._call(self.mode_clients[agent_id], self.SetMode.Request(custom_mode="GUIDED"))
                    break
                except RuntimeError:
                    self.rclpy.spin_once(self.node, timeout_sec=0.1)
                    if self.telemetry.get(agent_id, {}).get("mode") == "GUIDED":
                        break
                    if attempt == 29:
                        raise
                    time.sleep(2.0)
            for attempt in range(120):
                try:
                    self._call(self.arm_clients[agent_id], self.CommandBool.Request(value=True))
                    break
                except RuntimeError:
                    if attempt == 119:
                        raise
                    time.sleep(2.0)
            request = self.CommandTOL.Request()
            request.altitude = float(takeoff_altitude_m)
            for attempt in range(30):
                try:
                    self._call(self.takeoff_clients[agent_id], request)
                    break
                except RuntimeError:
                    time.sleep(2.0)
                    self.rclpy.spin_once(self.node, timeout_sec=0.1)
                    altitude = self.telemetry.get(agent_id, {}).get("position", np.zeros(3))[2]
                    if altitude >= 1.0:
                        break
                    if attempt == 29:
                        raise
        self._wait_for_takeoff(takeoff_altitude_m)

    def _wait_for_takeoff(self, altitude_m: float, timeout_s: float = 90.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            if all(
                self.telemetry.get(agent_id, {}).get("position", np.zeros(3))[2] >= altitude_m - 2.0
                for agent_id in self.external_ids
            ):
                return
        raise RuntimeError("SITL agents did not reach takeoff altitude")

    def apply(self, state: SwarmState, commands: npt.NDArray[np.float64]) -> None:
        self.rclpy.spin_once(self.node, timeout_sec=0.0)
        for agent_id in self.external_ids:
            message = self.TwistStamped()
            message.header.stamp = self.node.get_clock().now().to_msg()
            message.header.frame_id = "map"
            message.twist.linear.x = float(commands[agent_id, 0])
            message.twist.linear.y = float(commands[agent_id, 1])
            message.twist.linear.z = float(commands[agent_id, 2])
            self.publishers[agent_id].publish(message)
            telemetry = self.telemetry.get(agent_id, {})
            if "position" in telemetry:
                state.positions[agent_id] = telemetry["position"]
            if "velocity" in telemetry:
                state.velocities[agent_id] = telemetry["velocity"]
            if "orientation" in telemetry:
                state.orientations[agent_id] = telemetry["orientation"]
            if "battery_fraction" in telemetry:
                state.battery_wh[agent_id] = float(telemetry["battery_fraction"]) * self.battery_capacities_wh[agent_id]

    def close(self) -> None:
        self.node.destroy_node()
