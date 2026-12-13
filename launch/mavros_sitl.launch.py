from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    description = LaunchDescription()
    for agent_id in range(2):
        description.add_action(Node(
            package="mavros",
            executable="mavros_node",
            namespace=f"agent_{agent_id}",
            output="screen",
            parameters=[{
                "fcu_url": f"tcp://127.0.0.1:{5760 + 10 * agent_id}",
                "target_system_id": agent_id + 1,
                "system_id": 255,
                "component_id": 1,
                "plugin_allowlist": [
                    "command", "global_position", "local_position",
                    "setpoint_velocity", "sys_status", "sys_time",
                ],
                "plugin_denylist": ["distance_sensor"],
            }],
        ))
    return description
