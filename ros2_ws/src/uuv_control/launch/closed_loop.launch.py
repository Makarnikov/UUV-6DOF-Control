"""Start the standalone Exercise A closed-loop Gazebo demonstration."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def create_simulator(context, world):
    command = ["gz", "sim", "-r"]
    if LaunchConfiguration("headless").perform(context).lower() == "true":
        command.append("-s")
    steps = int(LaunchConfiguration("iterations").perform(context))
    if steps < 0:
        raise ValueError("iterations must be nonnegative")
    if steps:
        command.extend(["--iterations", str(steps)])
    channel = int(LaunchConfiguration("failed_thruster").perform(context))
    if channel not in range(9):
        raise ValueError("failed_thruster must be between 0 and 8")
    sim = ExecuteProcess(
        cmd=command + [str(world)],
        additional_env={"UUV_FAIL_THRUSTER": str(channel)},
        output="screen",
    )
    on_exit = RegisterEventHandler(
        OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown(reason="Gazebo exited"))])
    )
    return [on_exit, sim]


def generate_launch_description():
    share = Path(get_package_share_directory("uuv_control"))
    plugin = Path(get_package_prefix("uuv_control")) / "lib"
    plugin_path = os.pathsep.join(filter(None, (str(plugin), os.environ.get(
        "GZ_SIM_SYSTEM_PLUGIN_PATH"
    ))))
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/uuv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/uuv/actuator_commands@actuator_msgs/msg/Actuators]gz.msgs.Actuators",
            "/uuv/failed_thruster@std_msgs/msg/Int32[gz.msgs.Int32",
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        output="screen",
    )
    controller = Node(
        package="uuv_control",
        executable="stabilization_node",
        namespace="uuv",
        parameters=[LaunchConfiguration("config")],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config/stabilization.yaml")),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("iterations", default_value="0"),
        DeclareLaunchArgument("failed_thruster", default_value="0"),
        SetEnvironmentVariable("GZ_PARTITION", f"uuv_launch_{os.getpid()}"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
        bridge,
        controller,
        OpaqueFunction(function=create_simulator, args=[share / "worlds/closed_loop.sdf"]),
    ])
