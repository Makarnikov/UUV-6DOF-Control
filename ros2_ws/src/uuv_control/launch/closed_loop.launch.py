"""Start the standalone Exercise A closed-loop Gazebo demonstration."""

import atexit
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def create_simulator(context, world):
    if LaunchConfiguration("tilted").perform(context) == "true":
        tree = ET.parse(world)
        pose = tree.find("./world/model[@name='uuv']/pose")
        values = pose.text.split()
        # ENU/FLU pitch has the opposite sign to NED/FRD pitch.
        values[3:5] = [str(math.radians(15)), str(math.radians(10))]
        pose.text = " ".join(values)
        with tempfile.NamedTemporaryFile(suffix=".sdf", delete=False) as tmp:
            world = Path(tmp.name)
            atexit.register(world.unlink, missing_ok=True)
            tree.write(tmp, encoding="utf-8")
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
    use_ros2_control = LaunchConfiguration("use_ros2_control")
    direct_commands = PythonExpression(["'", use_ros2_control, "' == 'false'"])
    manager = Node(
        package="controller_manager", executable="ros2_control_node", namespace="uuv",
        parameters=[str(share / "config/ros2_control.yaml")], output="screen",
        condition=IfCondition(use_ros2_control),
    )
    description = Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace="uuv",
        parameters=[{"robot_description": (share / "config/thruster_interfaces.urdf").read_text()}],
        condition=IfCondition(use_ros2_control),
    )
    spawner = Node(
        package="controller_manager", executable="spawner", namespace="uuv",
        arguments=["thruster_forward", "--controller-manager", "/uuv/controller_manager",
                   "--controller-ros-args", "--remap ~/commands:=/uuv/thruster_forces"],
        condition=IfCondition(use_ros2_control),
        output="screen",
    )
    controller = Node(
        package="uuv_control",
        executable="stabilization_node",
        namespace="uuv",
        parameters=[LaunchConfiguration("config"), {
            "publish_actuator_commands": ParameterValue(direct_commands, value_type=bool)
        }],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=str(share / "config/stabilization.yaml")),
        DeclareLaunchArgument("tilted", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("iterations", default_value="0"),
        DeclareLaunchArgument("use_ros2_control", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("failed_thruster", default_value="0"),
        SetEnvironmentVariable("GZ_PARTITION", f"uuv_launch_{os.getpid()}"),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path),
        bridge,
        description,
        manager,
        spawner,
        controller,
        OpaqueFunction(function=create_simulator, args=[share / "worlds/closed_loop.sdf"]),
    ])
