import math
import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

WORKSPACE_ROOT = Path.home() / "aubo_ws"
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

from aubo_station.config import (
    ACTIVE_ROBOTS,
    ROBOT_BASE_POSES,
    ROBOT_MODELS,
    ROBOT_ROOT_LINKS,
    ROBOT_TOOL_PARENT_LINKS,
)


def _launch_setup(context, *args, **kwargs):
    supported_robots = (1, 2, 3)
    active_robots = tuple(int(robot) for robot in ACTIVE_ROBOTS)
    if not active_robots:
        raise RuntimeError("ACTIVE_ROBOTS must contain at least one robot.")
    if len(set(active_robots)) != len(active_robots) or any(
        robot not in supported_robots for robot in active_robots
    ):
        raise RuntimeError(
            "ACTIVE_ROBOTS must contain unique robot numbers from (1, 2, 3)."
        )

    actions = [
        SetEnvironmentVariable(
            name="AUBO_RVIZ_ROBOTS",
            value=",".join(str(robot) for robot in active_robots),
        ),
        SetEnvironmentVariable(name="AUBO_RVIZ_TARGET_FRAME", value="world"),
        SetEnvironmentVariable(name="AUBO_RVIZ_CAMERA_DISTANCE", value="4.5"),
    ]

    xacro_path = PathJoinSubstitution([
        FindPackageShare("aubo_description"),
        "urdf", "xacro", "inc", "aubo_cell.xacro",
    ])

    for robot in active_robots:
        model = ROBOT_MODELS[robot]
        tool_parent = ROBOT_TOOL_PARENT_LINKS[robot]
        root_link = ROBOT_ROOT_LINKS[robot]
        xyz, rpy_degrees = ROBOT_BASE_POSES[robot]
        prefix = f"robot{robot}_"

        robot_description_content = Command([
            FindExecutable(name="xacro"),
            " ",
            xacro_path,
            " ",
            "robot_model:=", model,
            " ",
            "tool_parent_link:=", tool_parent,
        ])
        robot_description = {
            "robot_description": ParameterValue(
                robot_description_content,
                value_type=str,
            )
        }

        actions.append(Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=f"robot{robot}",
            name="robot_state_publisher",
            output="both",
            parameters=[
                robot_description,
                {"frame_prefix": prefix},
            ],
        ))
        actions.append(Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            namespace=f"robot{robot}",
            name="joint_state_publisher",
            output="log",
            parameters=[robot_description],
        ))
        actions.append(Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"robot{robot}_world_transform",
            output="log",
            arguments=[
                "--x", str(xyz[0]),
                "--y", str(xyz[1]),
                "--z", str(xyz[2]),
                "--roll", str(math.radians(rpy_degrees[0])),
                "--pitch", str(math.radians(rpy_degrees[1])),
                "--yaw", str(math.radians(rpy_degrees[2])),
                "--frame-id", "world",
                "--child-frame-id", prefix + root_link,
            ],
        ))

    actions.append(Node(
        package="aubo_description",
        executable="aubo_rviz_renderpanel_host",
        name="aubo_rviz_renderpanel_host",
        output="both",
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
