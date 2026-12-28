from pathlib import Path
import math
import sys

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# The Operator Station is a workspace-level Python package, not a ROS package.
# Load its single source of robot activation and installation-pose settings.
WORKSPACE_ROOT = Path.home() / "aubo_ws"
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

from aubo_station.config import ACTIVE_ROBOTS, ROBOT_BASE_POSES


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

    xacro_command = [
        FindExecutable(name="xacro"),
        " ",
        PathJoinSubstitution([
            FindPackageShare("aubo_description"),
            "urdf", "xacro", "inc", "aubo_cell.xacro"
        ]),
    ]
    for robot in supported_robots:
        enabled = robot in active_robots
        pose = ROBOT_BASE_POSES[robot]
        xyz, rpy_degrees = pose
        values = (
            ("enabled", "true" if enabled else "false"),
            ("x", xyz[0]), ("y", xyz[1]), ("z", xyz[2]),
            ("roll", math.radians(rpy_degrees[0])),
            ("pitch", math.radians(rpy_degrees[1])),
            ("yaw", math.radians(rpy_degrees[2])),
        )
        for key, value in values:
            xacro_command.extend([
                " ", f"robot{robot}_{key}:=", str(value)
            ])

    robot_description_content = Command(xacro_command)
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str,
        )
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="log",
        parameters=[robot_description],
    )
    rviz_host = Node(
        package="aubo_description",
        executable="aubo_rviz_renderpanel_host",
        name="aubo_rviz_renderpanel_host",
        output="both",
        parameters=[robot_description],
    )
    return [
        SetEnvironmentVariable(
            name="AUBO_RVIZ_TARGET_FRAME",
            value="world",
        ),
        SetEnvironmentVariable(
            name="AUBO_RVIZ_CAMERA_DISTANCE",
            value="4.5",
        ),
        robot_state_publisher,
        joint_state_publisher,
        rviz_host,
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
