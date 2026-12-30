import math
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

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
    ROBOT_TOPICS,
    AUBO_USE_FAKE_JOINT_STATES,
    COLLISION_WALL,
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

    xacro_arguments = []
    for robot in supported_robots:
        if robot not in ROBOT_BASE_POSES:
            raise RuntimeError(f"ROBOT_BASE_POSES has no entry for Robot {robot}.")
        if robot not in ROBOT_MODELS:
            raise RuntimeError(f"ROBOT_MODELS has no entry for Robot {robot}.")
        if robot not in ROBOT_ROOT_LINKS:
            raise RuntimeError(f"ROBOT_ROOT_LINKS has no entry for Robot {robot}.")
        if robot not in ROBOT_TOOL_PARENT_LINKS:
            raise RuntimeError(
                f"ROBOT_TOOL_PARENT_LINKS has no entry for Robot {robot}."
            )

        model = ROBOT_MODELS[robot]
        if model != "aubo_i5":
            raise RuntimeError(
                f"Robot {robot} model '{model}' is not supported by the "
                "current AUBO i5 cell macro."
            )

        root_link = ROBOT_ROOT_LINKS[robot]
        if root_link != "world":
            raise RuntimeError(
                f"Robot {robot} root link must be 'world' in the shared-cell Xacro; "
                f"received '{root_link}'."
            )

        tool_parent = ROBOT_TOOL_PARENT_LINKS[robot]
        if tool_parent not in {
            "base_link", "shoulder_Link", "upperArm_Link", "foreArm_Link",
            "wrist1_Link", "wrist2_Link", "wrist3_Link",
        }:
            raise RuntimeError(
                f"Robot {robot} has an invalid AUBO i5 tool parent link: "
                f"'{tool_parent}'."
            )

        xyz, rpy_degrees = ROBOT_BASE_POSES[robot]
        xacro_arguments.extend([
            f"robot{robot}_enabled:={'true' if robot in active_robots else 'false'}",
            f"robot{robot}_x:={xyz[0]}",
            f"robot{robot}_y:={xyz[1]}",
            f"robot{robot}_z:={xyz[2]}",
            f"robot{robot}_roll:={math.radians(rpy_degrees[0])}",
            f"robot{robot}_pitch:={math.radians(rpy_degrees[1])}",
            f"robot{robot}_yaw:={math.radians(rpy_degrees[2])}",
            f"robot{robot}_tool_parent_link:={tool_parent}",
        ])

    xacro_path = PathJoinSubstitution([
        FindPackageShare("aubo_description"),
        "urdf", "xacro", "inc", "aubo_cell.xacro",
    ])
    command = [FindExecutable(name="xacro"), " ", xacro_path]
    for argument in xacro_arguments:
        command.extend([" ", argument])

    robot_description_content = Command(command)
    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str,
        )
    }

    # Generate the matching semantic model using the same enabled-robot set.
    srdf_path = PathJoinSubstitution([
        FindPackageShare("aubo_description"),
        "urdf", "xacro", "inc", "aubo_cell.srdf.xacro",
    ])
    semantic_command = [FindExecutable(name="xacro"), " ", srdf_path]
    for robot in supported_robots:
        semantic_command.extend([
            " ",
            f"robot{robot}_enabled:={'true' if robot in active_robots else 'false'}",
        ])
    robot_description_semantic_content = Command(semantic_command)
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_content,
            value_type=str,
        )
    }

    # Load MoveIt configuration under the parameter namespaces expected by Humble.
    config_dir = Path(get_package_share_directory("aubo_description")) / "config"
    kinematics_config = yaml.safe_load(
        (config_dir / "kinematics.yaml").read_text(encoding="utf-8")
    )
    joint_limits_config = yaml.safe_load(
        (config_dir / "joint_limits.yaml").read_text(encoding="utf-8")
    )
    ompl_config = yaml.safe_load(
        (config_dir / "ompl_planning.yaml").read_text(encoding="utf-8")
    )
    planning_pipelines_config = {
        "default_planning_pipeline": "ompl",
        "planning_pipelines": ["ompl"],
        "ompl": ompl_config,
    }

    # Run one independent planning server per active robot.
    # Each server owns its planning pipeline and serves its namespaced action.
    move_group_nodes = [
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            namespace=f"robot{robot}",
            output="both",
            parameters=[
                robot_description,
                robot_description_semantic,
                {"robot_description_kinematics": kinematics_config},
                {"robot_description_planning": joint_limits_config},
                planning_pipelines_config,
                # MoveIt is a planner only. The AUBO SDK remains the sole executor.
                {"allow_trajectory_execution": False},
                {
                    "publish_planning_scene": True,
                    "publish_geometry_updates": True,
                    "publish_state_updates": True,
                    "publish_transforms_updates": True,
                },
            ],
            remappings=[("/move_action", f"/robot{robot}/move_action")],
        )
        for robot in active_robots
    ]

    actions = [
        SetEnvironmentVariable(name="AUBO_RVIZ_ROBOTS", value=""),
        SetEnvironmentVariable(name="AUBO_RVIZ_ROBOT_IDS", value=",".join(str(robot) for robot in active_robots)),
        SetEnvironmentVariable(
            name="AUBO_RVIZ_MARKER_TOPICS",
            value=",".join(ROBOT_TOPICS[robot] for robot in active_robots),
        ),
        SetEnvironmentVariable(name="AUBO_RVIZ_TARGET_FRAME", value="world"),
        SetEnvironmentVariable(name="AUBO_RVIZ_CAMERA_DISTANCE", value="4.5"),
    ]

    # Fake joint states are opt-in for simulation only. Real mode receives
    # measured, prefixed joint names from the ARCS SDK bridge.
    if AUBO_USE_FAKE_JOINT_STATES:
        actions.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                name="joint_state_publisher",
                output="log",
                parameters=[robot_description],
            )
        )

    collision_wall_node = Node(
        package="aubo_description",
        executable="aubo_planning_scene_wall.py",
        name="planning_scene_wall",
        output="both",
        parameters=[{
            "enabled": COLLISION_WALL["enabled"],
            "active_robots": list(active_robots),
            "frame_id": COLLISION_WALL["frame_id"],
            "object_id": COLLISION_WALL["name"],
            "x_min": COLLISION_WALL["x_min"],
            "x_max": COLLISION_WALL["x_max"],
            "y_center": COLLISION_WALL["y_center"],
            "z_min": COLLISION_WALL["z_min"],
            "z_max": COLLISION_WALL["z_max"],
            "thickness": COLLISION_WALL["thickness"],
        }],
    )

    actions.extend([
        *move_group_nodes,
        collision_wall_node,
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="both",
            parameters=[robot_description],
        ),
        Node(
            package="aubo_description",
            executable="aubo_rviz_renderpanel_host",
            name="aubo_rviz_renderpanel_host",
            output="both",
            parameters=[
                robot_description,
                robot_description_semantic,
                {"robot_description_kinematics": kinematics_config},
            ],
        ),
    ])
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
