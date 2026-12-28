from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    robot_model = LaunchConfiguration("robot_model")
    transmission_hw_interface = LaunchConfiguration("transmission_hw_interface")
    use_joint_state_gui = LaunchConfiguration("use_joint_state_gui")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare("aubo_description"), "urdf", "xacro", "inc", "aubo.xacro"]
            ),
            " ",
            "robot_model:=",
            robot_model,
            " ",
            "transmission_hw_interface:=",
            transmission_hw_interface,
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(
            robot_description_content,
            value_type=str
        )
    }

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=["0", "0", "0", "0", "0", "0", "world", "base_link"],
    )
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )
    joint_state_publisher_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="log",
        condition=UnlessCondition(use_joint_state_gui),
        parameters=[robot_description],
    )
    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="log",
        condition=IfCondition(use_joint_state_gui),
        parameters=[robot_description],
    )
    rviz_host_node = Node(
        package="aubo_description",
        executable="aubo_rviz_renderpanel_host",
        name="aubo_rviz_renderpanel_host",
        output="both",
        parameters=[robot_description],
    )
    return [
        static_tf_node,
        robot_state_publisher_node,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_host_node,
    ]


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_model",
            default_value="aubo_i5",
            description="Robot model to visualize, for example aubo_i5 or aubo_C3.",
        ),
        DeclareLaunchArgument(
            "transmission_hw_interface",
            default_value="hardware_interface/PositionJointInterface",
            description="Hardware interface inserted into the generated robot description.",
        ),
        DeclareLaunchArgument(
            "use_joint_state_gui",
            default_value="false",
            description="Whether to start joint_state_publisher_gui instead of joint_state_publisher.",
        ),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
