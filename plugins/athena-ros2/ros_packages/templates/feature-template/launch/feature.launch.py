"""Start the feature with its YAML defaults. Gazebo passes use_sim_time:=true; the Pi keeps false."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        # Default false: nothing publishes /clock on the vehicle, and ROS-time timers would never fire.
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Follow Gazebo's /clock"),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([FindPackageShare("athena_feature_template"), "config", "pose_node.yaml"]),
            description="Parameter file for the feature node",
        ),
        Node(
            package="athena_feature_template",
            executable="pose_node",
            name="feature_pose",
            output="screen",
            parameters=[
                LaunchConfiguration("params_file"),
                {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)},
            ],
        ),
    ])
