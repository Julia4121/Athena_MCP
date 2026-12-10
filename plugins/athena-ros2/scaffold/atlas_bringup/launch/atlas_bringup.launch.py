from atlas_bringup.config import DASHBOARD_POSE_TOPIC_DEFAULT
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pose_topic = LaunchConfiguration("pose_topic")
    return LaunchDescription([
        DeclareLaunchArgument("pose_topic", default_value=DASHBOARD_POSE_TOPIC_DEFAULT),
        Node(package="vicon_velocity_estimator", executable="pose-velocity-estimator",
             name="atlas_vicon_velocity_estimator", output="log",
             parameters=[{"pose_topic": pose_topic, "velocity_topic": "/vicon/tas/velocity"}]),
        Node(package="atlas_bringup", executable="atlas_dashboard_bridge",
             name="atlas_dashboard_bridge", output="log",
             parameters=[{"pose_topic": pose_topic,
                          "vehicle_control_mode_topic": "/fmu/out/vehicle_control_mode"}]),
    ])
