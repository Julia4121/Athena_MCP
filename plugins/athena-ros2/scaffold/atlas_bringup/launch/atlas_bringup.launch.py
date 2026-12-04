from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="vicon_velocity_estimator", executable="pose-velocity-estimator",
             name="atlas_vicon_velocity_estimator", output="log",
             parameters=[{"pose_topic": "/vicon/tas/tas", "velocity_topic": "/vicon/tas/velocity"}]),
        Node(package="atlas_bringup", executable="atlas_dashboard_bridge",
             name="atlas_dashboard_bridge", output="log",
             parameters=[{"pose_topic": "/vicon/tas/tas",
                          "vehicle_control_mode_topic": "/fmu/out/vehicle_control_mode"}]),
    ])
