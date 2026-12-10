"""Launch a feature with its PX4 inputs routed to ``/atlas/feature/*`` for a test.

Athena applies these remaps from outside the feature, so a feature's own launch
files publish to PX4 as ordinary PX4 code and run unchanged after testing,
without Athena, Atlas or ``sim_bringup``. During a test every topic named in
``feature_topics`` is remapped from ``/fmu/in/<name>`` to
``/atlas/feature/<name>``, and the test's ``FlightSession`` forwards each
message to PX4 unless it is harmful.

The same file runs in Gazebo (from the ``sim_bringup`` package) and on the Pi
(copied into the test run's folder and launched by path). It must therefore
import nothing beyond ROS 2's own launch packages.

Arguments:
- ``application_package`` and ``application_launch_file`` name the feature launch.
- ``feature_topics`` is a comma-separated list of PX4 input topic names.
- Every other ``key:=value`` argument passes through to the feature launch.
"""

from __future__ import annotations

import re

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from ros2launch.api import get_share_file_path_from_package

TOPIC_NAME = re.compile(r"[a-z][a-z0-9_]*")


def feature_topic_names(value: str) -> list[str]:
    names = [name.strip() for name in value.split(",") if name.strip()]
    if not names or any(not TOPIC_NAME.fullmatch(name) for name in names):
        raise ValueError(f"feature_topics must list PX4 input topic names, got {value!r}")
    return names


def _application(context, *args, **kwargs):
    package = LaunchConfiguration("application_package").perform(context)
    launch_file = LaunchConfiguration("application_launch_file").perform(context)
    names = feature_topic_names(LaunchConfiguration("feature_topics").perform(context))
    path = get_share_file_path_from_package(package_name=package, file_name=launch_file)
    return [GroupAction([
        *(SetRemap(src=f"/fmu/in/{name}", dst=f"/atlas/feature/{name}") for name in names),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(path)),
    ])]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("application_package"),
        DeclareLaunchArgument("application_launch_file"),
        DeclareLaunchArgument("feature_topics"),
        OpaqueFunction(function=_application),
    ])
