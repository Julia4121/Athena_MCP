"""Launch an application with its PX4 control inputs routed through Atlas's feature guard.

Simulation-only Gazebo tests use this wrapper so app authors write ordinary PX4
code: every control, command and external-mode topic the application publishes
under ``/fmu/in/*`` is remapped to ``/atlas/feature/*``. The test's
``FlightSession`` (``FlightPolicy.open()``) forwards them to PX4, so the app's
inputs reach PX4 only while a session is open. Sensor and estimator inputs are
not remapped: the Open policy forwards them anyway.

Arguments: ``application_package`` and ``application_launch_file`` name the
application launch; every other ``key:=value`` argument passes through to it.
"""

from __future__ import annotations

from atlas_bringup.feature_guard import SIMULATION_FEATURE_TOPICS, feature_remaps
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap
from ros2launch.api import get_share_file_path_from_package


def _application(context, *args, **kwargs):
    package = LaunchConfiguration("application_package").perform(context)
    launch_file = LaunchConfiguration("application_launch_file").perform(context)
    path = get_share_file_path_from_package(package_name=package, file_name=launch_file)
    return [
        GroupAction([
            *(SetRemap(src=source, dst=target) for source, target in feature_remaps(SIMULATION_FEATURE_TOPICS)),
            IncludeLaunchDescription(AnyLaunchDescriptionSource(path)),
        ]),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("application_package"),
        DeclareLaunchArgument("application_launch_file"),
        OpaqueFunction(function=_application),
    ])
