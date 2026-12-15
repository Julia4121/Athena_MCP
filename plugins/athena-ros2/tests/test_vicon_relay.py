"""The simulated Vicon relay publishes the drone model's Gazebo world pose."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros_packages" / "sim_bringup"))

try:
    from builtin_interfaces.msg import Time
    from gz.msgs10.pose_v_pb2 import Pose_V
except ImportError:
    pytest.skip("Needs the container's ROS and Gazebo Python bindings", allow_module_level=True)
from sim_bringup import vicon_relay


def test_relay_uses_the_model_pose_not_its_links() -> None:
    message = Pose_V()
    for name, x in (("base_link", 0.0), ("drone", 11.4), ("rotor_0", 0.2)):
        pose = message.pose.add()
        pose.name = name
        pose.position.x = x
    pose = vicon_relay.model_pose(message.pose, "drone")
    assert pose is not None and pose.position.x == 11.4
    assert vicon_relay.model_pose(message.pose, "x500") is None


def test_relay_message_matches_the_aaa_vicon_frame() -> None:
    message = Pose_V()
    pose = message.pose.add()
    pose.name = "drone"
    pose.position.x, pose.position.y, pose.position.z = 11.425, -0.053, 0.058
    pose.orientation.z, pose.orientation.w = 0.7071068, 0.7071068
    stamped = vicon_relay.pose_message(pose, Time(sec=12, nanosec=5))
    assert stamped.header.frame_id == "map"
    assert (stamped.header.stamp.sec, stamped.header.stamp.nanosec) == (12, 5)
    assert (stamped.pose.position.x, stamped.pose.position.y, stamped.pose.position.z) == (11.425, -0.053, 0.058)
    assert (stamped.pose.orientation.z, stamped.pose.orientation.w) == (0.7071068, 0.7071068)


def test_relay_is_ready_only_when_px4_fuses_vision_at_the_aaa_origin() -> None:
    origin = (47.4023749, 8.6114852, 0.0)
    local = SimpleNamespace(xy_global=True, z_global=True, ref_lat=origin[0], ref_lon=origin[1],
                            xy_valid=True, z_valid=True, heading_good_for_control=True)
    flags = SimpleNamespace(cs_ev_pos=True, cs_ev_hgt=True, cs_ev_yaw=False)
    assert "cs_ev_yaw" in vicon_relay.vision_issue(local, flags, origin)
    flags.cs_ev_yaw = True
    assert vicon_relay.vision_issue(local, flags, origin) is None
    local.ref_lat = 47.0
    assert "not the AAA Vicon origin" in vicon_relay.vision_issue(local, flags, origin)
