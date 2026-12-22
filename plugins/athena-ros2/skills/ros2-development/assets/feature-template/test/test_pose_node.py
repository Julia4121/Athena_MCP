"""Start the node with real message types and check its first publish, staleness, and clock."""

import threading
import time

import pytest
import rclpy
from athena_feature_template.pose_node import PX4_TELEMETRY_QOS, PoseNode
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter


@pytest.fixture
def graph():
    rclpy.init()
    fake_px4 = rclpy.create_node("fake_px4")
    observer = rclpy.create_node("pose_observer")
    executor = SingleThreadedExecutor()
    nodes = [fake_px4, observer]

    def start(node):
        nodes.append(node)
        executor.add_node(node)

    executor.add_node(fake_px4)
    executor.add_node(observer)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield fake_px4, observer, start
    executor.shutdown()
    thread.join(timeout=5)
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def wait_until(predicate, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return predicate()


def test_publishes_enu_pose_and_stops_when_px4_goes_stale(graph):
    fake_px4, observer, start = graph
    px4 = fake_px4.create_publisher(VehicleLocalPosition, "/fmu/out/vehicle_local_position", PX4_TELEMETRY_QOS)
    poses = []
    observer.create_subscription(PoseStamped, "/feature_pose/pose_enu", poses.append, 10)
    start(PoseNode())

    sample = VehicleLocalPosition(timestamp=1, xy_valid=True, z_valid=True, x=1.0, y=2.0, z=-3.0, heading=0.0)
    publishing = fake_px4.create_timer(0.02, lambda: (setattr(sample, "timestamp", sample.timestamp + 1), px4.publish(sample)))
    assert wait_until(lambda: len(poses) >= 3, 10), "no pose after PX4 telemetry started"
    first = poses[-1]
    assert (first.pose.position.x, first.pose.position.y, first.pose.position.z) == pytest.approx((2.0, 1.0, 3.0))
    assert first.header.frame_id == "px4_local_enu"

    publishing.cancel()
    time.sleep(1.0)  # Longer than stale_timeout_s.
    count = len(poses)
    time.sleep(0.5)
    assert len(poses) == count, "the node kept publishing a stale pose"


def test_use_sim_time_without_clock_never_publishes(graph):
    # The Pi failure mode: with use_sim_time and no /clock, ROS-time timers never fire.
    fake_px4, observer, start = graph
    px4 = fake_px4.create_publisher(VehicleLocalPosition, "/fmu/out/vehicle_local_position", PX4_TELEMETRY_QOS)
    fake_px4.create_timer(0.02, lambda: px4.publish(
        VehicleLocalPosition(timestamp=1, xy_valid=True, z_valid=True, x=1.0, y=2.0, z=-3.0)))
    poses = []
    observer.create_subscription(PoseStamped, "/feature_pose/pose_enu", poses.append, 10)
    node = PoseNode()
    node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    start(node)
    time.sleep(1.5)
    assert poses == []
