"""Match the prototype's ROS IMU timing and thermal image encoding in simulation."""

from __future__ import annotations

import argparse
import math
import sys
from array import array
from collections.abc import Iterator
from itertools import cycle

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

IMU_PERIODS_NS = (9_000_000, 9_000_000, 12_000_000)
# Largest sample interval around arming in the latest physical VIO flight bag.
ARMING_GAP_NS = 95_907_000
MAX_INTERPOLATION_NS = 50_000_000
THERMAL_KELVIN_PER_COUNT = 0.01


def _stamp_ns(message: Imu) -> int:
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _interpolate_imu(previous: Imu, current: Imu, stamp_ns: int) -> Imu:
    start_ns = _stamp_ns(previous)
    fraction = (stamp_ns - start_ns) / (_stamp_ns(current) - start_ns)
    output = Imu(orientation_covariance=current.orientation_covariance,
                 angular_velocity_covariance=current.angular_velocity_covariance,
                 linear_acceleration_covariance=current.linear_acceleration_covariance)
    output.header.frame_id = current.header.frame_id
    output.header.stamp.sec, output.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    for field in ("angular_velocity", "linear_acceleration"):
        a, b, vector = getattr(previous, field), getattr(current, field), getattr(output, field)
        for axis in "xyz":
            first = getattr(a, axis)
            setattr(vector, axis, first + fraction * (getattr(b, axis) - first))
    axes = "xyzw"
    left = [getattr(previous.orientation, axis) for axis in axes]
    right = [getattr(current.orientation, axis) for axis in axes]
    sign = -1 if sum(a * b for a, b in zip(left, right)) < 0 else 1
    values = [a + fraction * (sign * b - a) for a, b in zip(left, right)]
    norm = math.hypot(*values)
    if norm:
        for axis, value in zip(axes, values):
            setattr(output.orientation, axis, value / norm)
    return output


class ImuTiming:
    """Resample Gazebo measurements on the recorded sensor-clock cadence."""

    def __init__(self) -> None:
        self._periods = cycle(IMU_PERIODS_NS)
        self._previous: Imu | None = None
        self._last_ns: int | None = None
        self._next_ns = 0
        self._armed = False

    def set_armed(self, armed: bool) -> None:
        if armed and not self._armed and self._last_ns is not None:
            self._next_ns = self._last_ns + ARMING_GAP_NS
        self._armed = armed

    def samples(self, current: Imu) -> Iterator[Imu]:
        previous = self._previous
        self._previous = current
        now_ns = _stamp_ns(current)
        if previous is None or not 0 < now_ns - _stamp_ns(previous) <= MAX_INTERPOLATION_NS:
            if previous is not None and now_ns == _stamp_ns(previous):
                return
            self._last_ns = now_ns
            self._next_ns = now_ns + next(self._periods)
            yield current
            return
        while self._next_ns <= now_ns:
            stamp_ns = self._next_ns
            self._next_ns += next(self._periods)
            self._last_ns = stamp_ns
            yield _interpolate_imu(previous, current, stamp_ns)


def temperature_image(raw: Image) -> Image:
    """Convert Gazebo's 16-bit centikelvin image to the prototype's 32FC1 Celsius image."""

    row_bytes = raw.width * 2
    if (raw.encoding not in ("mono16", "16UC1") or not row_bytes or not raw.height
            or raw.step < row_bytes or len(raw.data) != raw.step * raw.height):
        raise ValueError(f"Expected a 16-bit thermal image, received {raw.encoding!r} with step {raw.step}")
    counts = array("H")
    pixels = memoryview(raw.data)
    for row in range(0, len(pixels), raw.step):
        counts.frombytes(pixels[row:row + row_bytes])
    big_endian = sys.byteorder == "big"
    if bool(raw.is_bigendian) != big_endian:
        counts.byteswap()
    temperatures = array("f", (count * THERMAL_KELVIN_PER_COUNT - 273.15 for count in counts))
    return Image(header=raw.header, width=raw.width, height=raw.height, encoding="32FC1",
                 step=raw.width * 4, is_bigendian=int(big_endian), data=temperatures.tobytes())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--imu-input")
    parser.add_argument("--imu-output")
    parser.add_argument("--thermal-input")
    args = parser.parse_args()
    rclpy.init()
    node = Node("prototype_sensor_relay")
    try:
        if args.imu_input:
            from px4_msgs.msg import VehicleStatus

            from sim_bringup.test_support import px4_subscription_qos, resolve_px4_topic

            timing = ImuTiming()
            outputs = [node.create_publisher(Imu, topic, qos_profile_sensor_data)
                       for topic in dict.fromkeys((args.imu_output, "/imu/data"))]

            def relay_imu(message: Imu) -> None:
                for sample in timing.samples(message):
                    for publisher in outputs:
                        publisher.publish(sample)

            def on_status(status: VehicleStatus) -> None:
                timing.set_armed(status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

            status_topic = resolve_px4_topic(node, "/fmu/out/vehicle_status")
            node.create_subscription(VehicleStatus, status_topic, on_status, px4_subscription_qos())
            node.create_subscription(Imu, args.imu_input, relay_imu, qos_profile_sensor_data)
        if args.thermal_input:
            thermal = node.create_publisher(Image, "/thermal/temperature", qos_profile_sensor_data)

            def relay_thermal(message: Image) -> None:
                try:
                    thermal.publish(temperature_image(message))
                except ValueError as exc:
                    node.get_logger().error(str(exc), throttle_duration_sec=5.0)

            node.create_subscription(Image, args.thermal_input, relay_thermal, qos_profile_sensor_data)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
