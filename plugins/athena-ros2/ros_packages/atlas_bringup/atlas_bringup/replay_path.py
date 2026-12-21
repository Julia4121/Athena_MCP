"""Build a display-only route from the verified replay's Offboard setpoints."""

import argparse
import json
import math
from pathlib import Path

from px4_msgs.msg import TrajectorySetpoint, VehicleLocalPosition, VehicleStatus
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions

from .fence import takeoff_heading_rad
from .px4_topics import px4_topic_for_message


def _chord_distance(point, start, end):
    delta = tuple(b - a for a, b in zip(start, end, strict=True))
    squared_length = sum(value * value for value in delta)
    if not squared_length:
        return math.dist(point, start)
    fraction = sum((p - a) * v for p, a, v in zip(point, start, delta, strict=True)) / squared_length
    fraction = max(0, min(1, fraction))
    closest = tuple(a + fraction * v for a, v in zip(start, delta, strict=True))
    return math.dist(point, closest)


def _simplify(points, tolerance_m=0.02):
    # Keep endpoints and any sample more than two centimeters from a chord.
    keep = {0, len(points) - 1}
    spans = [(0, len(points) - 1)]
    while spans:
        start, end = spans.pop()
        if end - start < 2:
            continue
        distance, index = max(
            (_chord_distance(points[i], points[start], points[end]), i) for i in range(start + 1, end)
        )
        if distance > tolerance_m:
            keep.add(index)
            spans.extend(((start, index), (index, end)))
    return [points[i] for i in sorted(keep)]


def read_replay_path(bag: Path, heading_delta: float) -> list:
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id="mcap"), ConverterOptions("cdr", "cdr"))
    position_topic = px4_topic_for_message("/fmu/out/vehicle_local_position", VehicleLocalPosition)
    status_topic = px4_topic_for_message("/fmu/out/vehicle_status", VehicleStatus)
    setpoint_topic = px4_topic_for_message("/fmu/in/trajectory_setpoint", TrajectorySetpoint)
    types = {position_topic: VehicleLocalPosition, status_topic: VehicleStatus, setpoint_topic: TrajectorySetpoint}
    if not types.keys() <= {topic.name for topic in reader.get_all_topics_and_types()}:
        return []
    reader.set_filter(StorageFilter(topics=list(types)))

    armed = offboard = flight_seen = False
    ground = resets = None
    segment = []
    segments = []
    last_setpoint_ns = None
    cosine, sine = math.cos(heading_delta), math.sin(heading_delta)
    while reader.has_next():
        topic, raw, received_ns = reader.read_next()
        message = deserialize_message(raw, types[topic])
        if topic == status_topic:
            armed = message.arming_state == VehicleStatus.ARMING_STATE_ARMED
            if flight_seen and not armed:
                break
            flight_seen |= armed
            offboard = armed and message.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            if not offboard:
                segment = []
        elif topic == position_topic:
            position = (message.x, message.y, message.z)
            resets = (message.xy_reset_counter, message.z_reset_counter, message.heading_reset_counter)
            if not flight_seen and message.xy_valid and message.z_valid and all(map(math.isfinite, position)):
                # Use the last disarmed estimate after PX4 has settled, in the setpoints' local frame.
                ground = position, resets
        elif offboard and ground is not None:
            # Ignore resets after the last commanded leg, such as on touchdown.
            if resets != ground[1]:
                return []
            if not all(map(math.isfinite, message.position)):
                segment = []
                continue
            if not segment or received_ns - last_setpoint_ns > 500_000_000:
                segment = []
                segments.append(segment)
            last_setpoint_ns = received_ns
            north, east, down = (p - origin for p, origin in zip(message.position, ground[0], strict=True))
            # Rotate from the replay heading to the saved AAA heading and convert NED to ENU.
            point = (round(north * sine + east * cosine, 2), round(north * cosine - east * sine, 2), round(-down, 2))
            if not segment or segment[-1] != point:
                segment.append(point)
    return [_simplify(segment) for segment in segments if len(segment) > 1]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result", type=Path)
    parser.add_argument("fence", type=Path)
    args = parser.parse_args()
    replay = json.loads(args.result.read_text(encoding="utf-8"))
    spawn_yaw = float(replay["inputs"]["spawn_pose"]["yaw_rad"])
    if not math.isfinite(spawn_yaw):
        raise ValueError("Replay spawn yaw must be finite")
    fence = json.loads(args.fence.read_text(encoding="utf-8"))
    heading_delta = takeoff_heading_rad(fence) - (math.pi / 2 - spawn_yaw)
    print(json.dumps(read_replay_path(args.result.with_name("bag"), heading_delta), allow_nan=False))


if __name__ == "__main__":
    main()
