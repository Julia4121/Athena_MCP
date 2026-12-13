"""A small stand-in for PX4 and the ROS node, so FlightSession runs without a simulator.

The fake PX4 answers vehicle commands with acks addressed to the sender's
component, follows the session's target (or the last Offboard setpoint from
Atlas or the feature) at a fixed speed, and lifts off only on positive stick throttle or
NAV_TAKEOFF. PX4 time runs at ``time_scale`` times wall time, like a fast
Gazebo run, so tests can check what counts PX4 time.
"""

from __future__ import annotations

import math
import threading
import time
from contextlib import contextmanager
from typing import Any

from atlas_bringup.feature_guard import FEATURE_SUPERVISOR_TOPIC, SUPERVISOR_STOP_PREFIX
from atlas_bringup.flight import FlightPolicy, FlightSession
from px4_msgs.msg import (
    HomePosition,
    ManualControlSetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleControlMode,
    VehicleGlobalPosition,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)

ISOLATED_ENVIRONMENT = {
    "ROS_DOMAIN_ID": "145",
    "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    "GZ_PARTITION": "athena_unit_test",
}
MAIN_MODES = {3: "position", 2: "altitude", 7: "stabilized", 6: "offboard"}
AUTO_SUB_MODES = {3: "loiter", 6: "land"}
NAV_STATES = {
    "position": VehicleStatus.NAVIGATION_STATE_POSCTL,
    "altitude": VehicleStatus.NAVIGATION_STATE_ALTCTL,
    "stabilized": VehicleStatus.NAVIGATION_STATE_STAB,
    "offboard": VehicleStatus.NAVIGATION_STATE_OFFBOARD,
    "takeoff": VehicleStatus.NAVIGATION_STATE_AUTO_TAKEOFF,
    "loiter": VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
    "land": VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
}


class FakePublisher:
    def __init__(self, node: FakeNode, topic: str) -> None:
        self.node, self.topic, self.messages = node, topic, []

    def publish(self, message: Any) -> None:
        self.messages.append(message)
        if self.node.on_publish is not None:
            self.node.on_publish(self.topic, message)
        # As on DDS, the node's own subscriptions (Atlas's guard) see its messages too.
        if (callback := self.node.subscriptions.get(self.topic)) is not None:
            callback(message)


class FakeTimer:
    def __init__(self, callback: Any) -> None:
        self.callback = callback

    def __call__(self) -> None:
        self.callback()

    def cancel(self) -> None:
        pass


class FakeNode:
    def __init__(self) -> None:
        self.publishers: dict[str, FakePublisher] = {}
        self.subscriptions: dict[str, Any] = {}
        self.on_publish = None

    def create_publisher(self, _type: Any, topic: str, _qos: Any) -> FakePublisher:
        return self.publishers.setdefault(topic, FakePublisher(self, topic))

    def create_subscription(self, _type: Any, topic: str, callback: Any, _qos: Any, callback_group: Any = None) -> str:
        self.subscriptions[topic] = callback
        return topic

    def create_timer(self, _period: float, callback: Any, clock: Any = None, callback_group: Any = None) -> Any:
        return FakeTimer(callback)

    def get_name(self) -> str:
        return "atlas_scenario_child"

    def get_namespace(self) -> str:
        return "/"

    def destroy_timer(self, _timer: Any) -> None:
        pass

    def destroy_subscription(self, _subscription: Any) -> None:
        pass

    def destroy_publisher(self, _publisher: Any) -> None:
        pass

    def get_publishers_info_by_topic(self, _topic: str) -> list[Any]:
        return []

    def published(self, prefix: str) -> list[Any]:
        return [message for topic, publisher in self.publishers.items() if topic.startswith(prefix)
                for message in publisher.messages]

    def feature(self, name: str, message: Any) -> None:
        """Publish as the feature does: straight to PX4, which Atlas's guard watches."""

        base = "/atlas/feature/request" if name == "request" else f"/fmu/in/{name}"
        topic = next(topic for topic in self.subscriptions if topic == base or topic.startswith(base + "_v"))
        if self.on_publish is not None and name != "request":
            self.on_publish(topic, message)
        self.subscriptions[topic](message)

    def feature_stopped(self) -> bool:
        """Whether Atlas told the feature supervisor to kill the feature."""

        return any(
            message.data.startswith(SUPERVISOR_STOP_PREFIX) for message in self.published(FEATURE_SUPERVISOR_TOPIC)
        )


class FakePX4:
    SPEED_MPS = 1.0
    HOME_ALT_M = 488.0

    def __init__(self, node: FakeNode, session: FlightSession, *, time_scale: float = 1.0) -> None:
        self.node, self.session, self.time_scale = node, session, time_scale
        self.x = self.y = self.z = 0.0
        self.vx = self.vy = self.vz = 0.0
        self.heading = 0.0
        self.mode = "position"
        self.armed = False
        self.failsafe = False
        self.preflight = True
        self.time_us = 1_000_000
        self.takeoff_z: float | None = None
        self.manual: Any | None = None
        self.setpoint: tuple[float, float, float, float] | None = None
        self.commands: list[Any] = []
        self.drop_acks: dict[int, int] = {}
        self.reject: set[int] = set()
        self.lock = threading.Lock()
        node.on_publish = self.on_publish

    # Inputs -------------------------------------------------------------------

    def on_publish(self, topic: str, message: Any) -> None:
        if topic.startswith("/fmu/in/vehicle_command"):
            self.command(message)
        elif topic.startswith("/fmu/in/manual_control_input"):
            self.manual = message
            self.session._accept("manual", message)
        elif topic.startswith("/fmu/in/trajectory_setpoint"):
            position = [float(value) for value in message.position]
            if all(math.isfinite(value) for value in position):
                self.setpoint = (*position, float(message.yaw))

    def command(self, message: Any) -> None:
        self.commands.append(message)
        result = VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
        with self.lock:
            if message.command in self.reject:
                result = VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED
            elif message.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
                if int(message.param2) == 4:  # Auto: Hold or Land.
                    self.mode = AUTO_SUB_MODES[int(message.param3)]
                else:
                    self.mode = MAIN_MODES[int(message.param2)]
            elif message.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
                if message.param1 == 1.0 and self.preflight:
                    self.armed = True
                elif message.param1 == 0.0 and self.landed:
                    self.armed = False
            elif message.command == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF:
                self.mode = "takeoff"
                self.takeoff_z = -(float(message.param7) - self.HOME_ALT_M)
            elif message.command in (VehicleCommand.VEHICLE_CMD_NAV_LAND, VehicleCommand.VEHICLE_CMD_NAV_PRECLAND):
                self.mode = "land"
        remaining = self.drop_acks.get(message.command, 0)
        if remaining:
            self.drop_acks[message.command] = remaining - 1
            return
        self.session._accept("ack", VehicleCommandAck(
            command=message.command, result=result, timestamp=self.time_us,
            target_system=message.source_system, target_component=message.source_component,
        ))

    # Dynamics -----------------------------------------------------------------

    @property
    def landed(self) -> bool:
        return self.z >= -0.02

    def _goal(self) -> tuple[float, float, float, float] | None:
        if self.mode == "offboard":
            return self.setpoint
        if self.mode == "takeoff":
            return (self.x, self.y, self.takeoff_z, self.heading)
        if self.mode == "land":
            return (self.x, self.y, 0.0, self.heading)
        if self.mode in MAIN_MODES.values():
            throttle = 0.0 if self.manual is None else float(self.manual.throttle)
            if self.session._override is not None and throttle > 0.1:
                # A stick override climbs, like PX4 on positive throttle.
                return (self.x, self.y, self.z - 0.1, self.heading)
            if self.landed:
                return None
            return self.session._target
        return None

    def step(self, seconds: float) -> None:
        with self.lock:
            before = (self.x, self.y, self.z)
            goal = self._goal() if self.armed else None
            if goal is not None:
                delta = [goal[index] - value for index, value in enumerate(before)]
                distance = math.sqrt(sum(value * value for value in delta))
                step = min(distance, self.SPEED_MPS * seconds)
                if distance > 1e-9:
                    self.x, self.y, self.z = (value + step * d / distance for value, d in zip(before, delta))
                self.heading = goal[3]
            self.z = min(0.0, self.z)
            self.vx, self.vy, self.vz = ((after - prior) / seconds for after, prior in zip((self.x, self.y, self.z), before))
            if self.mode == "takeoff" and self.takeoff_z is not None and abs(self.z - self.takeoff_z) < 0.01:
                self.mode = "loiter"
            if self.mode == "land" and self.landed:
                self.armed = False
            self.time_us += int(seconds * self.time_scale * 1e6)

    def publish(self) -> None:
        mode = self.mode
        control = VehicleControlMode(
            timestamp=self.time_us,
            flag_armed=self.armed,
            flag_control_manual_enabled=mode in MAIN_MODES.values(),
            flag_control_auto_enabled=mode in {"takeoff", "loiter", "land"},
            flag_control_offboard_enabled=mode == "offboard",
            flag_control_position_enabled=mode in {"position", "offboard", "takeoff", "loiter", "land"},
            flag_control_altitude_enabled=mode in {"position", "altitude", "offboard", "takeoff", "loiter", "land"},
            flag_control_attitude_enabled=True,
        )
        status = VehicleStatus(
            timestamp=self.time_us,
            nav_state=NAV_STATES[mode],
            arming_state=VehicleStatus.ARMING_STATE_ARMED if self.armed else VehicleStatus.ARMING_STATE_DISARMED,
            failsafe=self.failsafe,
            pre_flight_checks_pass=self.preflight,
        )
        local = VehicleLocalPosition(
            timestamp=self.time_us, timestamp_sample=self.time_us,
            x=self.x, y=self.y, z=self.z, vx=self.vx, vy=self.vy, vz=self.vz, z_deriv=self.vz,
            heading=self.heading, xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True,
            heading_good_for_control=True,
        )
        home = HomePosition(
            timestamp=self.time_us, lat=47.0, lon=8.0, alt=self.HOME_ALT_M, x=0.0, y=0.0, z=0.0,
            valid_alt=True, valid_hpos=True,
        )
        position = VehicleGlobalPosition(timestamp=self.time_us, alt=self.HOME_ALT_M - self.z, alt_valid=True)
        landed = VehicleLandDetected(timestamp=self.time_us, landed=self.landed)
        for key, message in (("control", control), ("status", status), ("local", local), ("home", home),
                             ("global", position), ("landed", landed)):
            self.session._accept(key, message)


@contextmanager
def flight_session(policy: FlightPolicy | None = None, *, simulation: bool = True, time_scale: float = 1.0,
                   setup: Any = None, **session_options: Any):
    """A FlightSession on a FakeNode, with a fake PX4 ticking at 50 Hz."""

    node = FakeNode()
    session = FlightSession(node, policy=policy, simulation=simulation, spin=False, **session_options)
    px4 = FakePX4(node, session, time_scale=time_scale)
    if setup is not None:
        setup(px4)
    px4.publish()
    stop = threading.Event()

    def run() -> None:
        while not stop.is_set():
            px4.step(0.02)
            px4.publish()
            session._publish()
            time.sleep(0.02)

    thread = threading.Thread(target=run, daemon=True)
    thread.start()
    try:
        yield session, px4, node
    finally:
        stop.set()
        thread.join(timeout=2)
        session.close()
