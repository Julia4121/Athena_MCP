# PX4 1.16 DDS quick reference

For this container, inspect `/opt/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` for the configured topic/type map and the workspace's `px4_msgs/msg/*.msg` for fields and constants. In that YAML, `publications` are PX4 → ROS (`/fmu/out`); `subscriptions` are ROS → PX4 (`/fmu/in`). A nonzero `MESSAGE_VERSION` in a message definition adds `_vN` to its ROS topic name: `VehicleStatus` version 1 appears as `/fmu/out/vehicle_status_v1`.

| Purpose | Topic | Message |
| --- | --- | --- |
| Mode and arming state | `/fmu/out/vehicle_status_v1` | `VehicleStatus` |
| Active control flags | `/fmu/out/vehicle_control_mode` | `VehicleControlMode` |
| Local position | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` |
| Failsafe flags | `/fmu/out/failsafe_flags` | `FailsafeFlags` |
| Command acknowledgement | `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` |
| Vehicle command | `/fmu/in/vehicle_command` | `VehicleCommand` |
| Offboard heartbeat and setpoint | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` | `OffboardControlMode`, `TrajectorySetpoint` |
| Manual input | `/fmu/in/manual_control_input` | `ManualControlSetpoint` |
| Telemetry status input | `/fmu/in/telemetry_status` | `TelemetryStatus` |

Confirm live names and QoS after sourcing ROS and the workspace with `ros2 topic list --no-daemon` and `ros2 topic info --verbose --no-daemon <topic>`. Use `ros2 interface show px4_msgs/msg/<Message>` before relying on fields or enum values. The bundled `sim_bringup.test_support.px4_subscription_qos()` matches PX4 telemetry in this setup. A command acknowledgement confirms receipt; check `VehicleStatus` or measured motion for the requested effect.

With the scaffold, ROS nodes need `use_sim_time=true` to follow Gazebo's `/clock`; XRCE timestamp synchronization is disabled. PX4 `timestamp` fields are microseconds, so verify clock origin and units before comparing them with ROS time. Gazebo world coordinates are ENU; PX4 local coordinates are NED. See the [PX4 1.16 ROS 2 guide](https://docs.px4.io/v1.16/en/ros2/user_guide.html) for the full time and frame conventions.

## Time Offboard handbacks across Gazebo and AAA

`VehicleStatus.nav_state_timestamp` stays in PX4 boot time even when DDS synchronizes the message's top-level `timestamp` to ROS time. These fields can coincide in Gazebo. Atlas checks custom Python scenarios for direct comparisons and subtraction between `timestamp` and `nav_state_timestamp` during staging.

For Offboard-to-Position acceptance checks, use `atlas_bringup.flight_px4.verify_offboard_handoff` with the first Position status, the first armed `VehicleControlMode` report with Offboard disabled after the leg, and the last setpoint observed through the post-handback window. Use the agreed `max_after_control_exit_us` and `max_after_position_report_us` limits. The helper compares top-level message timestamps on the shared clock and returns signed delays in microseconds for the scenario log. Record `VehicleControlMode`, `VehicleStatus`, and `TrajectorySetpoint` so the same assertion can be replayed on a flight bag.

## Node pitfalls that only show up in flight

- **Versioned topics.** Subscribe to the discovered name, not the base name. A node listening on `/fmu/out/vehicle_status` never receives status here, because PX4 publishes `/fmu/out/vehicle_status_v1`. `sim_bringup.test_support.resolve_px4_topic()` finds the highest `_vN` variant. A node that must also run outside simulation can copy its few lines instead of depending on `sim_bringup`.
- **Different rates per stream.** `VehicleStatus` is published when the state changes and otherwise slowly, often a second or more apart. `VehicleLocalPosition` updates many times per second. Give each stream its own freshness limit: allow several seconds for status (the flight helper uses 15 s) and keep a tight limit for position. `VehicleLandDetected` is also slow, about once per second while nothing changes. A shared sub-second limit falsely interrupts a healthy flight or keeps a readiness check from ever passing.
- **Offboard control flags.** `OffboardControlMode` selects which `TrajectorySetpoint` field PX4 controls on. For trajectory following, set `position=True` and the other flags to false. Fill `velocity` and `acceleration` in the setpoint as feedforward, or with NaN when unused. Setting `acceleration=True` makes acceleration the control input, and the vehicle drifts and sinks.
- **Airborne and hover detection.** `VehicleLandDetected` can briefly report airborne while the vehicle is armed on the floor, and a climb can slow briefly on its way up. Before capturing a hover or route origin, require a measured height above the armed position (at least 0.5 m), and low vertical and horizontal speed with little height change, all held for about 2 s. Capture the origin at the end of that window, not at its first sample.
- **Names that shadow `rclpy.Node`.** A node subclass must not assign its own `_clock`, `_logger`, `_parameters`, `_context`, or other underscore attributes that `Node` uses; the node then fails at startup or in its first timer. Prefix your own, for example `self._px4_clock`.
- **Offboard priming and setpoints.** The heartbeat can prime Offboard by itself. For an application that waits for a pilot's Offboard switch, start setpoints when fresh `VehicleStatus` confirms Offboard and stop on the first fresh status that shows PX4 has left it. PX4 reads the same trajectory setpoint topic in other position-controlled modes, where an unsolicited setpoint can interfere with the pilot. In a supervised test, Atlas checks setpoints from the start of the feature phase, and refuses them outside it while armed after a 0.5 s grace period. [Hand-off rules](flight-session.md#application-owned-flight-feature-phases)
- **Commands as messages, not the service.** Publish `VehicleCommand` to `/fmu/in/vehicle_command` and confirm it with `/fmu/out/vehicle_command_ack`. Do not call PX4's `/fmu/vehicle_command` service: its requests become commands inside PX4 without appearing on the topic, so Atlas refuses the client before flight and takes over if PX4 acknowledges a command Atlas never saw. Give your commands a source system and component of your own; PX4 addresses the acknowledgement to them.
- **Stale or reordered messages.** Ignore a PX4 message whose `timestamp` is older than the last one handled from that stream. Before reacting to a mode change, such as stopping the Offboard stream when the pilot leaves Offboard, confirm it with a status message newer than the change you made. Stopping the heartbeat on a stale status triggers PX4's Offboard-loss failsafe.
- **Speed ramps.** Start and end a trajectory with an acceleration ramp, for example about one second to reach cruise speed. A step from hover to full speed overshoots the route at the start of the pattern.
- **Feedforward consistency.** When a trajectory generator returns position, velocity, and acceleration, unit-test that velocity matches the finite difference of position along the path, and acceleration the finite difference of velocity. Inconsistent feedforward fights the position loop and shows up only as route error in flight.

Stamp PX4 inputs in the clock domain used by the ROS-facing PX4 telemetry. Subscribe to VehicleStatus or another live PX4 output, keep its latest top-level `timestamp` and the monotonic time it arrived, and add the elapsed time when publishing. Stop publishing when that telemetry is stale. The [stationary Offboard heartbeat package](../assets/offboard-heartbeat/README.md) shows the pattern in plain rclpy. Keep `sim_bringup` imports in tests, where the scaffold's `sim_bringup.test_support.Px4Time` supplies `clock.now_us` as a `timestamp_source` for `ControlStream` and `send_vehicle_command`.
