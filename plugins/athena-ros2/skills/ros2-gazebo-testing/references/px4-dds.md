# PX4 1.16 DDS quick reference

For this container, inspect `/opt/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` for the configured topic/type map and the workspace's `px4_msgs/msg/*.msg` for fields and constants. In that YAML, `publications` are PX4 → ROS (`/fmu/out`); `subscriptions` are ROS → PX4 (`/fmu/in`). A nonzero `MESSAGE_VERSION` in a message definition adds `_vN` to its ROS topic name: `VehicleStatus` version 1 appears as `/fmu/out/vehicle_status_v1`.

| Purpose | Topic | Message |
| --- | --- | --- |
| Mode and arming state | `/fmu/out/vehicle_status_v1` | `VehicleStatus` |
| Local position | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` |
| Failsafe flags | `/fmu/out/failsafe_flags` | `FailsafeFlags` |
| Command acknowledgement | `/fmu/out/vehicle_command_ack` | `VehicleCommandAck` |
| Vehicle command | `/fmu/in/vehicle_command` | `VehicleCommand` |
| Offboard heartbeat and setpoint | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` | `OffboardControlMode`, `TrajectorySetpoint` |
| Manual input | `/fmu/in/manual_control_input` | `ManualControlSetpoint` |
| Telemetry status input | `/fmu/in/telemetry_status` | `TelemetryStatus` |

Confirm live names and QoS after sourcing ROS and the workspace with `ros2 topic list --no-daemon` and `ros2 topic info --verbose --no-daemon <topic>`. Use `ros2 interface show px4_msgs/msg/<Message>` before relying on fields or enum values. The bundled `sim_bringup.test_support.px4_subscription_qos()` matches PX4 telemetry in this setup. A command acknowledgement confirms receipt; check `VehicleStatus` or measured motion for the requested effect.

With the scaffold, ROS nodes need `use_sim_time=true` to follow Gazebo's `/clock`; XRCE timestamp synchronization is disabled. PX4 `timestamp` fields are microseconds, so verify clock origin and units before comparing them with ROS time. Gazebo world coordinates are ENU; PX4 local coordinates are NED. See the [PX4 1.16 ROS 2 guide](https://docs.px4.io/v1.16/en/ros2/user_guide.html) for the full time and frame conventions.

## Node pitfalls that only show up in flight

- **Versioned topics.** Subscribe to the discovered name, not the base name. A node listening on `/fmu/out/vehicle_status` never receives status here, because PX4 publishes `/fmu/out/vehicle_status_v1`. `sim_bringup.test_support.resolve_px4_topic()` finds the highest `_vN` variant. A node that must also run outside simulation can copy its few lines instead of depending on `sim_bringup`.
- **Different rates per stream.** `VehicleStatus` is published when the state changes and otherwise slowly, often a second or more apart. `VehicleLocalPosition` updates many times per second. Give each stream its own freshness limit: allow several seconds for status (the flight helper uses 15 s) and keep a tight limit for position. `VehicleLandDetected` is also slow, about once per second while nothing changes. A shared sub-second limit falsely interrupts a healthy flight or keeps a readiness check from ever passing.
- **Offboard control flags.** `OffboardControlMode` selects which `TrajectorySetpoint` field PX4 controls on. For trajectory following, set `position=True` and the other flags to false. Fill `velocity` and `acceleration` in the setpoint as feedforward, or with NaN when unused. Setting `acceleration=True` makes acceleration the control input, and the vehicle drifts and sinks.
- **Airborne and hover detection.** `VehicleLandDetected` can briefly report airborne while the vehicle is armed on the floor, and a climb can slow briefly on its way up. Before capturing a hover or route origin, require a measured height above the armed position (at least 0.5 m), and low vertical and horizontal speed with little height change, all held for about 2 s. Capture the origin at the end of that window, not at its first sample.
- **Names that shadow `rclpy.Node`.** A node subclass must not assign its own `_clock`, `_logger`, `_parameters`, `_context`, or other underscore attributes that `Node` uses; the node then fails at startup or in its first timer. Prefix your own, for example `self._px4_clock`.
- **Quiet until ready.** Publish no `OffboardControlMode` or setpoints while waiting for the armed, stable hover. Start the stream only once that hover is confirmed, so priming time and handoff budgets are measured from a real start.
- **Stale or reordered messages.** Ignore a PX4 message whose `timestamp` is older than the last one handled from that stream. Before reacting to a mode change, such as stopping the Offboard stream when the pilot leaves Offboard, confirm it with a status message newer than the change you made. Stopping the heartbeat on a stale status triggers PX4's Offboard-loss failsafe.
- **Stop streaming when the pilot takes over.** Once PX4 reports that the pilot has left Offboard, stop publishing `OffboardControlMode` and setpoints. In this simulator, an application that keeps streaming after the pilot returns to Position makes the following Auto Land bounce and not settle; stopping the stream lets the same landing finish in about 15 s.
- **Speed ramps.** Start and end a trajectory with an acceleration ramp, for example about one second to reach cruise speed. A step from hover to full speed overshoots the route at the start of the pattern.
- **Feedforward consistency.** When a trajectory generator returns position, velocity, and acceleration, unit-test that velocity matches the finite difference of position along the path, and acceleration the finite difference of velocity. Inconsistent feedforward fights the position loop and shows up only as route error in flight.

Stamp PX4 inputs with PX4's boot time: subscribe to VehicleStatus or another live PX4 output, keep its latest `timestamp` and the monotonic time it arrived, and add the elapsed time when publishing. Stop publishing when that telemetry is stale. The [stationary Offboard heartbeat package](../assets/offboard-heartbeat/README.md) shows this in a few lines of plain rclpy. Application code must not import `sim_bringup`: it is never installed on the vehicle. In tests, the scaffold's `sim_bringup.test_support.Px4Time` does the same job; pass `clock.now_us` as `timestamp_source` to `ControlStream` and `send_vehicle_command`.
