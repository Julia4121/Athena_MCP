# FlightSession reference

These examples use `atlas_bringup.flight.FlightSession` with the Gazebo-only `Open` policy. AAA scenario code gets `context.flight` with the AAA policy in both the replay and physical flight. [AAA safeguards](../../ros2-aaa-testing/references/validation.md#flight-safeguards) · [FlightSession API](../../../ros_packages/atlas_bringup/atlas_bringup/flight.py)

## Test-owned flight control

Create the session with a test-owned ROS node and the simulation-only policy, as a context manager:

```python
from atlas_bringup.flight import FlightPolicy, FlightSession, Pose

with FlightSession(node, policy=FlightPolicy.open()) as flight:
    flight.wait_ready()
    flight.takeoff(2.0, mode="position")
    flight.goto(Pose(1.0, 0.0, 2.0), speed_mps=0.7)
    flight.land()
```

`FlightPolicy.open()` has no fence, ceiling or speed limits. It works only inside Athena's isolated simulation run and raises anywhere else. The session spins `node` on its own background executor, so the test's own subscriptions receive messages throughout. Do not call `rclpy.spin_once`; wait for a condition with `flight.wait_for(predicate, timeout_seconds, "description")`.

- **Frames and modes** — `wait_ready()` captures the launch pose and heading after telemetry arrives. Arming anchors the origin. `Pose` is launch-relative North/East/Up with absolute PX4 yaw. `forward_right_pose()` uses the launch heading. For a fixed world yaw, use `pose_from_forward_right()` from `atlas_bringup.flight_px4` with NED heading `π/2 − world_yaw`. For yaw 0° facing +X, `pose_from_forward_right(6, 4, 3, π/2)` gives north −4 m, east +6 m. Use `set_mode()` before movement as needed and assert the observed mode on every leg and transit.
- **Takeoff** — `takeoff(up_m, method="native")` arms in Position and uses PX4's NAV_TAKEOFF. It checks for a settled height (steady within 2 cm for 1.5 s of PX4 time) before switching to the requested mode. The default target-height tolerance is 0.25 m for a handoff to Position, Altitude, or Stabilized and 0.15 m otherwise. Pass `height_tolerance_m` for a scenario-specific band. Both use a cap of a quarter of the requested climb and the fence ceiling. A native handoff to Position centers Atlas's sticks and checks the achieved height again. `method="stick"` arms in `mode` (Position by default, or Altitude, Stabilized, Offboard) and ramps the throttle until liftoff, then climbs with `goto`. Its settle radius is 0.30 m in Position, Altitude, and Stabilized, or 0.25 m in Offboard, subject to the flight policy. Stabilized needs `wait_ready(stabilized_hover_thrust_mpc=...)` or uses PX4's default 0.5.
- **Travel** — Budget for slower motion than the target speed. In Position, try 0.7 m/s unless the task requires less (small stick commands can stall). Keep default 3D settle radii (`goto` 0.25 m, `follow_path` 0.35 m) unless tighter control is required. `follow_path` flies the path continuously without stopping at its corners. Assert horizontal and vertical tolerances separately.
- **Level Position flight** — Use the settled height for level legs, including `Pose(0.0, 0.0, flight.pose().up_m)` to return to Home. Use the separate ±0.30 m height tolerance from the [flight planning guidance](../../athena-planning/references/flight-planning.md#choose-flight-tolerances) when the plan allows it. On a lateral `goto`, Atlas keeps the entry altitude if it is already within the requested height band. PX4 holds altitude with centered throttle. Atlas corrects sustained drift with a bounded climb or descent, then centers the stick for at least 5 s before another correction.
- **Holds** — Arrive with the desired yaw. `hold(duration, tolerance_m=...)` counts PX4 time and restarts when the drone leaves the tolerance; without a tolerance it only reports drift, as `hover(duration)` does. For consecutive holds at one waypoint, hold continuously for their combined duration plus one measurement second, then record both completions without another `goto()`. For a neutral Stabilized hold, arrive slowly, center controls, and verify the full hold in the bag.
- **Position hover** — `observe_position_hover(duration, tolerance_m=..., height_tolerance_m=..., altitude_up_m=...)` keeps Atlas's sticks centered and checks PX4 speed, position, and selected stick input. Atlas scenario sessions also verify drift and height against live Vicon samples. Altitude is relative to launch. The hover window restarts on a drift or speed excursion.
- **Shapes** — For a Position orbit, put the center ahead of entry, follow at about 0.6 m/s with inward yaw, and check that at least 80% of moving bag samples face within 20° of the center. For a figure-eight, set the lobe centers on opposite sides of the crossing, separated by the sum of the radii. Check radii, directions, and the near-tangent join.
- **Landing** — Settle above the landing target and call `land()`. From Position or test-owned Offboard it descends to 1 m above launch before Auto Land. A direct Auto Land from several metres can bounce, and Position `goto()` to 0 m can stall. Verify 0 m AGL after touchdown and confirm disarm. `land()` returns at once with `already_landed` when the drone is already landed and disarmed.
- **Trials** — Run once per complete trial or requested mode. Re-arming can shift the PX4 origin within a run. Inspect each capture independently and finish with a complete flight for every requested mode.

For planned simulated Offboard loss, enter test-owned Offboard with `set_mode("offboard")` and use `stop_offboard_stream()`, which returns `stopped_px4_us`. Observe PX4's response with your own subscriptions and `wait_for`, then call `land()` if the test calls for recovery. It requests Auto Land directly during a reported failsafe. Follow the [fault observation rules](fault-testing.md#offboard-loss).

## Application-owned flight (feature phases)

The app publishes directly to PX4's `/fmu/in/*` topics. Publish `VehicleCommand` messages on `/fmu/in/vehicle_command`. During AAA, Atlas reserves joystick and ground-station heartbeat inputs and rejects application-owned estimator publishers and PX4 command service clients. Preflight scans committed application code and runtime dependencies for Athena test-only and MAVLink references. For Gazebo-only test commands, use `sim_bringup.test_support`, whose source component 190 is treated as test traffic under `Open`.

Athena starts `application_launch` under the feature supervisor. The guard observes commands as they reach PX4. On a refusal, Atlas fails the phase, stops the app through the supervisor, and takes control as appropriate. After the first session heartbeat, 1 s of silence triggers application shutdown. Both AAA stages also watch for arming while Atlas is detached.

Hand the flight to the app with `feature_phase()`:

- **Application-owned arming with `Open`.** Call `flight.feature_phase(timeout_seconds=...)` on the ground after `wait_ready()`.
- **Pilot-triggered Offboard.** Take off and hover in Position, then call `feature_phase()`. Atlas selects Offboard once it has received at least 18 accepted `OffboardControlMode` samples spanning 1.5 s with a fresh last sample. Atlas keeps neutral sticks during application control.

List each application-selected mode in `allowed_modes`, including implicit changes such as `NAV_LAND` selecting `land`. Atlas's own Offboard switch needs no entry. Outside a feature phase, the guard allows native Land and Precision Land as safety actions and interrupts Atlas's step. Stream setpoints only in the feature phase and stop them within 0.5 s of hand-back. The Offboard heartbeat alone can stream before hand-off. [Feature guard implementation](../../../ros_packages/atlas_bringup/atlas_bringup/feature_guard.py)

The phase ends when `until(position, status)` is true, after `duration_seconds` of PX4 time, when the app publishes `done` or `land_request` as a `std_msgs/String` on `/atlas/feature/request` (optional and test-only; without Atlas nobody listens, so the app works the same), or when the app lands and PX4 disarms. Atlas then returns to `return_mode` (Position by default) or lands. The result's `ended_by` says which; it also reports `offboard_entry_seconds`, `offboard_entry_timestamp_us`, `return_seconds`, `allowed_messages`, `refused_messages`, per-topic message counts and `feature_stopped`. `on_sample(position, status)` gets each position sample. The phase raises on a PX4 failsafe, an early disarm in the air, or an app that neither primes Offboard nor sends a flight command within `start_timeout_seconds` (15 s). `offboard_handover(until, ...)` remains as a shorthand.

For a timed hold, create `HoldMonitor(duration_s=..., max_position_m=..., max_speed_mps=...)` from `sim_bringup.checks`. In `on_sample`, start calling `hold.add()` on arrival with PX4 time in seconds, horizontal error, and horizontal speed. End the phase with `until=lambda *_: hold.done` and get measurements from `hold.result()`, which raises for an incomplete hold. Keep callbacks short and analyze samples after landing.
