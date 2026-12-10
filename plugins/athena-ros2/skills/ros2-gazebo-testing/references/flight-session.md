# FlightSession reference

Guidance for piloting Gazebo tests with `atlas_bringup.flight.FlightSession`, the same session that flies AAA scenarios. The docstrings in `/opt/athena_ros2_plugin/scaffold/atlas_bringup/atlas_bringup/flight.py` give the full API.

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
- **Takeoff** — `takeoff(up_m, method="native")` arms in Position and uses PX4's NAV_TAKEOFF; `mode=` selects a mode afterwards. `method="stick"` arms in `mode` (Position by default, or Altitude, Stabilized, Offboard) and ramps the throttle until liftoff, then climbs with `goto`. Stabilized needs `wait_ready(stabilized_hover_thrust_mpc=...)` or uses PX4's default 0.5.
- **Travel** — Budget for slower motion than the target speed. In Position, try 0.7 m/s unless the task requires less (small stick commands can stall). Keep default 3D settle radii (`goto` 0.25 m, `follow_path` 0.35 m) unless tighter control is required. `follow_path` flies the path continuously without stopping at its corners. Assert horizontal and vertical tolerances separately.
- **Holds** — Arrive with the desired yaw. `hold(duration, tolerance_m=...)` counts PX4 time and restarts when the drone leaves the tolerance; without a tolerance it only reports drift, as `hover(duration)` does. For consecutive holds at one waypoint, hold continuously for their combined duration plus one measurement second, then record both completions without another `goto()`. For a neutral Stabilized hold, arrive slowly, center controls, and verify the full hold in the bag.
- **Shapes** — For a Position orbit, put the center ahead of entry, follow at about 0.6 m/s with inward yaw, and check that at least 80% of moving bag samples face within 20° of the center. For a figure-eight, set the lobe centers on opposite sides of the crossing, separated by the sum of the radii. Check radii, directions, and the near-tangent join.
- **Landing** — Settle above the landing target and call `land()`. From Position or test-owned Offboard it descends to 1 m above launch before Auto Land. A direct Auto Land from several metres can bounce, and Position `goto()` to 0 m can stall. Verify 0 m AGL after touchdown and confirm disarm. `land()` returns at once with `already_landed` when the drone is already landed and disarmed.
- **Trials** — Run once per complete trial or requested mode. Re-arming can shift the PX4 origin within a run. Inspect each capture independently and finish with a complete flight for every requested mode.

For planned simulated Offboard loss, enter test-owned Offboard with `set_mode("offboard")` and use `stop_offboard_stream()`, which returns `stopped_px4_us`. Observe PX4's response with your own subscriptions and `wait_for`, then call `land()` if the test calls for recovery. It requests Auto Land directly during a reported failsafe. Follow the [fault observation rules](fault-testing.md#offboard-loss).

## Application-owned flight (feature phases)

The runner starts the application launch through Athena's wrapper (`sim_bringup/launch/feature_application.launch.py`), which remaps its PX4 control topics from `/fmu/in/*` to `/atlas/feature/*`: setpoints, vehicle commands and external-mode registration. The app keeps ordinary PX4 code and adds no remaps of its own; an AAA replay and the Pi use the same wrapper with every PX4 input topic. Its inputs reach PX4 only through the session's feature guard, so **the test must hold a `FlightSession` open while the app flies.** Sensor and estimator inputs are not remapped.

Hand the flight to the app with `feature_phase()`:

- **An app that arms and takes off by itself** (like PX4's Offboard example): call `flight.feature_phase(timeout_seconds=...)` right after `wait_ready()`, on the ground.
- **An app that waits for a pilot**: take off and hover in Position, then call `feature_phase()`. Atlas switches PX4 to Offboard once the app has streamed `OffboardControlMode` for 1.5 s, and keeps neutral sticks.

During the phase the guard forwards the app's setpoints, mode changes, arming, takeoff, landing, reposition, orbit and speed commands. It refuses low-level control (Offboard attitude, rate, thrust or actuator control, and `manual_control_input`), flight termination, forced arming, missions and configuration changes. A refusal fails the phase loudly, names the publishing node, and Atlas takes over. Outside a phase, the app's setpoints are dropped and its flight commands are refused; NAV_LAND is always forwarded.

The phase ends when `until(position, status)` is true, after `duration_seconds` of PX4 time, when the app publishes `done` or `land_request` as a `std_msgs/String` on `/atlas/feature/request` (optional and test-only; without Atlas nobody listens, so the app works the same), or when the app lands and PX4 disarms. Atlas then returns to `return_mode` (Position by default) or lands. The result's `ended_by` says which; it also reports `offboard_entry_seconds`, `offboard_entry_timestamp_us`, `return_seconds` and per-topic message counts. `on_sample(position, status)` gets each position sample. The phase raises on a PX4 failsafe, an early disarm in the air, or an app that neither primes Offboard nor sends a flight command within `start_timeout_seconds` (15 s). `offboard_handover(until, ...)` remains as a shorthand.

For a timed hold, create `HoldMonitor(duration_s=..., max_position_m=..., max_speed_mps=...)` from `sim_bringup.checks`. In `on_sample`, start calling `hold.add()` on arrival with PX4 time in seconds, horizontal error, and horizontal speed. End the phase with `until=lambda *_: hold.done` and get measurements from `hold.result()`, which raises for an incomplete hold. Keep callbacks short and analyze samples after landing.
