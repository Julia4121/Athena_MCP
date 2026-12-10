# FlightSession reference

Guidance for piloting Gazebo tests with `sim_bringup.flight.FlightSession`. The module docstrings in `/opt/athena_ros2_plugin/scaffold/sim_bringup/sim_bringup/flight.py` give the full API.

## Test-owned flight control

For test-owned control, use `sim_bringup.flight.FlightSession` as a context manager with a test-owned ROS node. Its blocking calls spin the node. Custom ROS controls are also available.

- **Frames and modes** — `wait_ready()` captures the heading after telemetry arrives. `takeoff(mode=...)` confirms mode before checking pre-arm health. Arming anchors the origin. `Pose` is launch-relative North/East/Up with absolute PX4 yaw. `forward_right_pose()` uses measured heading. For a fixed world yaw, use `pose_from_forward_right()` with NED heading `π/2 − world_yaw`. For yaw 0° facing +X, `pose_from_forward_right(6, 4, 3, π/2)` gives north −4 m, east +6 m. Use `set_mode()` before movement as needed and assert the observed mode on every leg and transit.
- **Travel** — Budget for slower motion than the target speed. In Position, try 0.7 m/s unless the task requires less (small stick commands can stall). Keep default 3D settle radii (`goto` 0.25 m, `follow_path` 0.35 m) unless tighter control is required. Assert horizontal and vertical tolerances separately.
- **Holds** — Arrive with the desired yaw. `hover(duration)` uses PX4 time. For consecutive holds at one waypoint, hold continuously for their combined duration plus one measurement second, then record both completions without another `goto()`. For a neutral Stabilized hold, arrive slowly, center controls, and verify the full hold in the bag. `hover()` actively controls.
- **Shapes** — For a Position orbit, put the center ahead of entry, follow at about 0.6 m/s with inward yaw, and check that at least 80% of moving bag samples face within 20° of the center. For a figure-eight, set the lobe centers on opposite sides of the crossing, separated by the sum of the radii. Check radii, directions, and the near-tangent join.
- **Landing** — Settle above the landing target and call `land()`. From Position or test-owned Offboard it descends to 1 m above launch before Auto Land. A direct Auto Land from several metres can bounce, and Position `goto()` to 0 m can stall. Verify 0 m AGL after touchdown and confirm disarm.
- **Trials** — Run once per complete trial or requested mode. Re-arming can shift the PX4 origin within a run. Inspect each capture independently and finish with a complete flight for every requested mode.

For planned simulated Offboard loss, enter test-owned Offboard with `set_mode("offboard")` and use `stop_offboard_stream()`, which returns `stopped_px4_us`. Spin the node while observing PX4's response, then call `land()` if the test calls for recovery. It requests Auto Land directly during a reported failsafe. Follow the [fault observation rules](fault-testing.md#offboard-loss).

## Application-owned Offboard (pilot handoff)

Take off and hover in Position with `FlightSession` acting as pilot. Use `offboard_handover(until, timeout_seconds=..., on_sample=...)`. It waits for about one second of application `OffboardControlMode`, raises with the publisher count if the stream misses `stream_timeout_seconds` (default 15 s), then switches modes while keeping neutral sticks and leaving setpoints to the application. `on_sample(position, status)` gets each position sample. The session returns to Position when `until(position, status)` is true and raises on early mode exit or failsafe. Then call `land()`. Keep mode changes in the public session API. `set_mode("offboard")` starts competing setpoints in this case. Use the returned `priming_to_offboard_seconds` (from first heartbeat), `offboard_entry_timestamp_us`, `offboard_seconds`, and `return_seconds` for timing.

For a timed hold, create `HoldMonitor(duration_s=..., max_position_m=..., max_speed_mps=...)`. In `on_sample`, start calling `hold.add()` on arrival with PX4 time in seconds, horizontal error, and horizontal speed. End the handoff with `lambda *_: hold.done` and get measurements from `hold.result()`, which raises for an incomplete hold. Keep callbacks short and analyze samples after landing. Sticks and setpoints publish only while spinning (inside session calls or `rclpy.spin_once`). A pause over about half a second can cause manual-control loss.
