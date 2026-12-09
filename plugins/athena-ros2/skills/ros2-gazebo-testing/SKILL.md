---
name: ros2-gazebo-testing
description: Prepare Gazebo SDFs and verify an Athena ROS 2 scenario in Gazebo/PX4 with an X500 or Dev drone, including simulation required for AAA.
---

# ROS 2 Gazebo testing

Pass the absolute host folder Codex launched in as `project_dir` to every Athena tool. The container mounts the selected workspace at `/home/ws`. `ATHENA_WORKSPACE` can override the launch folder. Read the current `sim_bringup` helpers in the development container at `/opt/athena_ros2_plugin/scaffold/sim_bringup`.

Use the [agreed scenario](../athena-planning/SKILL.md) and [delivered ROS code](../ros2-development/SKILL.md). `run_simulation_test` starts Gazebo, PX4, ROS bridges, recording, and contact monitoring. The test command exercises and asserts the agreed behavior.

- **Ordinary flight** (`test_kind="flight"`, default). End with `FlightSession.land()` or verify fresh PX4 touchdown and disarm telemetry in the custom controller. If the test exits or times out armed, bounded runner recovery leaves the test failed. Check `result.json` → `flight_completion` for airborne, terminal, and recovery evidence.
- **Planned PX4 response** (`test_kind="failsafe"`). Assert the expected response during the agreed window. See [fault testing](references/fault-testing.md) for parameters, evidence, and recovery.
- **Ground-only probes** (`test_kind="diagnostic"`).

For AAA, run the complete physical scenario with `drone_model="dev_drone"` and the selected Dev SDF. Match the room, fixtures, clearance limits, start pose, route, mode handoffs, parameters, and shared criteria. Exercise the scripted pilot sequence that Atlas will run at AAA, including pilot inputs that trigger the feature and the handback to Atlas. Replay the same Atlas scenario in simulation where supported. Include planned touchdown and disarm, including after a failsafe observation. Pass the shared `application_launch`, `aaa_scenario_id` and the clean Git checkout root as `source_repository_path`. Athena builds the committed Atlas scenario and checks that the installed supervisor and child start and that the Offboard topics have zero publishers while SITL is disarmed. It runs this check before `test_argv`. Keep extra worlds, obstacles, or faults in separate simulations.

## Inputs

Use the [SDF workflow](references/sdf-inputs.md) to generate missing inputs with the configurator, stage supplied files, and complete and validate world copies before launch. Put generated fixtures under `<workspace>/agent/athena/fixtures/<scenario-id>/`. Use `build_world` for preset furniture and pillars in an empty room or to place custom Gazebo models in an existing world. Pass `world_sdf` and the spawn pose for either vehicle.

- **X500** — Pass the selected compatible `drone_sdf`.
- **Dev** — Select `drone_model="dev_drone"` for Dev PX4 defaults and pass the selected `drone_sdf` if configured. Omitting it uses the bundled SDF. For a grounded start, place `spawn_pose.z_m` 0.058 m above the floor. Landing contacts are `foot_0` through `foot_3`. For camera tasks, record `/rgb_camera/image` and `/rgb_camera/camera_info` as needed.

Keep the agreed localization on every run. For VIO, enable rendering sensors and start the estimator with the camera and IMU topics. For external vision, start the agreed pose source (for example Gazebo pose simulating Vicon). For either, feed timestamped odometry in PX4 frames to `/fmu/in/vehicle_visual_odometry` and set `EKF2_EV_CTRL` in `px4_parameters`. Set `EKF2_GPS_CTRL=0` for vision-only runs. Verify fusion and valid local position before position-controlled flight. Use the [PX4/DDS reference](references/px4-dds.md) for topics and types. If preflight fails, check sensors, world systems, and estimator inputs and settings before changing the SDF.

## Steps

1. Use the checkpoints, modes, budgets, and thresholds in the accepted checklist. Review affected entries if the inputs changed. Use `estimate_path_budget()` for distance and time when the route changes. Preserve plan forward/right signs in targets, events, and reports (right is positive). PX4 local coordinates are NED and Gazebo world coordinates are ENU.
2. Use the implementation and test references in the checklist. Fill in missing assertions before flight.
   - Exercise the application through its normal entry point with simulated inputs. Assert it runs and produces the agreed outputs or behavior even when the harness pilots. Exercise its first publish with installed PX4 message types and check fields and timestamps. Subscribe to PX4 with `sim_bringup.test_support.px4_subscription_qos()` for best-effort telemetry.
   - Derive reference geometry independently from the plan (two circular lobes require two circles). Check moving samples against planned centers and radii. Derive expected heading or other path-dependent values at the nearest planned point.
   - Count exact completions from the recorded path with `sim_bringup.checks.count_visits(path, point, enter_m=..., leave_m=...)` and require every planned part, such as each lobe's far point. Compare that count with the application's report. Time and path length alone cannot establish counts.
   - Use `sim_bringup.checks.HoldMonitor` live and `check_hold()` on saved bags. Count the planned duration from arrival, with only the built-in two-second grace for overshoot. If a hold breaks after that grace, slow the arrival. Measure each budget from its named event using PX4 timestamps or `/clock`.
3. Call `run_simulation_test` with the chosen vehicle, world, spawn pose, and command. It builds the application and its dependencies when `application_launch` is provided. If the test command starts an installed application itself, use `build_packages` when it still needs that build.
   - For an Athena-launched application, pass the installed `application_launch` filename without `launch/`. Omit it if the test starts the code. Use `test_argv=["python3", "<path>"]` for a non-executable script.
   - Use `disable_rendering_sensors=True` in nonvisual tests to remove camera and lidar rendering while preserving collisions and PX4 flight sensors. Add `px4_parameters` and `record_topics` as needed.
   - Keep default PX4 landing parameters with `FlightSession.land()` for ordinary flights. For a native PX4 response that lands the vehicle, use the [fault landing settings](references/fault-testing.md#recovery-and-landing), verify applied parameters in the PX4 log, and inspect gear-to-floor contact onset speeds.
   - Set `headed=True` on every run and retry if the user chose to watch. Otherwise run headless.
4. Wait for the complete result. After a connection interruption, recover the existing result before retrying. Inspect the last phase, exits, and diagnostics in `result.json` and the corresponding logs, `flight_report.json`, and bag.
5. Report failures as progress and fix independent issues together. Reproduce logic faults with recorded telemetry in unit tests. Check changed assertions offline with `dev_exec` after sourcing `<artifacts.scaffold_install>/setup.bash` from `result.json`. Call `sim_bringup.flight_report.read_bag(<artifact_dir>)`, which reads spawn yaw from the result and accepts `spawn_yaw_rad` as an override.
   - For startup or pre-arm issues, compare requested and observed parameters in `startup_status.json`. Check actual mode, link, pre-arm health, failsafe flags, and local/global position validity in the PX4 log and bag. Health is mode-specific (Auto Loiter can require global position during vision-only runs). Confirm any ROS probe receives status with the matching QoS.
   - For `takeoff()` timeouts, check reported altitude shortfall and climb rate. When climb stalls below target, check thrust or `MPC_THR_HOVER` before increasing the timeout.
   - Rerun the complete scenario after setup, control, or flight code changes, or when saved evidence cannot verify the fix. Keep the selected drone and SDFs for retries and probes. Get approval to switch them. Continue to a pass on the delivered code, a specific blocker, or a user stop. If blocked, link evidence and name the prerequisite and unverified criteria.

## After a passing run

Record measured feature behavior and link the result for each agreed criterion in the checklist. An ordinary flight pass sets `next_step`. Repeating a passing ordinary flight with the same source and simulation inputs requires `rerun_after_pass_reason` naming a pending requirement, such as another agreed trial. Changed runs can proceed directly.

If AAA is in scope, proceed to [AAA testing](../ros2-aaa-testing/SKILL.md). Reuse a pass only if it matches the Dev drone, scenario, launch, and exact clean commit and confirms planned touchdown and disarm without runner recovery. Rerun Gazebo if the scenario or commit changes.

## Simulation-only flight control

For test-owned control, use `sim_bringup.flight.FlightSession` as a context manager with a test-owned ROS node. Its blocking calls spin the node. Custom ROS controls are also available.

- **Frames and modes** — `wait_ready()` captures the heading after telemetry arrives. `takeoff(mode=...)` confirms mode before checking pre-arm health. Arming anchors the origin. `Pose` is launch-relative North/East/Up with absolute PX4 yaw. `forward_right_pose()` uses measured heading. For a fixed world yaw, use `pose_from_forward_right()` with NED heading `π/2 − world_yaw`. For yaw 0° facing +X, `pose_from_forward_right(6, 4, 3, π/2)` gives north −4 m, east +6 m. Use `set_mode()` before movement as needed and assert the observed mode on every leg and transit.
- **Travel** — Budget for slower motion than the target speed. In Position, try 0.7 m/s unless the task requires less (small stick commands can stall). Keep default 3D settle radii (`goto` 0.25 m, `follow_path` 0.35 m) unless tighter control is required. Assert horizontal and vertical tolerances separately.
- **Holds** — Arrive with the desired yaw. `hover(duration)` uses PX4 time. For consecutive holds at one waypoint, hold continuously for their combined duration plus one measurement second, then record both completions without another `goto()`. For a neutral Stabilized hold, arrive slowly, center controls, and verify the full hold in the bag. `hover()` actively controls.
- **Shapes** — For a Position orbit, put the center ahead of entry, follow at about 0.6 m/s with inward yaw, and check that at least 80% of moving bag samples face within 20° of the center. For a figure-eight, set the lobe centers on opposite sides of the crossing, separated by the sum of the radii. Check radii, directions, and the near-tangent join.
- **Landing** — Settle above the landing target and call `land()`. From Position or test-owned Offboard it descends to 1 m above launch before Auto Land. A direct Auto Land from several metres can bounce, and Position `goto()` to 0 m can stall. Verify 0 m AGL after touchdown and confirm disarm.
- **Trials** — Run once per complete trial or requested mode. Re-arming can shift the PX4 origin within a run. Inspect each capture independently and finish with a complete flight for every requested mode.

For planned simulated Offboard loss, enter test-owned Offboard with `set_mode("offboard")` and use `stop_offboard_stream()`, which returns `stopped_px4_us`. Spin the node while observing PX4's response, then call `land()` if the test calls for recovery. It requests Auto Land directly during a reported failsafe. Follow the [fault observation rules](references/fault-testing.md#offboard-loss).

## Application-owned Offboard (pilot handoff)

Take off and hover in Position with `FlightSession` acting as pilot. Use `offboard_handover(until, timeout_seconds=..., on_sample=...)`. It waits for about one second of application `OffboardControlMode`, raises with the publisher count if the stream misses `stream_timeout_seconds` (default 15 s), then switches modes while keeping neutral sticks and leaving setpoints to the application. `on_sample(position, status)` gets each position sample. The session returns to Position when `until(position, status)` is true and raises on early mode exit or failsafe. Then call `land()`. Keep mode changes in the public session API. `set_mode("offboard")` starts competing setpoints in this case. Use the returned `priming_to_offboard_seconds` (from first heartbeat), `offboard_entry_timestamp_us`, `offboard_seconds`, and `return_seconds` for timing.

For a timed hold, create `HoldMonitor(duration_s=..., max_position_m=..., max_speed_mps=...)`. In `on_sample`, start calling `hold.add()` on arrival with PX4 time in seconds, horizontal error, and horizontal speed. End the handoff with `lambda *_: hold.done` and get measurements from `hold.result()`, which raises for an incomplete hold. Keep callbacks short and analyze samples after landing. Sticks and setpoints publish only while spinning (inside session calls or `rclpy.spin_once`). A pause over about half a second can cause manual-control loss.

## Evidence

`contacts.jsonl` and `flight_report.json` are written after the test exits. The flight runner fails unexpected contact (anything except gear on the floor) or an armed failsafe. Inspect `flight_report.summary.unexpected_contacts` and `flight_report.summary.armed_failsafe` for details.

Record measurements at timed checkpoints with `sim_bringup.test_support.write_step_event()`, for example `write_step_event("hold", vehicle_status, result=hold.result())`. Use `write_step_completed()` for observed faults. Report returned `scenario_steps` values and inspect the [automatic flight report](references/flight-report.md) alongside the test's pass/fail result. Use [fault testing](references/fault-testing.md) for recovery after a fault, including re-establishing a displaced pre-fault waypoint before a planned return leg.
