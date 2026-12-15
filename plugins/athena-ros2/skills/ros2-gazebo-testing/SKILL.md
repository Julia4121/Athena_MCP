---
name: ros2-gazebo-testing
description: Validate an Athena ROS 2 feature in Gazebo and PX4 SITL, including the matching Dev-drone replay required for supervised AAA flight.
---

# ROS 2 Gazebo testing

Pass the task's `evaluation_id` to each `run_simulation_test` call. The tool logs the simulation interval and result. If starting directly with Gazebo, begin an evaluation before test preparation if there are setup decisions to time. Use `wait_started` and `wait_finished` around operator choices. Close a Gazebo-only task with its observed outcome and mark AAA skipped.

Use the agreed acceptance checklist and delivered ROS code. Pass the host folder Codex launched in as `project_dir` to Athena tools. The workspace mounts at `/home/ws`. Use `sim_exec` on the simulation server to inspect live ROS or Gazebo state in the simulation container.

Use the workspace's simulation defaults for options the task leaves open. When `run_simulation_test` returns a `job_id`, follow it with `simulation_status` and the same `project_dir`. Wait up to 30 seconds per call and pass the last `revision` as `after_revision`. Report meaningful phase changes while the run is in progress. For a watched run, explain that the viewer opens after Gazebo and PX4 are ready if it is still building or starting. Read the terminal result before retrying or reporting a pass.

## Choose the run

- **Gazebo only.** Use the agreed vehicle, world, flight area, and localization, including GNSS when appropriate. Construct a test-owned `FlightSession` with `FlightPolicy.open()` inside isolated simulation. The feature guard still checks application commands and modes.
- **AAA replay.** Run the committed Atlas scenario with the Dev drone, the shared application launch, and the planned room, fixtures, takeoff pose, fence profile, and checks. Use the [AAA replay inputs](../ros2-aaa-testing/SKILL.md#simulate-the-scenario). Put extra worlds, obstacles, or faults in separate runs.

The AAA replay uses Atlas's AAA policy and feature guard. Portable scenarios and opted-in Python scenarios load the saved room polygon. The application supervisor watches for arming while Atlas is detached, and Atlas verifies the heartbeat acknowledgment before it arms SITL. PX4 fuses simulated Vicon through the pinned bridge and uses the AAA estimator, battery, and Return settings. The independent Atlas flight watchdog, SH arming authorization, and PX4 room geofence are part of [physical AAA flight](../../docs/flight-workflow.md#gazebo-only-and-aaa-safety-comparison).

## Inputs

- Use the [SDF workflow](references/sdf-inputs.md) to stage supplied inputs, configure missing ones, and validate the world. Put generated fixtures in `<workspace>/agent/athena/fixtures/<scenario-id>/`. Use `build_world` for room fixtures or for placing models in an existing world. Pass `world_sdf` and the agreed spawn pose.
- When the task specifies X500, use `drone_model="x500"` and pass the selected compatible `drone_sdf`. When it specifies Dev, use `drone_model="dev_drone"` and pass a custom SDF only if selected. The bundled Dev model starts grounded at `spawn_pose.z_m` 0.058 m above the floor. Its gear contacts are `foot_0` through `foot_3`. Record `/rgb_camera/image` and `/rgb_camera/camera_info` when the checks need them.
- For Gazebo-only vision tests, run the agreed estimator or pose source. Enable rendering sensors for camera-based VIO. Feed timestamped PX4-frame odometry to `/fmu/in/vehicle_visual_odometry`, configure `EKF2_EV_CTRL`, and use `EKF2_GPS_CTRL=0` for vision-only runs. Verify fusion and valid local position before position-controlled flight. For AAA replay, Athena starts simulated Vicon and the pinned bridge. [PX4 topics and types](references/px4-dds.md)

## Steps

1. **Write assertions for the agreed checks.** Exercise the application through its normal entry point, including its first PX4 publish with installed message types, even when the harness pilots. Use `sim_bringup.test_support.px4_subscription_qos()` for PX4 telemetry. Derive path geometry and headings from the plan. Count recorded checkpoint visits with `count_visits()` and compare them with any application-reported count. Use `HoldMonitor` live or `check_hold()` on the bag, and time each budget from its named event using PX4 timestamps or `/clock`. When a route changes, use `estimate_path_budget()` and check the affected criteria. Preserve forward/right signs (right is positive), PX4 NED, and Gazebo ENU.
2. **Launch the test.** Call `run_simulation_test` with the vehicle, world, spawn pose, installed `application_launch` filename without `launch/`, and `test_argv`. For a standalone test that launches its own application, build it with `build_packages` when needed and omit `application_launch`. Use `["python3", "<path>"]` for a non-executable script. When the user chooses how to run, pass `headed=True` to show the viewer or `headed=False` to run headless. Use the chosen mode for retries. Use `disable_rendering_sensors=True` for nonvisual tests when appropriate. It disables camera and lidar rendering while preserving collisions and PX4 flight sensors.
3. **Check the outcome.** Use default `test_kind="flight"` for an ordinary flight with confirmed takeoff, touchdown, and disarm. Runner Auto Land recovery leaves an ordinary test failed. Use `test_kind="failsafe"` to assert an agreed PX4 response and `test_kind="diagnostic"` for ground-only probes. For a planned fault, record the response window and agreed recovery separately. [Fault observation and landing](references/fault-testing.md)
4. **Diagnose and finish.** Recover the existing result after an interruption before retrying. Read `result.json` for the last phase, exits, diagnostics, and `flight_completion`, then inspect the corresponding logs, `flight_report.json`, and bag. For startup or pre-arm failures, compare requested and applied settings in `startup_status.json` and check mode, estimator fusion, and telemetry QoS. For a takeoff timeout, check altitude shortfall, climb rate, and thrust before increasing the timeout. Use saved telemetry to reproduce logic or assertion failures offline. Rerun the full scenario after a change that affects flight evidence. Keep the agreed drone and SDFs for retries and obtain approval to switch them. When the checklist is closed and no AAA stage follows, call `finalize_runs` and report which runs it kept and where the archive is.

## Flight control and evidence

Use the [FlightSession reference](references/flight-session.md) for test-owned flight, feature hand-offs, and landing. The application publishes directly to PX4. With `application_launch`, Athena starts the application under a supervisor. Keep the test's session open during a supervised feature phase. Atlas observes PX4 inputs and can stop the application and take over after a violation.

Record checkpoint measurements with `write_step_event()` and observed fault steps with `write_step_completed()`. Check the returned `scenario_steps` and the [flight report](references/flight-report.md). Ordinary flights fail on unexpected contact or an armed PX4 failsafe. Inspect `flight_report.summary.unexpected_contacts` and `flight_report.summary.armed_failsafe`.

Link the measured result for each criterion. If blocked, record the prerequisite and unverified criteria. Repeat a pass only for a pending requirement. When physical AAA is in scope, continue with the [AAA skill](../ros2-aaa-testing/SKILL.md) after the matching replay passes.
