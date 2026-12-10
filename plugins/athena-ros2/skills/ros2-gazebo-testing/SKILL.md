---
name: ros2-gazebo-testing
description: Prepare Gazebo SDFs and verify an Athena ROS 2 scenario in Gazebo/PX4 with an X500 or Dev drone, including simulation required for AAA.
---

# ROS 2 Gazebo testing

Pass the host folder Codex launched in as `project_dir` to every Athena tool; it is mounted at `/home/ws`. Read the current `sim_bringup` helpers in the development container at `/opt/athena_ros2_plugin/scaffold/sim_bringup`.

Use the [agreed scenario](../athena-planning/SKILL.md) and [delivered ROS code](../ros2-development/SKILL.md). `run_simulation_test` starts Gazebo, PX4, ROS bridges, recording, and contact monitoring. The test command exercises and asserts the agreed behavior.

- **Ordinary flight** (`test_kind="flight"`, default). End with `FlightSession.land()` or verify fresh PX4 touchdown and disarm telemetry in the custom controller. If the test exits or times out armed, bounded runner recovery leaves the test failed. Check `result.json` → `flight_completion` for airborne, terminal, and recovery evidence.
- **Planned PX4 response** (`test_kind="failsafe"`). Assert the expected response during the agreed window. See [fault testing](references/fault-testing.md) for parameters, evidence, and recovery.
- **Ground-only probes** (`test_kind="diagnostic"`).

For AAA, run the complete physical scenario with `drone_model="dev_drone"` and the selected Dev SDF. Match the room, fixtures, clearance limits, start pose, route, mode handoffs, parameters, and shared criteria. The AAA pass must [replay the committed Atlas scenario](../ros2-aaa-testing/SKILL.md#simulate-the-scenario) with `atlas_bringup.simulate_scenario`, so the same scenario code flies the pilot inputs, mode handoffs, feature checks, touchdown, and disarm, including after a planned failsafe. Commit and publish the Atlas scenario files first. Pass the shared `application_launch`, `aaa_scenario_id`, and the clean Git checkout root as `source_repository_path` (`/home/ws` for a checkout at the workspace root, or `/home/ws/src/<feature-repository>`). Athena builds the committed Atlas scenario and checks that the installed supervisor and child start and that the Offboard topics have zero publishers while SITL is disarmed. It runs this check and starts the simulated Vicon relay and AAA's pinned `px4_ros_bridge`, through which PX4 navigates on it as it does at AAA, before `test_argv`. Keep extra worlds, obstacles, or faults in separate simulations.

The AAA fence, simulated Vicon, and Vicon-only PX4 estimator apply only to runs with `aaa_scenario_id`. When the plan has no AAA test, use the world, localization (GNSS included), and flight area the task needs; `FlightPolicy.open()` applies no fence, ceiling or speed limit.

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

Record measured feature behavior and link the result for each agreed criterion in the checklist. A passing run is the evidence; repeat it only for a pending requirement such as another agreed trial. If AAA is in scope, proceed to [AAA testing](../ros2-aaa-testing/SKILL.md). Deployment preflight rejects a pass that does not match the deployed commit, scenario, and launch, so rerun Gazebo after either changes.

## Simulation flight control

For test-owned piloting, use `atlas_bringup.flight.FlightSession` with `policy=FlightPolicy.open()` as a context manager with a test-owned ROS node; the session spins the node itself, so use `flight.wait_for()` instead of `rclpy.spin_once`. The runner routes the application's PX4 control topics through the session's feature guard, so keep a session open while the application flies and hand the flight over with `feature_phase()`, on the ground for an app that arms itself or in a Position hover for an app that waits for a pilot. Read the [FlightSession reference](references/flight-session.md) for frames, takeoff methods, travel, holds, shapes, landing, Offboard loss, and feature phases before writing the test.

## Evidence

`contacts.jsonl` and `flight_report.json` are written after the test exits. The flight runner fails unexpected contact (anything except gear on the floor) or an armed failsafe. Inspect `flight_report.summary.unexpected_contacts` and `flight_report.summary.armed_failsafe` for details.

Record measurements at timed checkpoints with `sim_bringup.test_support.write_step_event()`, for example `write_step_event("hold", vehicle_status, result=hold.result())`. Use `write_step_completed()` for observed faults. Report returned `scenario_steps` values and inspect the [automatic flight report](references/flight-report.md) alongside the test's pass/fail result. Use [fault testing](references/fault-testing.md) for recovery after a fault, including re-establishing a displaced pre-fault waypoint before a planned return leg.
