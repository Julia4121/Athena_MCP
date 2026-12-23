---
name: ros2-gazebo-testing
description: Validate an Athena ROS 2 feature in Gazebo and PX4 SITL, including the matching Dev-drone replay required for supervised AAA flight.
---

# ROS 2 Gazebo testing

Pass the [workflow evaluation ID](../athena-planning/references/workflow.md#record-the-evaluation) to each `run_simulation_test` call, which logs the run interval and result. If starting here, begin an evaluation before preparation when setup decisions need timing. Record waits for operator choices. For a Gazebo-only task, mark AAA skipped and close the evaluation.

## Choose the run

Use the [confirmed flight parameters](../athena-planning/SKILL.md#confirm-flight-parameters) and [agreed tolerances](../athena-planning/references/flight-planning.md#choose-flight-tolerances). Resolve any open choices before running the affected scenario.

- **Gazebo only.** Use the agreed vehicle, world, flight area, and localization. For test-owned flight, use `FlightSession` with `FlightPolicy.open()` inside isolated simulation. For a supervised feature phase, keep the test session open while the application launches under Athena's supervisor. [FlightSession reference](references/flight-session.md)
- **AAA replay.** Follow the [AAA replay procedure](../ros2-aaa-testing/references/validation.md#replay) for the committed Atlas scenario and shared launch. Carry its qualifying result into AAA deployment.

## Inputs

- Use the [SDF workflow](references/sdf-inputs.md) to stage and validate the agreed inputs in the workspace. Pass `world_sdf` and the agreed spawn pose.
- Pass a compatible `drone_sdf` for `drone_model="x500"`, or use `drone_model="dev_drone"` with a custom SDF if selected. The bundled Dev model starts grounded at `spawn_pose.z_m` 0.058 m above the floor. Its gear contacts are `foot_0` through `foot_3`. Add the optional OV9281 through the configurator before recording `/rgb_camera/image` and `/rgb_camera/camera_info` for VIO.
- For Gazebo-only vision tests, run the agreed pose source and enable rendering for camera-based VIO. Feed timestamped PX4-frame odometry to `/fmu/in/vehicle_visual_odometry`, configure `EKF2_EV_CTRL`, and set `EKF2_GPS_CTRL=0` for vision-only runs. Verify fusion and valid local position before position-controlled flight. [PX4 topics and types](references/px4-dds.md)

## Steps

1. **Write assertions.** Exercise the application's normal entry point through its first PX4 publish with installed message types, even when the harness pilots. Use `sim_bringup.test_support.px4_subscription_qos()` for telemetry. Measure visits with `count_visits()` and compare with any application count. Use `HoldMonitor` live or `check_hold()` on the bag. Time budgets from their named events using PX4 timestamps or `/clock`. Check affected criteria and use `estimate_path_budget()` when routes change. Preserve forward/right signs (right is positive), PX4 NED, and Gazebo ENU. [PX4 telemetry](references/px4-dds.md) · [Flight report](references/flight-report.md)
2. **Launch.** Pass the vehicle, world, spawn pose, installed `application_launch` filename without `launch/`, and `test_argv` to `run_simulation_test`. If the test launches the app, build it when needed and omit `application_launch`. Invoke non-executable Python scripts with `["python3", "<path>"]`. Use the agreed `headed` value for runs and retries, and workspace defaults for choices left open. Set `disable_rendering_sensors=True` when appropriate for nonvisual tests. Choose `test_kind="flight"` for ordinary flight, `"failsafe"` for an agreed PX4 response, or `"diagnostic"` for ground-only checks. [Fault observation and recovery](references/fault-testing.md)
3. **Follow the run.** Poll a returned `job_id` with `simulation_status`, the same `project_dir`, up to 30 seconds per wait, and the latest `revision` as `after_revision`. Report meaningful phase changes. In headed mode, the viewer opens after Gazebo and PX4 are ready. Use `sim_exec` for live inspection. Recover the terminal result after interruptions before retrying or reporting a pass.
4. **Verify and diagnose.** Record checkpoints with `write_step_event()` and fault steps with `write_step_completed()`. Check `scenario_steps`, `result.json`, and its `flight_completion`. Ordinary flights require observed takeoff, touchdown, and disarm. Runner Auto Land recovery, unexpected contact, and armed PX4 failsafes fail an ordinary flight. Use logs, `flight_report.json`, and the bag to diagnose failures and reproduce assertion failures offline. For startup failures, compare settings in `startup_status.json` and check mode, fusion, and QoS. For takeoff timeouts, check altitude shortfall, climb rate, and thrust before extending the timeout. Rerun the full scenario when a change affects flight evidence. Keep the agreed drone and SDFs unless the user approves a switch.

Link measured evidence for each criterion and record blockers and unverified checks. Repeat a pass only for a pending requirement. Once a Gazebo-only checklist is closed, [finalize the runs](../athena-planning/references/workflow.md#finalize-runs).

Use volatile sensor-data QoS for Gazebo-bridged `/clock` and `/drone/contact` subscriptions. Time each hold from arrival with `HoldMonitor`'s fixed arrival grace, and never wait for the vehicle to settle before starting the timer. When an independent recorder scores the run, match the check to its telemetry, speed limits, and clock. If that scorer starts its window later, for example after the PX4 estimate settles, or measures with bag receipt timestamps, extend the hold so the scorer's window still covers the full dwell in both simulation and elapsed time. For landing, verify sustained gear contact through touchdown and disarm. A brief gear touch followed by a rebound can fail contact checks even when the next touchdown succeeds.

For an explicit goal to pass the Gazebo checks, diagnose each terminal failure, fix demonstrated code defects, run the affected package checks, and rerun the agreed scenario within scope and any agreed budget. Use the final result and recorded assertions for the revision under test to decide completion. Keep the agreed acceptance criteria. Report unresolved blockers or exhausted budget with the last verified result. A Gazebo-only goal ends with its simulation checklist.
