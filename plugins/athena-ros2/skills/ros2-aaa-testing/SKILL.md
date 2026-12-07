---
name: ros2-aaa-testing
description: Deploy the simulation-verified ROS 2 application to the Athena Pi, check it with propellers off, and verify the agreed scenario at AAA under Atlas supervision.
---

# Supervised AAA verification

Pass the absolute host folder Codex launched in as `project_dir` on every Athena tool call. The container sees the selected workspace at `/home/ws`. An explicit `ATHENA_WORKSPACE` overrides the launch folder.

Read the [flight workflow](../../docs/flight-workflow.md) for commands, paths, tool inputs, and how to resume a running job. Use the agreed [AAA variant](../athena-planning/SKILL.md) and the application launch verified by [Gazebo testing](../ros2-gazebo-testing/SKILL.md).

## Order of work

After starting each job, record its ID and poll `aaa_status` until it succeeds or fails before starting a dependent job. Tell the operator when hardware or the dashboard needs their action. After approval or an interruption, resume monitoring by the same job ID.

1. Write the Atlas scenario files described below in the feature repository and commit them with the feature code. Atlas reads them from the deployed commit, so they must be in the commit that passes Gazebo and is deployed.
2. Verify a passing Gazebo run of the exact planned AAA scenario with `inputs.drone_model` set to `dev_drone` in `result.json`. Compare the recorded room layout and limits, start pose, route, mode handoffs, scenario parameters, and shared pass criteria against the physical plan and active AAA setup. Confirm the same installed launch and exact clean feature commit. If a matching pass is missing, run the scenario with the Dev drone first. Follow the runbook for published commits and manifest pins.
3. Call `preflight_onboard` for the pinned feature repository and resolve any reported SSH, Git, or hotspot setup errors. Obtain a fresh operator confirmation that PX4 is disarmed and the propellers are removed, then call `deploy_onboard` with `props_removed_confirmed=true`. The deployment job handles any required Pi network switch.
4. Call `check_onboard` with a fresh propeller-removal confirmation, the Pi launch arguments for the agreed variant, and feature-specific expected topics. The job verifies the Pi commit, runs the launch while disarmed, records its log, and stops it after confirmed disarm.
5. Call `prepare_aaa` with the deployment job ID, scenario ID, and the planned `fence_profile` (`original` or `alternative`). Use the reported takeoff pose in that profile. The operator handles placement, Vicon, QGroundControl, RC, and fresh dashboard flight approval.
6. Call `run_aaa_test` with the deploy, check, and prepare job IDs. It starts the launch recorded by the successful Pi check under Atlas supervision. The controller waits for the operator's arm and mode actions.
7. Verify the flight evidence and report the result.

End ordinary flights with the planned landing and PX4 touchdown and disarm checks. For a planned failsafe, observe the expected response within the agreed window, then use Atlas and the operator to supervise recovery through touchdown and disarm. Atlas's abort criteria still apply. Record the failsafe observation and the recovery outcome separately.

Diagnose failures from the job status, logs, and Atlas evidence. Resolve recoverable issues within the approved plan. If the scenario or feature revision changes, obtain a matching Gazebo pass before redeploying. Before any new physical attempt, verify the previous aircraft state and obtain the applicable fresh operator confirmations and dashboard approval. If safe recovery or a prerequisite needs the operator, report the specific action and keep the remaining criteria pending.

## Verify the deployed ROS feature

Exercise the installed application in the agreed physical scenario and put each feature-specific pass check in its Atlas step. Record the inputs or pilot actions, expected response, thresholds, and observed values. Use fresh ROS outputs for the feature's behavior and corroborate physical motion or mode changes with Vicon or PX4 telemetry. Include those inputs and outputs in the recording. The props-off check verifies startup and topic availability. The supervised flight verifies the application response on hardware.

Use portable maneuvers when their measured checks cover the agreed criteria. When the feature needs additional checks, implement them in the Atlas Python scenario. Use the step callback to raise on a failed check or missing required evidence, and save the measured values with `context.event()` or in the run artifacts.

## Atlas scenario files

Commit `athena/aaa/<scenario_id>/manifest.json` and `athena/aaa/<scenario_id>/scenario.py` in the feature repository. The plugin's `examples/aaa/` folder has complete examples. The installed ROS application on the Pi flies the route. The module prompts the operator, records step progress, and checks the feature against live Vicon or ROS evidence. It never arms; the Atlas runner owns arming, the watchdog, and landing.

The manifest is a JSON object with:

- `recording_topics`: a list of `{"topic": ..., "message_type": ...}` entries to record in the bag, for example `{"topic": "/fmu/out/vehicle_local_position", "message_type": "px4_msgs/msg/VehicleLocalPosition"}`. Atlas adds the installed version suffix to `/fmu/` topics.
- `scenarios`: exactly one scenario object with these fields:
  - `scenario_id`: matches the folder name and the tool argument.
  - `feature_package`: the deployed ROS package.
  - `scenario_deadline_seconds`: a positive integer.
  - `steps`: the ordered plan. Each step has a `step_id` and an integer `time_budget_seconds`, and may have a dashboard `label`.
  - Optional dashboard text: `name`, `objective`, and `success_criteria` and `failure_criteria` as lists of strings. Use the shared scenario's checkpoints and criteria.

The module defines `run(context, scenario)`, where `scenario` is the manifest entry and `context` is an `atlas_bringup.scenario_context.ScenarioContext`:

- `context.run_step(step_id, callback)` runs the next planned step and returns the callback's result. Steps must run in manifest order and all must complete. A step fails when its callback raises or exceeds its time budget.
- `context.wait_for_condition(condition, timeout_seconds=..., description=...)` polls `condition()` until it returns true, the timeout passes, or the scenario deadline passes.
- `context.ask_operator(message, choices=("READY", "CANCEL"))` shows a dashboard prompt and returns the answer. `CANCEL` raises.
- `context.flight_command(command, param1=..., ..., param7=...)` publishes a PX4 `VehicleCommand`. Only `NAV_TAKEOFF`, `NAV_LAND`, `NAV_RETURN_TO_LAUNCH`, and `DO_SET_MODE` are allowed. `context.request_land()` sends `NAV_LAND`.
- `context.event(kind, step_id=None, message="")` adds an entry to the run's `steps.jsonl`.
- `context.node` is an rclpy node that already spins in the background; create subscriptions on it. `context.artifact_dir` is the run's evidence folder.

Preflight readiness requires that no node publishes PX4 Offboard control mode or trajectory setpoints before arming. While the scenario runs, the runner fails the attempt and requests landing in any of these cases:

- the scenario deadline or a step budget passes;
- PX4 or Vicon telemetry goes stale or invalid;
- PX4 reports a failsafe;
- more than one node publishes either Offboard topic.

## Report

Report a real-drone pass only with a matching simulation commit, verified Pi commit, feature-specific Atlas result `passed`, `flight_started=true`, evidence that the deployed ROS feature met the agreed physical criteria, and confirmed landing and disarm. Link the observed results for each physical criterion and identify the criteria covered only in Gazebo. If landing or disarm is uncertain, leave the live stack and Pi launch available to the operator and report it immediately.
