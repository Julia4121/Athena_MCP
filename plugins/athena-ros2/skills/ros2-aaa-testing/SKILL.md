---
name: ros2-aaa-testing
description: Ground-check the simulation-verified ROS 2 application on the Athena Pi and verify the agreed scenario at AAA under Atlas supervision.
---

# Supervised AAA verification

Pass the absolute host folder Codex launched in as `project_dir` to every Athena tool. The container mounts the selected workspace at `/home/ws`. `ATHENA_WORKSPACE` can override the launch folder. Follow the [flight runbook](../../docs/flight-workflow.md) for tool inputs, commit and manifest pins, and resuming jobs.

## Order of work

Record each job ID and poll `aaa_status` to its terminal state before starting a dependent job. Tell the operator when hardware or the dashboard needs their action. Resume by the same ID after approval or interruption.

1. Commit the Atlas files below with the feature code before the [matching Gazebo run](../ros2-gazebo-testing/SKILL.md). Verify that `inputs.drone_model` is `dev_drone` in `result.json` and that the pass covers the exact clean deploy commit and installed launch. Compare layout, limits, start pose, route, mode handoffs, parameters, and shared criteria with the [agreed AAA variant](../athena-planning/SKILL.md#aeroaquaarena-aaa) and active setup. Obtain a new matching pass if either the commit or scenario changes.
2. Run `preflight_onboard` for the pinned repository and resolve SSH, Git, or hotspot issues. Obtain fresh operator confirmation of PX4 disarm and the ground setup, then call `deploy_onboard` with `props_removed_confirmed=true` or `protected_ground_setup_confirmed=true` per the [runbook](../../docs/flight-workflow.md#pi-deployment-and-aaa-test). The job handles required Pi network switches.
3. Obtain fresh ground setup confirmation for `check_onboard`. Pass the applicable confirmation flag, agreed Pi launch arguments, and feature-specific expected topics. For props-on checks, everyone stays behind the AAA-approved boundary until launch shutdown and PX4 disarm are confirmed. If either is uncertain, the operator verifies both before anyone approaches.
4. Call `prepare_aaa` with the deploy job ID, scenario ID, and planned `fence_profile` (`original` or `alternative`). Use its reported takeoff pose. The operator handles placement, Vicon, QGroundControl, RC, and fresh dashboard flight approval.
5. Call `run_aaa_test` with the deploy, check, and prepare job IDs. The job starts the launch from the successful Pi check under Atlas supervision. The controller waits for operator arm and mode actions.

Confirm planned landing, touchdown, and disarm. For a planned failsafe, record the expected response during the agreed window and record the supervised recovery through touchdown and disarm separately. Atlas abort criteria apply throughout.

Diagnose failures using status, logs, and Atlas evidence. Resolve recoverable issues within scope. Verify the previous aircraft state before retrying and obtain fresh applicable confirmations and dashboard approval. If recovery or a prerequisite needs the operator, specify the action and leave affected criteria pending.

## Verify the deployed ROS feature

The bench check establishes startup and topic availability. In flight, put each feature check in its Atlas step and record inputs or pilot actions, expected response, thresholds, and measured values. Use fresh ROS outputs for feature behavior and Vicon or PX4 telemetry to corroborate motion and modes. Include the inputs and outputs in the recording.

Use [portable maneuvers](../../docs/flight-workflow.md#replay-portable-maneuvers) when their checks cover the criteria. For additional checks, raise in the Python step callback on failure or missing evidence. Save measurements with `context.event()` or in the run artifacts.

## Atlas scenario files

Use `athena/aaa/<scenario_id>/manifest.json` and `scenario.py` in the feature repository. See the [examples](../../examples/aaa/README.md). The installed application flies the route. The module prompts, tracks steps, and checks live evidence. The Atlas runner owns arming, watchdog, and landing.

In `manifest.json`, set `recording_topics` to a list of `{"topic": ..., "message_type": ...}` entries such as `{"topic": "/fmu/out/vehicle_local_position", "message_type": "px4_msgs/msg/VehicleLocalPosition"}`. Atlas adds the installed version suffix to `/fmu/` topics. Set `scenarios` to a list of exactly one object with:

- `scenario_id` matching the folder and tool argument, `feature_package` naming the deployed package, and a positive integer `scenario_deadline_seconds`.
- Ordered `steps` with `step_id`, integer `time_budget_seconds`, and optional dashboard `label`.
- Optional dashboard `name`, `objective`, and `success_criteria` and `failure_criteria` lists of strings based on the shared plan.

Define `run(context, scenario)`. `scenario` is the manifest entry and `context` is an `atlas_bringup.scenario_context.ScenarioContext`.

- `run_step(step_id, callback)` returns the callback result. Complete every step in manifest order. An exception or timeout fails the step.
- `wait_for_condition(condition, timeout_seconds=..., description=...)` polls until true, timeout, or scenario deadline.
- `ask_operator(message, choices=("READY", "CANCEL"))` returns the dashboard answer. `CANCEL` raises.
- `flight_command(command, param1=..., ..., param7=...)` publishes a PX4 `VehicleCommand`. It allows only `NAV_TAKEOFF`, `NAV_LAND`, `NAV_RETURN_TO_LAUNCH`, and `DO_SET_MODE`. `request_land()` sends `NAV_LAND`.
- `event(kind, step_id=None, message="")` appends to `steps.jsonl`. Use `node` for subscriptions (it spins in the background) and `artifact_dir` for evidence files.

Preflight requires the Offboard control mode and trajectory setpoint topics to be quiet before arming. Atlas fails the attempt and requests landing if the scenario or a step times out, PX4 or Vicon telemetry is stale or invalid, PX4 reports failsafe, or either Offboard topic has multiple publishers.

## Report

Require the matching simulation pass, verified Pi commit, feature-specific Atlas result `passed` with `flight_started=true`, evidence for the agreed physical checks, and confirmed landing and disarm. Link each physical result and identify simulation-only criteria. If landing or disarm is uncertain, keep the live stack and Pi launch available to the operator and report it immediately.
