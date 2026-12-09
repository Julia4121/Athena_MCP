---
name: ros2-aaa-testing
description: Ground-check the simulation-verified ROS 2 application on the Athena Pi and verify the agreed scenario at AAA under Atlas supervision.
---

# Supervised AAA verification

Pass the absolute host folder Codex launched in as `project_dir` to every Athena tool. The container mounts the selected workspace at `/home/ws`. `ATHENA_WORKSPACE` can override the launch folder. Follow the [flight runbook](../../docs/flight-workflow.md) for tool inputs, commit and manifest pins, and resuming jobs.

## Order of work

Record each job ID and follow it to its terminal state before starting a dependent job. Call `aaa_status(wait_seconds=20)` with the job ID and workspace. Pass the returned `revision` as `after_revision` on subsequent waits. Relay any `operator_action`. Resume by the same ID after approval or interruption.

1. Commit the Atlas files below with the feature code before the [matching Gazebo run](../ros2-gazebo-testing/SKILL.md). Verify that `inputs.drone_model` is `dev_drone` in `result.json` and that the pass covers the exact clean deploy commit and installed launch. Compare layout, limits, start pose, route, mode handoffs, parameters, and shared criteria with the [agreed AAA variant](../athena-planning/SKILL.md#aeroaquaarena-aaa) and active setup. Obtain a new matching pass if either the commit or scenario changes.
2. Run `preflight_onboard` with the repository path, package, source and platform SHAs, simulation result path, and planned `scenario_id` and Pi launch. Use `environment_launch_arguments` for the names of any agreed arguments that differ between Gazebo and the Pi. Resolve blockers before calling `confirm_ground_setup(operation="deployment")`. After explicit confirmation, call `deploy_onboard` with the same inputs, the returned `preflight_id`, and `ground_setup_confirmed=true`. See the [runbook](../../docs/flight-workflow.md#pi-deployment-and-aaa-test).
3. Call `confirm_ground_setup(operation="bench check")` for fresh operator confirmation, then call `check_onboard` with `ground_setup_confirmed=true`. It uses the verified Pi launch. Supply `expected_publishers` mapping grounded feature topics to fully qualified node names, or `expected_topics` to require new publishers when node names are unavailable. Use `observe_seconds` when the plan requires a sustained check. Keep clear and maintain the approved ground setup until launch shutdown and PX4 disarm are confirmed. If either is uncertain, the operator verifies both before anyone approaches.
4. Call `prepare_aaa` with the deploy job ID, scenario ID, and planned `fence_profile` (`original` or `alternative`). Use its reported takeoff pose. The operator handles placement and the Vicon, QGroundControl, and RC setup.
5. Call `run_aaa_test` with the deploy, check, and prepare job IDs. The job starts the launch from the successful Pi check under Atlas supervision. The operator confirms the scenario in the dashboard and pulls SH when Atlas requests arming. Atlas starts the scripted flight after PX4 confirms arming.

Confirm planned landing, touchdown, and disarm. For a planned failsafe, record the expected response during the agreed window and record the supervised recovery through touchdown and disarm separately. Atlas abort criteria apply throughout.

When the operator requests an exact repeat of a passing AAA flight, recover its deploy and bench-check IDs and use the same scenario and fence profile in `prepare_aaa`. Call `run_aaa_test` with the new preparation ID and the saved deploy and bench-check IDs. Obtain fresh Atlas approval and SH for the repeat.

Diagnose failures using status, logs, and Atlas evidence. Resolve recoverable issues within scope. Verify the previous aircraft state before retrying and obtain fresh applicable confirmations and dashboard approval. If recovery or a prerequisite needs the operator, specify the action and leave affected criteria pending.

## Ground setup confirmation

When deployment, a bench check, or a retry needs fresh operator confirmation, call Athena's `confirm_ground_setup` tool for the pending operation. The tool presents an interactive confirmation card and waits for the answer. It leaves the aircraft and jobs untouched. Continue to `deploy_onboard` or `check_onboard` only after the operator confirms the required conditions.

The card asks the operator to confirm that PX4 is disarmed and the aircraft is grounded with either all propellers removed or everyone behind the AAA-approved barrier at the required clearance with access to the aircraft side controlled. Either setup qualifies for `ground_setup_confirmed=true` without identifying which is in place.

A declined, cancelled, or unchecked card leaves the operation pending. If the client cannot show the Athena card, use a supported structured question tool or one concise chat question to collect explicit confirmation. Continue the pending operation and poll the job after a positive answer.

## Verify the deployed ROS feature

The bench check establishes startup and publisher availability. In flight, put each feature check in its Atlas step and add the measured values and evidence links to the agreed acceptance checklist. Use fresh ROS outputs for feature behavior and Vicon or PX4 telemetry to corroborate motion and modes. Include the inputs and outputs in the recording.

Atlas acts as the pilot from takeoff through landing. Script and verify every pilot action the feature depends on, including positioning, settling into a hover, and changing PX4 modes. A nominal flight must run to completion after dashboard confirmation and SH without further operator prompts or flight inputs.

For an application that starts a figure eight when the pilot selects Offboard, have Atlas take off, fly to the agreed position in Position mode, and settle into a hover. Wait for the application's Offboard stream to be ready, then have Atlas request Offboard and verify the mode in PX4 telemetry. Let the deployed application supply the Offboard trajectory. Verify the agreed figure-eight completions and crossing hold, then have Atlas return to Position, confirm the handback, and land. Exercise this same scripted sequence and its feature checks in the matching Dev drone run.

Use [portable maneuvers](../../docs/flight-workflow.md#replay-portable-maneuvers) when their checks cover the criteria. For additional checks, raise in the Python step callback on failure or missing evidence. Save measurements with `context.event()` or in the run artifacts.

## Atlas scenario files

Use `athena/aaa/<scenario_id>/manifest.json` and `scenario.py` in the feature repository. See the [examples](../../examples/aaa/README.md). The scenario commands the pilot actions, tracks its steps, and checks live evidence. The installed application supplies the behavior under test during its assigned phase. The Atlas runner owns arming, the watchdog, and landing supervision.

In `manifest.json`, set `recording_topics` to a list of `{"topic": ..., "message_type": ...}` entries such as `{"topic": "/fmu/out/vehicle_local_position", "message_type": "px4_msgs/msg/VehicleLocalPosition"}`. Atlas adds the installed version suffix to `/fmu/` topics. Set `scenarios` to a list of exactly one object with:

- `scenario_id` matching the folder and tool argument, `feature_package` naming the deployed package, and a positive integer `scenario_deadline_seconds`.
- Ordered `steps` with `step_id`, integer `time_budget_seconds`, and optional dashboard `label`.
- Optional dashboard `name`, `objective`, and `success_criteria` and `failure_criteria` lists of strings based on the shared plan. Name the behavior being tested, for example “Offboard figure eight.” Atlas already identifies the supervised session.

Define `run(context, scenario)`. `scenario` is the manifest entry and `context` is an `atlas_bringup.scenario_context.ScenarioContext`.

- `run_step(step_id, callback)` returns the callback result. Complete every step in manifest order. An exception or timeout fails the step.
- `wait_for_condition(condition, timeout_seconds=..., description=...)` polls until true, timeout, or scenario deadline.
- `ask_operator(message, choices=("READY", "CANCEL"))` returns the dashboard answer. `CANCEL` raises. Reserve prompts for non-routine operator intervention. Encode all nominal flight progression in the scenario.
- `flight_command(command, param1=..., ..., param7=...)` publishes a PX4 `VehicleCommand`. It allows only `NAV_TAKEOFF`, `NAV_LAND`, `NAV_RETURN_TO_LAUNCH`, and `DO_SET_MODE`. `request_land()` sends `NAV_LAND`.
- `event(kind, step_id=None, message="")` appends to `steps.jsonl`. Use `node` for subscriptions (it spins in the background) and `artifact_dir` for evidence files.

Preflight requires the Offboard control mode and trajectory setpoint topics to be quiet before arming. Atlas fails the attempt and requests landing if the scenario or a step times out, PX4 or Vicon telemetry is stale or invalid, PX4 reports failsafe, or either Offboard topic has multiple publishers.

## Report

Require the matching simulation pass, verified Pi commit, feature-specific Atlas result `passed` with `flight_started=true`, evidence for the agreed physical checks, and confirmed landing and disarm. Link each physical result and identify simulation-only criteria. If landing or disarm is uncertain, keep the live stack and Pi launch available to the operator and report it immediately.
