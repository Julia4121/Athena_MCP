---
name: ros2-aaa-testing
description: Ground-check the simulation-verified ROS 2 application on the Athena Pi and verify the agreed scenario at AAA under Atlas supervision.
---

# Supervised AAA verification

Pass the host folder Codex launched in as `project_dir` to every Athena tool; it is mounted at `/home/ws`. The platform checkout is at `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`).

## Order of work

Record each job ID and follow it to its terminal state before starting a dependent job. Call `aaa_status(wait_seconds=20)` with the job ID and workspace. Pass the returned `revision` as `after_revision` on subsequent waits. Relay any `operator_action`. Resume by the same ID after approval or interruption.

1. Commit and publish the [Atlas files](#atlas-scenario-files) with the feature code on the feature repository's main branch before the [scenario replay in Gazebo](#simulate-the-scenario). Deployment preflight checks that the pass used the Dev drone, the clean deployed commit, the scenario, and the installed launch. Compare layout, limits, start pose, route, mode handoffs, parameters, and shared criteria with the [agreed AAA variant](../athena-planning/SKILL.md#aeroaquaarena-aaa) and active setup. Obtain a new matching pass if either the commit or scenario changes.
2. Pin the feature repository's published SHA in the platform's `development.repos` and `onboard.repos`. Run `scripts/validate_repository_set.py` in the platform checkout, then commit and publish the platform main branch. The Pi builds its ARM64 workspace from `onboard.repos`.
3. Run `preflight_onboard` with the repository path, package, source and platform SHAs, simulation result path, and planned `scenario_id` and Pi launch. Use `environment_launch_arguments` for the names of any agreed arguments that differ between Gazebo and the Pi. Resolve blockers before calling `confirm_ground_setup(operation="deployment")`. After explicit confirmation, call `deploy_onboard` with the same inputs, the returned `preflight_id`, and `ground_setup_confirmed=true`. If preflight reports `hotspot_switch_required`, deployment switches the Pi to the laptop hotspot and back with automatic rollback. This needs the shared `DronePiNet` profile on a separate laptop Wi-Fi adapter on a band and channel the Pi can see (the AAA Realtek USB adapter uses 5 GHz channel 36), and the Pi's `aaa-deploy-network` helper from the platform's `deploy.py platform` setup. Report a missing prerequisite to the operator.
4. Call `confirm_ground_setup(operation="bench check")` for fresh operator confirmation, then call `check_onboard` with `ground_setup_confirmed=true`. It uses the verified Pi launch. Supply `expected_publishers` mapping grounded feature topics to fully qualified node names, or `expected_topics` to require new publishers when node names are unavailable. Use `observe_seconds` when the plan requires a sustained check. Keep clear and maintain the approved ground setup until launch shutdown and PX4 disarm are confirmed. If either is uncertain, the operator verifies both before anyone approaches.
5. Call `prepare_aaa` with the deploy job ID, scenario ID, and planned `fence_profile`. Atlas checks takeoff at the selected fence's saved Home: `original` (default) faces Vicon +X and `alternative` faces Vicon +Y along the longer side of its polygon. Plan the physical route and its Gazebo run with the selected polygon, Home-relative ceiling, takeoff pose, and heading. Preparation reports the takeoff pose, saves the polygon with the scenario, and verifies live Vicon, PX4, RC, and QGroundControl. Atlas keeps every flight target and feature region corner 0.3 m inside the saved polygon, measured from the actual launch point, so tracking error does not trigger PX4's geofence; preparation checks portable waypoints and regions first, and the flight session rejects any other target before moving. From Home, the `original` fence leaves 4 m on every side and the `alternative` fence only 1.5 m toward Vicon +X. The operator handles placement and the Vicon, QGroundControl, and RC setup at `http://127.0.0.1:8081/`.
6. Call `run_aaa_test` with the prepare and check job IDs. The job starts the launch from the successful Pi check under Atlas supervision. The operator confirms the scenario in the dashboard and pulls SH when Atlas requests arming. Atlas starts the scripted flight after PX4 confirms arming.

Confirm planned landing, touchdown, and disarm. For a planned failsafe, record the expected response during the agreed window and record the supervised recovery through touchdown and disarm separately. Atlas abort criteria apply throughout.

When the operator requests an exact repeat of a passing AAA flight, recover its deploy and bench-check IDs and use the same scenario and fence profile in `prepare_aaa`. Call `run_aaa_test` with the new preparation ID and the saved bench-check ID. Obtain fresh Atlas approval and SH for the repeat.

Diagnose failures using status, logs, and Atlas evidence. Resolve recoverable issues within scope. Verify the previous aircraft state before retrying and obtain fresh applicable confirmations and dashboard approval. If recovery or a prerequisite needs the operator, specify the action and leave affected criteria pending. Atlas behavior that explains common failures:

- PX4 enforces the battery rules the AAA launcher sets: it refuses to arm below 35% (`COM_ARM_BAT_MIN`, re-arms included) and lands at 15%. When PX4 refuses to arm below 35% while landed and disarmed, the flight job pauses for a battery change, then repeats preparation with the same fence and asks for fresh approval. Atlas shows the battery percentage but has no threshold of its own.
- Failed PX4 pre-arm checks keep confirmation blocked. The cause is in PX4 Messages in QGroundControl. An arming timeout records any PX4 command acknowledgement and the last pre-arm flag.
- Outside native Takeoff and Auto Land, the watchdog requests Land above 2 m/s horizontal or 1 m/s vertical speed, and for invalid or stale PX4 velocity or stale Vicon tracking.
- The Vicon object name is `AAA_VICON_OBJECT_NAME` in the platform's `scripts/config.py` (default `tas`). Prepare AAA again after it changes.

## Track and resume

Execution is complete when every in-scope stage passes with its agreed evidence. Keep criterion results in the agreed acceptance checklist. For work that spans turns, record the scenario, workspace, feature revision, simulation result path, active AAA job ID, and next pending prerequisite in the task notes. Job status files are under `agent/athena/aaa/jobs/<job-id>/status.json` in the workspace.

## Ground setup confirmation

When deployment, a bench check, or a retry needs fresh operator confirmation, call Athena's `confirm_ground_setup` tool for the pending operation. The tool presents the operator card, waits for the answer, and leaves the aircraft and jobs untouched. Pass `ground_setup_confirmed=true` only after a positive answer. A declined, cancelled, or unchecked card leaves the operation pending.

If the client cannot show the card, use a structured question tool or one concise chat question to ask the operator to confirm that PX4 is disarmed and the aircraft is grounded with either all propellers removed or everyone behind the AAA-approved barrier at the required clearance with access to the aircraft side controlled.

## Verify the deployed ROS feature

The bench check establishes startup and publisher availability. In flight, put each feature check in its Atlas step and add the measured values and evidence links to the agreed acceptance checklist. Use fresh ROS outputs for feature behavior and Vicon or PX4 telemetry to corroborate motion and modes. Include the inputs and outputs in the recording.

Atlas acts as the pilot from takeoff through landing. Script and verify every pilot action the feature depends on, including positioning, settling into a hover, and changing PX4 modes. A nominal flight must run to completion after dashboard confirmation and SH without further operator prompts or flight inputs.

For an application that starts a figure eight when the pilot selects Offboard, have Atlas take off, fly to the agreed position in Position mode, and settle into a hover. Wait for the application's Offboard stream to be ready, then have Atlas request Offboard and verify the mode in PX4 telemetry. Let the deployed application supply the Offboard trajectory. Verify the agreed figure-eight completions and crossing hold, then have Atlas return to Position, confirm the handback, and land. Exercise this same scripted sequence and its feature checks in the matching Dev drone run.

Use [portable maneuvers](#portable-maneuvers) when their checks cover the criteria. For additional checks, raise in the Python step callback on failure or missing evidence. Save measurements with `context.event()` or in the run artifacts.

## Atlas scenario files

Use `athena/aaa/<scenario_id>/manifest.json` and `scenario.py` in the feature repository. See the [examples](../../examples/aaa/README.md). The scenario commands the pilot actions, tracks its steps, and checks live evidence. The installed application supplies the behavior under test during its assigned phase. The Atlas runner owns arming, the watchdog, and landing supervision.

In `manifest.json`, set `recording_topics` to a list of `{"topic": ..., "message_type": ...}` entries such as `{"topic": "/fmu/out/vehicle_local_position", "message_type": "px4_msgs/msg/VehicleLocalPosition"}`. Atlas adds the installed version suffix to `/fmu/` topics. Set `scenarios` to a list of exactly one object with:

- `scenario_id` matching the folder and tool argument, `feature_package` naming the deployed package, and a positive integer `scenario_deadline_seconds`.
- Ordered `steps` with `step_id`, integer `time_budget_seconds`, and optional dashboard `label`.
- Optional dashboard `name`, `objective`, and `success_criteria` and `failure_criteria` lists of strings based on the shared plan. Name the behavior being tested, for example “Offboard figure eight.” Atlas already identifies the supervised session.

Define `run(context, scenario)`. `scenario` is the manifest entry and `context` is an `atlas_bringup.scenario_context.ScenarioContext`.

- `run_step(step_id, callback)` returns the callback result. Complete every step in manifest order. An exception or timeout fails the step.
- `wait_for_condition(condition, timeout_seconds=..., description=...)` polls until true, timeout, or scenario deadline.
- `ask_operator(message, choices=("READY", "CANCEL"))` returns the dashboard answer (the first choice in simulation). `CANCEL` raises. Reserve prompts for non-routine operator intervention. Encode all nominal flight progression in the scenario.
- `flight_command(command, param1=..., ..., param7=...)` publishes a PX4 `VehicleCommand`. It allows only `NAV_TAKEOFF`, `NAV_LAND`, `NAV_RETURN_TO_LAUNCH`, and `DO_SET_MODE`. `request_land()` sends `NAV_LAND`.
- `event(kind, step_id=None, message="")` appends to `steps.jsonl`. Use `node` for subscriptions (it spins in the background) and `artifact_dir` for evidence files.
- `flight` is Atlas's PX4 flight session. Set `"monitor_flight_health": true` on the scenario so Atlas starts it from the verified ground origin after arming. Use `takeoff(up_m, method="native" | "stick")`, `set_mode("position" | "altitude" | "offboard")`, `goto(Pose(north_m, east_m, up_m, yaw_rad))`, `follow_path([...])`, `hold(seconds, tolerance_m=...)`, `turn_to(yaw_rad)`, and `feature_phase(...)`. `Pose` comes from `atlas_bringup.flight` and is relative to launch, and `launch_heading_rad` is the PX4 takeoff heading. Each call checks fresh PX4 state, failsafe, and mode, and enforces 1 m/s, 1.8 m up, and 0.3 m inside the saved fence. Leave landing to the runner, or call `land()`.

Preflight requires the Offboard control mode and trajectory setpoint topics to be quiet before arming. Atlas fails the attempt and requests landing if the scenario or a step times out, PX4 or Vicon telemetry is stale or invalid, PX4 reports failsafe, or either Offboard topic has multiple publishers.

## Simulate the scenario

AAA preparation requires a Gazebo pass that replays the committed scenario, Python or portable. Commit and publish the scenario files, then call `run_simulation_test` with:

- `drone_model="dev_drone"`, `px4_parameters={"COM_RC_IN_MODE": 1}`, and the selected fence's takeoff pose as the Gazebo spawn pose (ENU)
- the shared `application_launch`, `aaa_scenario_id`, and the feature checkout as `source_repository_path`
- this `test_argv`, with the planned fence profile:

```json
["python3", "-m", "atlas_bringup.simulate_scenario", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
```

The replay flies inside the same saved fence, so spawn at its takeoff pose. It arms in Position as the AAA pilot does, runs the maneuvers or `run(context, scenario)`, and lands afterwards. Athena publishes the Gazebo drone pose as the Vicon pose on `/vicon/tas/tas` (frame `map`, Gazebo world ENU), so scenarios that read Vicon run unchanged. PX4 navigates on it as at AAA: Athena builds the ground station's pinned `px4_ros_bridge` in the workspace and runs its `vicon-px4-bridge` to feed the pose to PX4 as external vision, and applies the AAA launcher's estimator settings (vision position, height, and yaw, no GNSS or barometer, global origin at the Vicon origin), read from the platform checkout. `ask_operator` returns its first choice in simulation. Put feature checks in scenario steps so the same code decides pass or fail in Gazebo and at AAA. Changing the scenario, its `scenario.py`, the source commit, the Athena plugin's Atlas flight code, the platform's AAA estimator settings, or its `px4_ros_bridge` pin needs a new replay.

## Portable maneuvers

A portable scenario puts a `maneuver` object in every manifest step and needs no `scenario.py`. The scenario starts on the ground and ends landed and disarmed. Takeoffs and landings in between may be Atlas's (`takeoff`, `land`) or the feature's (a `feature_phase` with `"ends_landed": true`). `takeoff` accepts `"method": "native"` (the default) or `"stick"`, which ramps the throttle until liftoff and climbs in Position. For example, `{"kind":"takeoff","altitude_up_m":0.7,"mode":"position"}` is a native PX4 takeoff followed by Position mode.

For `feature_phase`, set `feature_node` to the approved node's fully qualified ROS name. Keep the application ordinary PX4 code that publishes to `/fmu/in/*`. Athena launches it through its own wrapper, in the Gazebo replay and from the test run's folder on the Pi, and the wrapper remaps every `/fmu/in/*` topic to the matching `/atlas/feature/*` topic. Atlas verifies that only it and the Vicon bridge publish to PX4. The application's own launch files must not add these remaps, and only files under `test/` may use `sim_bringup` or `atlas_bringup`. Deployment preflight refuses a package that breaks either rule, so the deployed feature runs without Athena once testing is over. The maneuver supplies an optional `region` (a launch-relative `polygon` of `[north_m, east_m]` corners or a `radius_m`, plus optional `min_up_m` and `max_up_m`; without one, the whole room), `return_mode`, optional `duration_seconds` and `start_timeout_seconds`, and `ends_landed`. The step budget must leave 15 s beyond the duration. During the phase Atlas forwards the feature's setpoints and commands, including mode changes, takeoff, landing, reposition and orbit, unless they would leave the region or the ceiling, exceed 1 m/s horizontal or 0.5 m/s vertical setpoint speed, or descend faster than 0.3 m/s in the last 0.5 m. Return is forwarded only when PX4's return altitudes stay under the ceiling. Every re-arm needs the operator's confirmation. Low-level control, flight termination, forced arming, missions and configuration changes are refused. A refusal, a stream lost for 0.5 s, or a measured position or speed outside the limits ends the phase: Atlas takes over and the step fails. The phase ends when the feature lands and disarms, or after `duration_seconds`. A feature that should hand back control mid-flight may also publish `done` or `land_request` as a `std_msgs/String` on `/atlas/feature/request`. That topic is optional and exists only for tests: without Atlas nobody listens, so the feature works the same, and it is the only `/atlas/feature/*` name deployment allows outside `test/`.

## Report

Name the feature and platform SHAs, the simulation result path, the Pi deployment log, the AAA run directory and bag, and the observed landing and disarm state. Require the matching simulation pass, verified Pi commit, feature-specific Atlas result `passed` with `flight_started=true`, evidence for the agreed physical checks, and confirmed landing and disarm. Link each physical result and identify simulation-only criteria. If landing or disarm is uncertain, keep the live stack and Pi launch available to the operator and report it immediately.
