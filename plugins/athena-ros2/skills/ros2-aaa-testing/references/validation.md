# AAA validation reference

## Replay

Commit the [Atlas scenario](../SKILL.md#atlas-scenario-files) and feature together on the feature repository's main branch. The replay needs a clean checkout, not a published one. Replay local commits while iterating, then push the commit that passed unchanged before preflight, which requires it at the head of the published main branch. Use the same fixtures, limits, checkpoints, hand-offs, launch parameters, and acceptance criteria as physical AAA. Take the spawn position and heading from the selected fence's saved Home and express them in Gazebo ENU. The `original` profile uses `original_fence.plan` and faces Vicon +X. The `alternative` profile uses `vicon_room_fence.plan` and faces Vicon +Y.

Pass the agreed world and spawn pose to `run_simulation_test`. Set `background=true`, `drone_model="dev_drone"`, `px4_parameters={"COM_RC_IN_MODE": 1}`, the shared `application_launch`, and `aaa_scenario_id`. Pass the selected custom Dev SDF if configured. Set `source_repository_path` to the clean Git root in the container, either `/home/ws` or `/home/ws/src/<feature-repository>`. Follow the job to its terminal result with `simulation_status`. Use the scenario manifest path and selected fence profile in `test_argv`, as in this example for the original fence.

```json
["python3", "-m", "atlas_bringup.simulate_scenario", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
```

Athena starts simulated Vicon through the pinned bridge and uses the matching AAA estimator, battery, Return, and hover thrust settings. The replay verifies startup, publisher ownership, joystick selection, PX4 pre-arm health, an acknowledged application supervisor heartbeat, and fresh landed telemetry before Atlas arms in Position. Portable scenarios and Python scenarios with `"monitor_flight_health": true` load the saved polygon. [Replay runner](../../../ros_packages/atlas_bringup/atlas_bringup/simulate_scenario.py)

A qualifying replay passes Atlas startup and scenario assertions, verifies airborne telemetry, touchdown and disarm, and records `flight_completion.recovery_attempted=false` and the clean install under `artifacts.workspace_install`. Keep `result.json`, `scenario_pass.json`, logs, and the bag. For an agreed PX4 response, use `test_kind="failsafe"` and record the response window and supervised recovery separately. Keep extra worlds, obstacles, or faults in separate runs. Rerun when the feature revision, scenario, launch, world or fixtures, fence, hashed Atlas flight code, bridge pin, or matched PX4 settings change.

## Preflight

Pass `repository_path`, `package_name`, `source_sha`, `platform_sha`, `simulation_result_path`, and the `world_sha256` from `sha256sum` of the agreed Gazebo world SDF to `preflight_onboard`. Supply the planned `scenario_id`, `pi_launch_file`, and `pi_launch_arguments`, or use their replay values. List agreed argument names whose Pi values differ in `environment_launch_arguments`. Without `pi_launch_arguments`, the Pi gets the replay's values. Preflight refuses `use_sim_time:=true` for the Pi, so pass `use_sim_time:=false` and list `use_sim_time` as environment-specific when the replay set it. Save the returned `preflight_id` and use the same inputs for deployment. The Pi needs SSH access to the published repositories.

If preflight reports `hotspot_switch_required`, verify the laptop has the `DronePiNet` profile on a separate adapter and the Pi has the `aaa-deploy-network` helper from `deploy.py platform`. Use a band and channel the Pi can see. Athena uses timed NetworkManager checkpoints and verifies connectivity and live disarm before confirming the switch. An unconfirmed switch rolls back. If installation fails, the active route stays available for recovery.

## Retry evidence

Preflight selects the latest completed armed attempt for the same workspace repository, package, and scenario. When that attempt failed, supply `retry_evidence_path` to both `preflight_onboard` and `deploy_onboard`. Use a JSON file inside the workspace. The deployment worker rechecks the report and flight history before reaching the Pi. Finalization keeps the unresolved flight and its bag available. Pre-arm failures and operator cancellations do not trigger this requirement.

For an estimator or perception failure, use the feature's replay harness or run the feature on an isolated ROS graph. Keep original timestamps and gaps, include initialization through the failed step, and use the physical calibration and launch profile. Reproduce the failure on the original revision and apply the same criterion to the candidate. For a localization freshness check, measure the longest output gap, tracking coverage, and error against time-aligned reference data where available. The plugin validates the report and flight identity. The feature harness evaluates the criterion.

Every report includes `flight_job_id`, `baseline_sha` (the failed flight's feature SHA), `candidate_sha`, `candidate_platform_sha`, `criterion`, and `verdict`.

- For `verdict: "passed"`, include `bag` (the failed flight's bag directory), `replay_command`, `window_s` (start and end seconds relative to the bag start), `baseline_verdict: "failed"`, `baseline_result`, and `candidate_result`. Store the command and measured results as strings. A `failed` or `inconclusive` verdict for the candidate blocks deployment.
- For `verdict: "not_applicable"`, include `reason`, `explanation`, and `follow_up_check`. Use `closed_loop` when the criterion depends on the aircraft's response to new commands, or `physical_setup` when the fix changes equipment or setup that the recording cannot exercise. Use `missing_inputs` with `missing_topics` when required topics lack recorded samples. Use `no_usable_bag` if the failed flight has no usable recording. Describe the concrete check in the matching Gazebo run or supervised hardware validation. A matching Gazebo pass is still required.

## Bench supervision

Prefer `expected_publishers` with topic-to-node mappings. Use `expected_topics` when node names are unavailable. The `observe_seconds` window starts after the arming watch sees disarmed PX4 status and the expected publishers appear. The supervisor stops the application and fails the check if PX4 arms or its status is absent for more than 5 s. Verify the launch stopped and PX4 is disarmed.

A publisher can exist without sending anything, for example when its timers wait for a `/clock` that never comes. For each periodic output, pass `minimum_rates_hz` with a rate below the nominal one, such as 80% of it, and use `observe_seconds` of at least 2. The check then fails for a slower topic. Leave event-driven topics without a minimum. The outcome's `message_traffic` reports each expected topic's message count, rate, and largest gap, including the age of its last message at the end of the window. `pi_cpu` reports system load across all cores and the launch's load as a percentage of one core. Gazebo runs on the laptop, so compare these with the replay before flight and report high load or slow topics as risks.

## Layout confirmation

Atlas names the Gazebo replay and shows the layout in a table with one row per object and columns for position, size, and yaw. The rows come from `world_layout.objects` in the replay's `result.json`. F and R are forward and right offsets from takeoff. Z is height in the Gazebo world frame. Sizes are bounding dimensions along the object's model axes, derived from collision geometry or visual geometry where a link has no collision. If dimensions are unavailable, Atlas displays the model origin. Check those dimensions and any omitted entries against the agreed layout.

While the layout prompt is open, the Atlas room map shows the saved AAA takeoff point and heading, plus the replay obstacle bounds in 2D and 3D. The 3D view zooms to frame the layout and restores the operator's prior camera when the prompt closes. Atlas plots objects with unavailable dimensions as points. Use the map to compare positions with the physical setup before confirming.

In 3D, the dashed planned path connects declared takeoff, waypoint, and landing targets from the staged scenario. Atlas leaves gaps for application-controlled flight and moves that depend on measured position. Use the agreed scenario to check the route where the preview is partial or unavailable.

For figure-eight and helix, **Expected path** shows the matching Gazebo replay's Offboard setpoints, positioned relative to the saved AAA takeoff pose and heading. The preview draws Offboard phases separately. Actual placement depends on the pose when the pilot enters Offboard.

## Flight safeguards

The replay and physical flight use the AAA flight policy, feature guard, and application supervisor. The supervisor watches for arming while Atlas is detached and stops the application after 1 s of heartbeat silence while attached. The physical runner also monitors Vicon, PX4 fusion and telemetry, joystick selection, publishers, speed, and deadlines. The physical launcher configures SH arming authorization, the saved room geofence, and RC and Offboard-loss settings. [Flight session](../../../ros_packages/atlas_bringup/atlas_bringup/flight.py) · [Physical watchdog](../../../ros_packages/atlas_bringup/atlas_bringup/scenario_runner.py)

## Job tracking

Call `aaa_status(job_id=..., project_dir=..., wait_seconds=20)` and pass the returned `revision` as `after_revision` on the next wait. Keep the same job ID after a polling timeout. Relay `operator_action` prompts and identify the stage waiting. A `worker_interrupted` result leaves aircraft state unconfirmed. For work spanning turns, save the workspace, scenario, feature revision, replay result path, job ID, and next prerequisite. Job records are in `agent/athena/aaa/jobs/<date>_<time>_<kind>_<scenario>_<id prefix>/status.json`. Use `agent/athena/INDEX.md` to find related jobs and runs.

## Completion evidence

Require the qualifying replay, verified Pi revision, measured feature evidence from the physical run, and an Atlas result of `passed` with airborne telemetry, confirmed touchdown and disarm, and a finalized bag with core PX4 samples. For a planned failsafe, record the PX4 response and supervised recovery separately.

Report the feature and platform SHAs, simulation result path, Pi deployment log, AAA run directory and bag, and the criteria covered only in simulation. Once the checklist is closed, [finalize the runs](../../athena-planning/references/workflow.md#finalize-runs).
