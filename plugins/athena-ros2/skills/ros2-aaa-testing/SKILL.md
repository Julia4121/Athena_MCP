---
name: ros2-aaa-testing
description: Verify a committed Atlas scenario in a matching Gazebo replay, then deploy, bench-check, and verify the ROS 2 feature in supervised AeroAquaArena flight.
---

# Supervised AAA verification

Carry forward the evaluation ID from the rehearsal. Mark `phase_started` for `aaa` before deployment preflight. Bracket Codex confirmation cards and explicit operator requests, including ground setup and placement, with paired `wait_started` and `wait_finished` markers. The flight jobs record dashboard approval, arming acknowledgment, and battery-change waits. Close the AAA phase and evaluation with the observed outcome, including cancellation or a blocked transition.

Use this workflow when the agreed plan includes physical AAA. Pass the host folder Codex launched in as `project_dir`. Its workspace mounts at `/home/ws`. The platform checkout is `ATHENA_PLATFORM_ROOT` (default `~/drone_platform`).

## Safeguards by stage

- **Replay.** Atlas applies the AAA flight policy and feature guard. Portable scenarios and Python scenarios with `"monitor_flight_health": true` load the saved polygon. Atlas verifies joystick selection, PX4 pre-arm health, the publisher graph (including that no node calls PX4's `/fmu/vehicle_command` service), the feature supervisor's heartbeat acknowledgment, and fresh landed telemetry before arming SITL in Position. SITL uses the AAA estimator, battery, and Return settings.
- **Bench check.** The application supervisor uses `--kill-on-arm`. It stops the application and fails the check if PX4 reports armed or PX4 status is absent for more than 5 s. Confirm shutdown and disarm before anyone approaches.
- **Physical flight.** The shared Atlas policy and guard carry over. The separate Atlas runner checks live readiness and monitors Vicon, PX4 fusion and telemetry, joystick selection, publishers, speed, and deadlines during flight. Its speed guard requests Land at 2 m/s horizontal or 1 m/s vertical outside native Takeoff and Auto Land. The physical launcher configures SH arming authorization, the room geofence, and the aircraft's RC and Offboard-loss settings. Atlas requests fresh operator confirmation for a physical re-arm after touchdown.
- **Application supervision in both AAA flight stages.** The application publishes directly to PX4. With `--kill-on-arm-without-atlas`, the supervisor watches for arming before the flight session attaches and after it releases the application. While attached, Atlas observes the application's commands, and 1 s of heartbeat silence stops the application. Physical readiness checks that the supervisor and scenario child have discovered each other. [Safeguard details](../../docs/flight-workflow.md#atlas-safety-checks)

## Order of work

1. **Replay.** Commit and publish the [Atlas scenario files](#atlas-scenario-files) with the feature on its main branch. Obtain a [matching Dev-drone pass](#simulate-the-scenario) for the agreed layout, limits, route, hand-offs, and checks.
2. **Preflight.** Pin the published feature SHA in the platform's `development.repos` and `onboard.repos`, run `scripts/validate_repository_set.py`, and commit and publish platform main. Call `preflight_onboard` with the repository path, package, source and platform SHAs, replay result path, and planned scenario and Pi launch inputs. Set `world_sha256` to the output checksum from `sha256sum` on the agreed Gazebo world SDF. List names of agreed environment-specific argument differences in `environment_launch_arguments`. Keep `preflight_id` and resolve blockers. If it reports `hotspot_switch_required`, check the [Wi-Fi prerequisites and rollback behavior](../../docs/flight-workflow.md#pi-deployment-and-aaa-test).
3. **Deploy.** Obtain fresh [ground confirmation](#ground-setup-confirmation) for `operation="deployment"`. Call `deploy_onboard` with the same preflight inputs, `preflight_id`, and `ground_setup_confirmed=true`. Wait for a verified Pi deployment.
4. **Bench-check.** Obtain fresh ground confirmation for `operation="bench check"`. Call `check_onboard` with `deploy_job_id` and `ground_setup_confirmed=true`. Use `expected_publishers` for topic-to-node mappings, or `expected_topics` when node names are unavailable. The `observe_seconds` window starts when the arming watch has seen disarmed PX4 status and the expected publishers are present. Verify launch shutdown and PX4 disarm after the check.
5. **Prepare.** Call `prepare_aaa` with `deploy_job_id`, `scenario_id`, and the replay's `fence_profile`. Follow live checks and placement prompts in the [Atlas dashboard](http://127.0.0.1:8081/). If the Vicon Tracker name changes, update `AAA_VICON_OBJECT_NAME` in the platform's `scripts/config.py` and prepare again.
6. **Fly.** Call `run_aaa_test` with the current `prepare_job_id` and the successful `check_job_id` from the same deployment. The operator approves the scenario in Atlas and pulls SH when prompted. If landing or disarm is uncertain, notify the operator immediately. Athena keeps the live stack and Pi launch available until safe shutdown can be verified.

For an exact repeat, recover the deployment and bench-check IDs, scenario ID, and fence profile. Prepare again, then use the new preparation ID and the saved check ID. Step 6 requires fresh approval and SH. If a fault pauses the job, verify the aircraft state and obtain the applicable fresh confirmation before retrying. After a PX4 low-battery arm refusal, follow the operator battery-change prompt and the job's repeat preparation. [Physical workflow](../../docs/flight-workflow.md#pi-deployment-and-aaa-test)

## Track and resume

Follow dependent jobs in order. Use `aaa_status(job_id=..., project_dir=..., wait_seconds=20)` and pass the returned `revision` as `after_revision` on the next wait. Relay `operator_action` prompts and resume with the same job ID after a pause or interruption. For work spanning turns, save the scenario, workspace, feature revision, replay result path, job ID, and next prerequisite. Job records live under `agent/athena/aaa/jobs/<date>_<time>_<kind>_<scenario>_<id prefix>/status.json`, and `agent/athena/INDEX.md` lists every run and job with its result and the runs it builds on.

## Ground setup confirmation

Call `confirm_ground_setup` for the pending operation. Set `ground_setup_confirmed=true` only after a positive answer. A declined, cancelled, or unchecked card leaves the operation pending.

If the client cannot show the card, ask the operator to confirm that PX4 is disarmed and the aircraft is grounded, with all propellers removed or everyone behind the AAA-approved barrier at the required clearance with aircraft-side access controlled. Maintain this setup through bench shutdown and verified disarm. If either is uncertain, the operator verifies both before anyone approaches.

## Atlas scenario files

Commit `athena/aaa/<scenario_id>/manifest.json` in the feature repository. Its `scenarios` list contains one entry with matching `scenario_id`, `feature_package`, a positive integer `scenario_deadline_seconds`, and ordered `steps` with unique `step_id` and positive integer `time_budget_seconds`. Optional dashboard fields include `name`, `objective`, step `label`, `success_criteria`, and `failure_criteria`.

Use `recording_topics` entries with `topic` and ROS `message_type`, such as `px4_msgs/msg/VehicleLocalPosition`. Atlas resolves the installed PX4 topic version. Record feature inputs and outputs alongside Vicon or PX4 telemetry for motion and modes.

### Portable maneuvers

Put a `maneuver` in every step. Start on the ground and finish landed and disarmed. For an application-owned leg, use `feature_phase` and the fully qualified `feature_node`. Set `allowed_modes` for modes the application selects, including implicit changes such as `NAV_LAND` selecting `land`. Define a region when the phase needs tighter bounds, choose how control returns to Atlas, and leave at least 15 s in the step budget beyond the feature duration. Set `ends_landed: true` when the phase ends on the ground. Prime with the Offboard heartbeat and confine setpoints to the phase. [Maneuver examples](../../examples/aaa/README.md) · [Hand-off rules](../../docs/flight-workflow.md#hand-flight-control-to-the-application)

### Python scenarios

Place `scenario.py` beside the manifest and define `run(context, scenario)`. Use `context.run_step(step_id, callback)` in manifest order and raise when a check fails or lacks evidence. Use `context.node` for subscriptions, `wait_for_condition()` for timed observations, `context.event()` for measurements in `steps.jsonl`, and `context.artifact_dir` for files. Set `"monitor_flight_health": true` when using `context.flight` with the verified launch origin and saved polygon. See the [scenario API](../../ros_packages/atlas_bringup/atlas_bringup/scenario_context.py) and [flight session](../../ros_packages/atlas_bringup/atlas_bringup/flight.py). Script nominal pilot actions in the scenario. Reserve `ask_operator()` for agreed operator decisions, such as a physical re-arm. Replay prompts select their first choice.

## Simulate the scenario

Run `run_simulation_test` with `background=true`, `drone_model="dev_drone"`, the selected Dev SDF if configured, `px4_parameters={"COM_RC_IN_MODE": 1}`, the fence's takeoff pose in Gazebo ENU, and the shared `application_launch`. Pass `aaa_scenario_id` and the clean feature Git root as `source_repository_path` (`/home/ws` or `/home/ws/src/<feature-repository>`). Follow the returned job ID with `simulation_status` until the result is available. For the original fence, use this `test_argv`.

```json
["python3", "-m", "atlas_bringup.simulate_scenario", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
```

The replay must exercise the committed pilot actions, mode hand-offs, feature assertions, touchdown, and disarm. For a planned PX4 response, use `test_kind="failsafe"` and record the response window and supervised recovery separately. A qualifying replay has passing Atlas startup and scenario proof, verified airborne and terminal state, and `flight_completion.recovery_attempted=false`. Keep `result.json`, `scenario_pass.json`, logs, and bag. Rerun when the commit, scenario, launch, fence setup, hashed Atlas flight code, bridge pin, or matched PX4 settings change. [Replay bringup and evidence](../../docs/flight-workflow.md#replay-the-atlas-scenario)

## Report

The bench check verifies startup and publishers. Put actual in-flight feature checks in Atlas steps and link measured evidence in the same acceptance checklist. Require the matching replay, verified Pi revision, physical feature evidence, and an Atlas result of `passed` with observed airborne telemetry, confirmed touchdown and disarm, and a finalized bag with core PX4 samples. Report the feature and platform SHAs, simulation result path, Pi deployment log, AAA run directory and bag, and which criteria were covered only in simulation. Keep unresolved checks pending and name the blocker. When every check is closed, call `finalize_runs` and report which runs it kept and where the archive is.
