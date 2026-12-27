---
name: ros2-aaa-testing
description: Verify a ROS 2 feature in supervised AeroAquaArena flight after a matching Gazebo replay. Use for Atlas deployment, bench checks, and operator-approved flight retries after a failure.
---

# Supervised AAA verification

Use this workflow when the agreed plan includes physical AAA. Carry forward the replay's [workflow evaluation](../athena-planning/references/workflow.md#record-the-evaluation). Start `aaa` before deployment preflight and record waits for Codex confirmations and explicit operator requests, including ground setup and placement. Flight jobs record dashboard approval, arming acknowledgment, and battery-change waits. Close the phase and evaluation with the observed outcome, including cancellation or a blocked transition.

## Order of work

Use the [confirmed flight parameters](../athena-planning/SKILL.md#confirm-flight-parameters) and [agreed tolerances](../athena-planning/references/flight-planning.md#choose-flight-tolerances) for both the qualifying replay and physical flight. Resolve any open choices before running the affected scenario.

1. **Replay.** Require a [matching Dev-drone pass](#simulate-the-scenario) on a clean commit of the feature and scenario before proceeding. Iterate on local commits and publish only the commit that passed.
2. **Preflight.** Push the replayed commit to the feature repository's main branch unchanged. If publishing changes the SHA, for example after a rebase, replay the new commit. Pin the feature SHA in the platform's `development.repos` and `onboard.repos`, run `scripts/validate_repository_set.py`, and commit and publish platform main. Call `preflight_onboard` with the pinned revisions, replay result, agreed world SHA-256, and planned scenario and Pi launch inputs. Keep `preflight_id` and resolve blockers, including any required network switch. [Platform checkout](../athena-planning/references/workflow.md#workspace) · [Preflight inputs and Wi-Fi setup](references/validation.md#preflight)
3. **Deploy.** Obtain fresh [ground confirmation](#ground-setup-confirmation) for `operation="deployment"`. Call `deploy_onboard` with the same preflight inputs, `preflight_id`, and `ground_setup_confirmed=true`. Wait for a verified Pi deployment.
4. **Bench-check.** Obtain fresh ground confirmation for `operation="bench check"`. Call `check_onboard` with `deploy_job_id`, `ground_setup_confirmed=true`, and `expected_publishers` or `expected_topics`. For each periodic output, set the lowest acceptable rate in `minimum_rates_hz` and use `observe_seconds` of at least 2. Verify launch shutdown and PX4 disarm before anyone approaches. [Bench supervision and observation window](references/validation.md#bench-supervision)
5. **Prepare.** Call `prepare_aaa` with `deploy_job_id`, `scenario_id`, and the replay's `fence_profile`. Follow live checks and placement prompts in the [Atlas dashboard](http://127.0.0.1:8081/). If the Vicon Tracker name changes, update `AAA_VICON_OBJECT_NAME` in the platform's `scripts/config.py` and prepare again.
6. **Fly.** Call `run_aaa_test` with the current `prepare_job_id` and successful `check_job_id` from the same deployment. Relay the Atlas layout prompt, including any missing or omitted fixture details from the agreed layout. The prompt lists [replay positions and sizes](references/validation.md#layout-confirmation). The operator selects **Layout matches** only after checking the physical setup against that replay. If the layouts differ, cancel the attempt. Restore the agreed physical layout or obtain a qualifying replay for the revised layout. After the layout is confirmed, the operator approves the scenario in Atlas and pulls SH when prompted. If landing or disarm is uncertain, notify the operator immediately. Athena keeps the live stack and Pi launch available until safe shutdown can be verified. [Atlas safeguards](references/validation.md#flight-safeguards)

For an unchanged repeat, prepare again using the same deployment, scenario, and fence, then use the new preparation ID with the saved check ID. Each flight job requires a fresh layout confirmation, flight approval, and SH. If a fault pauses the job, verify aircraft state and obtain the applicable fresh confirmation. For a low-battery arm refusal, follow the battery-change prompt within the active job. When Athena restarts the attempt after the battery change, it asks for a fresh layout confirmation. A physical re-arm after touchdown requires fresh operator confirmation.

## Track and resume

Use `aaa_status` with the same job ID after a pause or interruption and relay `operator_action` prompts. For polling arguments, saved job records, and turn handoffs, follow [job tracking](references/validation.md#job-tracking).

## Fix and retry a failed flight

Use this loop when the user asks to fix and retry a failed AAA flight or sets a goal to keep going until the agreed physical flight checks pass. Carry forward the scenario, acceptance checklist, and any agreed retry budget.

1. **Resolve the current attempt.** Follow its job ID to a terminal result. If it was interrupted or aircraft state is uncertain, notify the operator and wait for confirmation that the aircraft is grounded and disarmed and any Pi test launch has stopped before starting another hardware operation. Keep the live stack available while landing or disarm is uncertain. Treat operator cancellation as a stop.
2. **Diagnose and repair.** Preserve the failed job ID, `outcome.json`, Atlas step events, Pi log, and bag where available. Use the first failed criterion and the recorded evidence to identify the cause. For a feature-code defect, make a focused fix and run the relevant [package checks](../ros2-development/SKILL.md#validate-changes). Keep the agreed assertions, tolerances, and safety limits. If equipment or setup caused the failure, surface the needed correction to the operator and use the unchanged-repeat procedure once it is resolved. If the evidence is inconclusive, continue diagnosis offline and report any missing evidence or operator action needed before another flight.
3. **Check the failed flight offline.** [Replay the physical recording](references/validation.md#retry-evidence) on the candidate revision when the recorded inputs can test the failed criterion. A failed or inconclusive replay keeps the retry pending. When replay cannot test the criterion, record the reason and a follow-up check in the retry evidence.
4. **Revalidate and fly.** Obtain a qualifying Gazebo replay for the exact revision. Pass `retry_evidence_path` to preflight and deployment, then bench-check and prepare again. Both ground confirmations are specific to the new deployment and bench check. Summarize the defect, fix, physical evidence, and Gazebo result before the new Atlas approval and SH action. Follow the new job through completion.
5. **Check the goal.** Repeat within the agreed scope and budget while evidence supports another fix. Finish after the [completion evidence](references/validation.md#completion-evidence) satisfies the agreed checklist on the verified revision. If execution stops earlier, report the last verified outcome and the remaining blocker or operator action.

## Ground setup confirmation

Call `confirm_ground_setup` for the pending operation. Set `ground_setup_confirmed=true` only after a positive answer. A declined, cancelled, or unchecked card leaves the operation pending. If the card is unavailable, ask the operator to confirm that the aircraft is grounded and PX4 is disarmed, with all propellers removed or everyone behind the AAA-approved barrier at the required clearance and aircraft-side access controlled. Maintain that setup through bench shutdown and verified disarm.

## Atlas scenario files

Commit `athena/aaa/<scenario_id>/manifest.json` in the feature repository. Its `scenarios` list contains one entry with matching `scenario_id`, `feature_package`, a positive integer `scenario_deadline_seconds`, and ordered `steps` with unique `step_id` and positive integer `time_budget_seconds`. Optional dashboard fields include `name`, `objective`, step `label`, `success_criteria`, and `failure_criteria`.

Use `recording_topics` entries with `topic` and ROS `message_type`, such as `px4_msgs/msg/VehicleLocalPosition`. Atlas resolves the installed PX4 topic version. Record feature inputs and outputs alongside Vicon or PX4 telemetry for motion and modes.

For an Atlas-piloted takeoff into Position hover, use PX4 native takeoff in both replay and flight. Pass the agreed height tolerance to the takeoff and verify a continuous hover after the Position switch. Use stick takeoff when the test calls for pilot stick inputs during liftoff.

For Position, Altitude, and Stabilized hover checks, use the agreed horizontal and vertical tolerances and verify clearance for the next maneuver from the measured hover.

### Portable maneuvers

Put a `maneuver` in every step. Start on the ground and finish landed and disarmed. For a native Position-hover takeoff, use `"kind": "takeoff"`, `"method": "native"`, and `"mode": "position"`. Follow it with a Position `hover` step and use the same `altitude_up_m` and `height_tolerance_m` in both steps. `maximum_drift_m` sets the horizontal hover tolerance when a separate height tolerance is present. For an application-owned leg, use `feature_phase` and the fully qualified `feature_node`. List application-selected modes in `allowed_modes`, choose a smaller region if needed, and describe the return of control. Leave at least 15 s in the step budget beyond the feature duration. Set `ends_landed: true` when the phase ends on the ground. [Maneuver examples](../../examples/aaa/README.md) · [Hand-off rules](../ros2-gazebo-testing/references/flight-session.md#application-owned-flight-feature-phases)

### Python scenarios

Place `scenario.py` beside the manifest and define `run(context, scenario)`. Use `context.run_step(step_id, callback)` in manifest order and raise when a check fails or lacks evidence. Use `context.node` for subscriptions, `wait_for_condition()` for timed observations, `context.event()` for measurements in `steps.jsonl`, and `context.artifact_dir` for files. Set `"monitor_flight_health": true` when using `context.flight` with the verified launch origin and saved polygon. See the [scenario API](../../ros_packages/atlas_bringup/atlas_bringup/scenario_context.py) and [flight session](../../ros_packages/atlas_bringup/atlas_bringup/flight.py). Script nominal pilot actions in the scenario. Reserve `ask_operator()` for agreed operator decisions, such as a physical re-arm. Replay prompts select their first choice.

Use `verify_offboard_handoff` for trajectory timing when the pilot returns from Offboard to Position. Keep the compared timestamps on the same clock in both environments. [Offboard handback timing](../ros2-gazebo-testing/references/px4-dds.md#time-offboard-handbacks-across-gazebo-and-aaa)

Use `flight.takeoff(up_m, method="native", mode="position", height_tolerance_m=height_tolerance_m)` for an Atlas-piloted takeoff into Position. Follow it with `flight.observe_position_hover(duration_s, tolerance_m=horizontal_tolerance_m, height_tolerance_m=height_tolerance_m, altitude_up_m=up_m)`. The check keeps Atlas's sticks centered and requires fresh PX4 and Vicon samples across the full hover window before the next maneuver.

## Simulate the scenario

Use the [Dev-drone replay procedure](references/validation.md#replay) for the launch arguments, clean source checkout, matching room and fence, required proof, and changes that require a fresh pass. Keep the qualifying `result.json` path for preflight.

## Report

Use Atlas flight steps to verify in-flight feature behavior and link measured evidence in the acceptance checklist. Keep unresolved checks pending with their blockers. Follow the [completion criteria, reporting, and archival procedure](references/validation.md#completion-evidence).
