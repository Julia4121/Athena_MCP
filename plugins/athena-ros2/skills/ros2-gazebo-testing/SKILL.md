---
name: ros2-gazebo-testing
description: Prepare Gazebo SDF inputs and run Gazebo/PX4 integration tests for an Athena scenario with an X500 or Dev drone. Use when a ROS 2 feature needs simulation evidence, including before AAA deployment.
---

# ROS 2 Gazebo testing

Pass the absolute host folder Codex launched in as `project_dir` on every Athena tool call. The container sees the selected workspace at `/home/ws`. An explicit `ATHENA_WORKSPACE` overrides the launch folder.

Use the agreed [Athena scenario](../athena-planning/SKILL.md) and the ROS code from [development](../ros2-development/SKILL.md). `run_simulation_test` starts Gazebo, PX4, ROS bridges, recording, and contact monitoring. The test command sets up the simulated flight and checks the scenario's measurable criteria.

The default `test_kind="flight"` requires touchdown and disarm after takeoff. End the test with `FlightSession.land()` or verify the same fresh PX4 land and arming telemetry in the custom controller. Use `test_kind="failsafe"` for a planned PX4 response with its own assertions and observation window. To test an Offboard setpoint loss, enter Offboard with `FlightSession.set_mode("offboard")`, then call `stop_offboard_stream()`, which returns `stopped_px4_us`. Observe PX4's response with your own subscriptions while you spin the node, then call `land()`, which goes straight to Auto Land while PX4 reports a failsafe. Do not reach into private `FlightSession` attributes for this. Use `test_kind="diagnostic"` for ground-only probes. In an ordinary flight, the runner attempts bounded simulated recovery if the controller exits or times out while armed. A recovery attempt leaves the ordinary test failed. Review `flight_completion` in `result.json` for recorded airborne and terminal evidence, the live final state, and any recovery attempt.

For AAA handoff, set `drone_model="dev_drone"` and run the complete physical test scenario in a Gazebo model of the AAA room. Use the selected Dev SDF. Match the planned fixtures and clearance limits, start pose, route, mode handoffs, scenario parameters, and criteria that can be measured in simulation. Include the planned landing and disarm, including the recovery after a failsafe observation. Pass the shared `application_launch` and `source_repository_path` for the clean feature checkout. Pass `source_repository_path` only for a Git checkout root; omit it for other simulation runs. Save the passing `result.json` and evidence that identifies the scenario and confirms its checks. Reuse a pass only when it records the Dev drone, confirms landing and disarm within the test sequence, and matches the planned AAA scenario and exact feature commit. Rerun it if the scenario or feature commit changes. Record additional worlds, obstacles, and fault cases as separate simulations.

## Inputs

Follow the [Gazebo input workflow](references/sdf-inputs.md) to generate missing files and add the required systems or scene elements to an incomplete world before running the test. Supply `world_sdf` and a spawn pose for either vehicle. Pass the X500-compatible model via `drone_sdf`. For Dev tasks, select `drone_model="dev_drone"` for the Dev-specific PX4 defaults and pass a configured Dev `drone_sdf` when selected. Omitting that path uses the bundled Dev SDF. Set `spawn_pose.z_m` to the floor height plus 0.058 m for a grounded Dev start, and use `foot_0` through `foot_3` to identify its landing contacts. The runner accepts overrides through `px4_parameters`. For a Dev camera test, use the current `sim_bringup` scaffold and `record_topics` with `/rgb_camera/image` and `/rgb_camera/camera_info` as needed.

Generate every world with the configurator, never by hand. A hand-written room misses Gazebo systems and the geodetic reference that PX4's sensors need, and the runner rejects it. For an empty room, use the manifest and command under [Generate and inspect](references/sdf-inputs.md#generate-and-inspect) and write the output to `<workspace>/agent/athena/fixtures/<scenario-id>/`. Then add furniture or pillars with `build_world`. Use the selected drone SDF unchanged; if PX4 preflight fails, fix the world rather than the drone's sensors.

The current `sim_bringup` helpers are at `/opt/athena_ros2_plugin/scaffold/sim_bringup` in the development container. Read them there, because other copies of `sim_bringup` on the machine may be older.

## Steps

1. Check the scenario's checkpoints, modes, time budgets, and thresholds against the workspace and SDFs. Preserve the requested forward/right signs in the targets, events, and report. A 4 m right leg has `right_m=+4`. PX4 local coordinates are NED and Gazebo world coordinates are ENU. Use `estimate_path_budget()` to check route length and time.
2. Before the first full run, write a short trace in your working notes: each plan requirement (geometry, parameters, mode handoffs, hold and stop behavior) with the code that implements it, and each pass criterion with the test assertion that enforces it. Quote the plan's wording for each requirement rather than paraphrasing it, and check the code against those exact words: "two circular lobes of diameter D" rules out a lemniscate or other curve that only resembles a figure eight. Close every gap first; a requirement found missing after a pass costs another full run. Assert each criterion directly inside the test:
   - Build the test's reference geometry from the plan's definition, independently of the application's trajectory code. A test that reuses the application's shape formula cannot catch a wrong shape. For circular paths, check that the moving samples lie at the planned radius from the planned centers.
   - The runner fails a flight on any contact other than landing gear on the floor, and on any PX4 failsafe while armed, so the test needs no collision or failsafe assertion of its own.
   - Derive exact counts from the flown path with `sim_bringup.checks.count_visits(path, point, enter_m=..., leave_m=...)`, for example visits to each loop's far point or to each waypoint, and require every planned part of one completion to be visited. Then assert that the application's own report, such as a log line or topic, matches that count. Never use the application's report alone, lower bounds on path length, or time: an application that flies half the pattern and counts it as complete passes all three.
   - Check timed holds with `sim_bringup.checks.HoldMonitor` during the flight, as shown under [Application-owned Offboard](#application-owned-offboard-pilot-handoff), and with `check_hold()` on a saved bag. The timer starts when the vehicle arrives at the hold point, and the hold ends the planned duration later. The first two seconds absorb the arrival overshoot and are not checked, so the test never waits for the vehicle to settle. This fixed grace is how Athena measures a planned hold; do not add a settling wait or a hold window of your own. If the hold breaks after the grace, slow the application's arrival at the hold point.
   - Take expected values for derived checks, such as heading along the path, from the planned geometry at the nearest planned point. Do not take them from the vehicle's own motion, which lags the path.
   - Subscribe to PX4 topics in the test with `sim_bringup.test_support.px4_subscription_qos()`. A reliable subscription never receives PX4's best-effort telemetry.
   - Measure each plan budget from the event the plan names, such as the end of priming, not from an earlier proxy.
3. Build the changed packages with `build_packages`. Call `run_simulation_test` with the vehicle selection, world SDF, spawn pose, and test command:
   - Use the installed `application_launch` filename without a `launch/` prefix. For a simulation-only test that owns flight control, omit `application_launch`.
   - Pass a script as `["python3", "<path>"]` in `test_argv` unless it is executable.
   - For nonvisual tests, `disable_rendering_sensors=True` removes camera and lidar rendering from SDF copies while preserving collisions and PX4 flight sensors.
   - Keep PX4's default landing parameters for a flight that ends in `FlightSession.land()`. When PX4 itself lands the vehicle (a failsafe, geofence, or battery response), request `MPC_LAND_SPEED=0.3` and `MPC_LAND_CRWL=0.1` in `px4_parameters`, confirm the applied values in the PX4 log, and inspect speed at each gear/floor contact onset.
   - Add other PX4 parameters and `record_topics` as needed.
   - Set `headed=True` on every run, including retries, when the plan records that the user wants to watch; a Gazebo window opens on their desktop for the run's duration. Otherwise runs are headless.
4. Run the complete scenario. Inspect `result.json` for the last phase, process exits, and diagnostics. Read the corresponding process or test log and inspect `flight_report.json` and the bag when available.
5. Treat a failed attempt as progress to report while debugging. Each full run spends about 40 s on startup and finalization alone, so verify fixes offline before flying again:
   - Read the test log, application log, `flight_report.json`, and bag past the first failure, and fix every independent fault they show in one pass rather than one fault per run.
   - Reproduce an application logic fault, such as a PX4 local-frame reset, a delayed or backward `/clock` sample, stale telemetry, or an unexpected mode change, in a unit test fed with the recorded values. Make it pass before rerunning.
   - Check new or changed test assertions against the saved bag with a short `dev_exec` script. Source `<artifacts.scaffold_install>/setup.bash` from that run's `result.json`, then call `sim_bringup.flight_report.read_bag(<artifact_dir>)`. It takes the spawn yaw from `result.json`; pass `spawn_yaw_rad` to override it. When the saved bag answers the question, do not fly again for that change.
   - For preflight failures, validate required inputs and their paths inside the runner. When readiness evidence points to startup or arming, use a targeted probe or short baseline with the agreed fixture.
   - Rerun the complete flight when setup, control, or flight code changed, or when the saved evidence cannot show whether the fix works.
   - A `takeoff()` timeout reports the altitude reached, the shortfall, and the current climb rate. A climb near zero below the target points to thrust or `MPC_THR_HOVER`, not to the timeout, so check those before raising `timeout_seconds`.

   Continue diagnosing, fixing, and rerunning until the complete agreed scenario passes on the final implementation, or until a specific blocker prevents further in-scope progress or the user stops the run. Keep the user-selected drone model and SDF for retries and diagnostic runs. Get the user's approval before switching either. If blocked, identify the prerequisite, link the relevant evidence, and state which criteria remain unverified.

## After a passing run

Once a complete run passes every agreed criterion on the current code, stop. Confirm completion from the test result and evidence for the agreed fixture and criteria.

- The result then carries `next_step`, and `run_simulation_test` refuses another flight in that workspace unless `rerun_after_pass_reason` names a plan requirement the passing run misses.
- Do not edit the application, the test, package metadata, or docs afterwards, because the delivered code must be the code that passed.
- Report log wording, extra assertions, edge-case hardening, review suggestions, or refactors as follow-ups instead of making them, because any code change needs another full run.

## Simulation-only flight control

For a test-owned vehicle, use `sim_bringup.flight.FlightSession` with a test-owned ROS node; its blocking calls spin that node.

- **Frames.** `wait_ready()` captures launch heading, and arming anchors the launch origin. `Pose` is launch-relative North/East/Up with absolute PX4 yaw. `FlightSession.forward_right_pose()` uses the measured launch heading. When the task fixes spawn yaw in the world (for example, yaw 0° facing +X), use `pose_from_forward_right()` with NED heading `π/2 − world_yaw` for its forward/right waypoints, even if PX4 measures a different launch heading. For example, `pose_from_forward_right(6, 4, 3, π/2)` maps to PX4 north −4 m, east +6 m.
- **Calls and modes.** Use `takeoff`, `set_mode`, `goto`, `follow_path`, `hover`, and `land` in a context manager. Select each requested mode before moving and assert recorded PX4 nav state throughout. For a single-mode route, keep that mode during every moving leg, including transit between checkpoints.
- **Speed and tolerances.** Budget realistic time: path speed is a target, not guaranteed ground speed. In Position mode, start with the helper's 0.7 m/s default for travel unless a lower speed is required; smaller stick demands can stall in this PX4 simulator. Keep the default 3D settle radii for transit (`goto`: 0.25 m; `follow_path`: 0.35 m) unless the task requires tighter control; measure separate horizontal and height limits in the test.
- **Hovers.** Fly directly to the first pose with the desired yaw. `hover(duration)` counts PX4 time, the clock your assertions use, so a hover of the planned duration needs no extra margin. For consecutive holds at one waypoint, keep a continuous hold for their combined durations plus a one-second measurement margin, then record both step completions without a `goto` between them. For a neutral Stabilized hold, arrive with low speed, center controls, and verify the full hold in the bag; `hover()` actively controls.
- **Shapes.** For a Position orbit, put the center ahead of its entry point so the initial inward yaw matches arrival, follow the circle at about 0.6 m/s with inward yaw at each point, and confirm at least 80% of moving bag samples face the center within 20°. For a figure-eight, place lobe centers on opposite sides of the crossing with separation equal to the sum of their radii; measure radii, directions, and the near-tangent join.
- **Landing.** Settle over the landing target, then call `land()`. In Position mode or test-owned Offboard it first descends to 1 m above the launch point, then hands over to PX4 Auto Land. A direct Auto Land from a few metres touches down at over 1 m/s and bounces without settling. A Position-mode `goto` to 0 m can stall; check 0 m AGL after touchdown. Confirm landed/disarmed state.
- **Several trials.** For several complete takeoff-and-landing trials, call `run_simulation_test` once per trial or requested mode. PX4's local origin can shift when the vehicle re-arms in one run, so a shared route report can disagree with the recorded evaluator coordinates. Before finishing, ensure the latest captures contain one completed flight per requested mode; repeat any missing mode after failed attempts. Inspect each recorded flight separately.

Custom ROS code and controls remain available.

## Application-owned Offboard (pilot handoff)

When the application under test flies in Offboard while a pilot arms, takes off, and switches modes, the test plays the pilot. Take off and hover with `FlightSession` in Position mode, then call `offboard_handover(until, timeout_seconds=..., on_sample=...)`. It waits until the application has streamed `OffboardControlMode` for about a second, and raises with the publisher count if the stream has not started within `stream_timeout_seconds` (default 15 s). It then switches PX4 to Offboard without publishing setpoints of its own, keeps the pilot's neutral stick input alive, passes each local-position sample and status to `on_sample`, and returns to Position once `until(position, status)` is true. It raises if PX4 leaves Offboard or enters failsafe. Then call `land()`. Do not call `set_mode("offboard")` for this: it starts the test's own setpoint stream, which competes with the application's. Do not command modes or call private `FlightSession` methods such as `_command` or `_mode` yourself. The session then loses track of PX4's mode and aborts. For checkpoint budgets, use the returned `priming_to_offboard_seconds` (from the application's first heartbeat to Offboard), `offboard_entry_timestamp_us`, `offboard_seconds`, and `return_seconds`.

Measure a hold with `HoldMonitor` inside `on_sample` and end the handover with it:

```python
from sim_bringup.checks import HoldMonitor

hold = HoldMonitor(duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2)

def on_sample(position, status):
    record(position, status)  # route checks, completion detection, ...
    if pattern_finished:      # arrival: the application reports its completion
        error = math.hypot(position.x - center_n, position.y - center_e)
        hold.add(position.timestamp / 1e6, error, math.hypot(position.vx, position.vy))

session.offboard_handover(lambda *_: hold.done, timeout_seconds=60.0, on_sample=on_sample)
summary = hold.result()  # raises AssertionError explaining an incomplete hold
```

The pilot's stick input and the session's own streams only publish while the test spins its node, inside session calls or `rclpy.spin_once`. Keep callbacks cheap, and analyze the recorded samples after `land()`. Any pause in the test of more than about half a second can trigger PX4's manual-control-loss failsafe. Measure checkpoint durations with PX4 `timestamp` values or `/clock`, not wall time, because Gazebo can run slower than real time. Time holds from arrival with `HoldMonitor`, as step 2 describes.

## Evidence

The runner writes `contacts.jsonl` and `flight_report.json` after the test command exits, so the test cannot read them. For `test_kind="flight"` the runner itself fails the run on any contact other than landing gear on the floor and lists the contacts in `flight_report.summary.unexpected_contacts`. It also fails the run when PX4 enters a failsafe while armed, even if the vehicle later lands, and names the failsafe flags that tripped in `flight_report.summary.armed_failsafe`.

Use `sim_bringup.test_support.write_step_event()` for timed checkpoints and `write_step_completed()` for observed faults. When the test measures a criterion, record the measured values with the step, for example `write_step_event("hold", vehicle_status, result=monitor.result())`. `run_simulation_test` returns these in `scenario_steps`; quote them in the report instead of recomputing them from the bag, which can disagree with what the passing test measured. The `sim_bringup` helpers are also importable in `dev_exec` for dry runs, such as checking a path budget before a flight. After a recoverable fault, re-establish a displaced pre-fault waypoint before flying the requested return leg. Inspect the automatic flight report before claiming success; the test makes pass/fail decisions. Read [flight report usage](references/flight-report.md), [fault testing](references/fault-testing.md), and the [PX4/DDS reference](references/px4-dds.md) for details.
