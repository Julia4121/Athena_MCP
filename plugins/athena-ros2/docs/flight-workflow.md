# Athena ROS 2 flight workflow

Agree on the scenario, success criteria, and evidence with the user. A Gazebo-only plan ends with a passing simulation. A plan that includes AeroAquaArena (AAA) proceeds from a matching Gazebo replay to Pi deployment, a grounded bench check, and supervised flight. [Athena planning](../skills/athena-planning/SKILL.md)

## Gazebo-only and AAA safety comparison

| Who enforces it | [Gazebo only](#run-a-gazebo-only-test) | [AAA Gazebo replay](#replay-the-atlas-scenario) | [AAA physical flight](#pi-deployment-and-aaa-test) |
| --- | --- | --- | --- |
| **Atlas flight session** | `FlightPolicy.open()` leaves the flight envelope to the test. The feature guard still checks commands and modes. | The AAA policy limits flight targets and feature hand-offs. Portable and opted-in Python scenarios load the saved room polygon. | The same flight session policy, guard, and polygon setup apply. |
| **Atlas runner** | The simulation runner verifies the test result and recorded flight state. | The replay checks startup, arms in Position, and runs the scenario with flight-session checks and a simulation timeout. | A separate watchdog monitors Vicon, PX4 telemetry and speed, joystick selection, publishers, and deadlines. It supervises landing on failure. |
| **PX4** | SITL applies the simulated vehicle's configured checks and failsafes. | SITL runs its pre-arm checks and uses the AAA estimator, battery, Return, and hover thrust settings. Atlas supplies the saved room-fence checks. | The launcher also configures PX4's saved geofence, SH arming authorization, and RC and Offboard-loss settings. |
| **Application supervisor** | It watches the flight session's heartbeat once attached. An `Open` feature phase can test application-owned arming. | The supervisor watches for arming when Atlas is detached and for heartbeat loss when attached. | The same supervisor watches apply during flight testing. The bench check watches for arming throughout. |

## Setup and sessions

Install the plugin, checkouts, and development image. Pass the host folder Codex launched in as `project_dir`. Athena mounts it at `/home/ws` unless `ATHENA_WORKSPACE` selects another folder. Private repository creation needs `GITHUB_TOKEN`. For AAA, the Pi also needs SSH access to the published repositories. [Installation](../../../README.md#install)

The workspace holds imported repositories under `src`, and feature packages can live at its root or under `src`. Sessions pointing to the same workspace share source, builds, and logs. Athena serializes build writes to that workspace.

- **Simulation** uses the host `athena-simulation` MCP server. Its first tool call starts a session-specific container with a read-only plugin mount, its own network namespace, and local ROS discovery on domain 145. Use `sim_exec` to inspect live ROS or Gazebo state from that container. Development and simulation containers mount the same workspace, so build outputs and recordings are available from either. Each run gets a unique Gazebo partition. PX4 SITL connects to its DDS agent on local UDP port 8888, so sessions in separate workspaces can run concurrently. The container closes with the session or after five idle minutes. Headed Gazebo uses the local X11 or XWayland display, with the display socket and authorization cookie mounted read-only. [Simulation server](../athena_ros2/server.py)
- **Physical AAA** uses the host `athena-aaa` MCP server and the `drone-aaa` container on the platform launcher's ROS domain. The host runs one physical job at a time across workspaces. Athena starts the dashboard through `scripts/startup_atlas_dashboard.py` in the `ATHENA_ATLAS_ROOT` checkout. [AAA server](../athena_ros2/aaa/server.py)

## Use FlightSession in tests and scenarios

`atlas_bringup.flight.FlightSession` is the test pilot in all three run types. For a Gazebo-only test, construct it with the test's ROS node and `FlightPolicy.open()`. For a Python AAA scenario, use `context.flight`, which the scenario runner and replay provide with the default `AAA` policy. A portable AAA scenario invokes the same flight methods from the maneuvers in its manifest.

```python
from atlas_bringup.flight import FlightPolicy, FlightSession, Pose

with FlightSession(node, policy=FlightPolicy.open()) as flight:
    flight.wait_ready()
    flight.takeoff(1.0, mode="position")
    flight.goto(Pose(1.0, 0.0, 1.0), speed_mps=0.7)
    flight.land()
```

- **Wait for telemetry through the session.** By default it spins the ROS node in a background executor and sends pilot inputs at 20 Hz on a steady clock. Use `flight.wait_for(predicate, timeout_seconds, description)` for your test's own subscriptions and let the session handle ROS spinning.
- **Write targets relative to launch.** `Pose` uses north, east, and up in metres, with absolute PX4 yaw in radians. Use `forward_right_pose()` when a route is relative to the launch heading. `follow_path()` tracks a route continuously. `hold()` measures elapsed PX4 time and restarts the hold if the drone leaves a supplied tolerance.
- **End the flight explicitly.** `land()` waits for PX4 to confirm touchdown and disarm. Exiting the context manager closes the session and stops its streams. Use `stop_offboard_stream()` in an isolated `Open` test when the scenario calls for observing PX4's Offboard-loss response.

See the [Gazebo FlightSession reference](../skills/ros2-gazebo-testing/references/flight-session.md) for takeoff methods, flight assertions, and fault tests.

## Prepare the feature

Keep pilot actions and assertions with the feature source. Use one installed ROS application launch across environments and pass variant or environment settings as launch arguments or ROS parameters. Use a [feature phase](#hand-flight-control-to-the-application) when the application needs to fly part of the route.

To create a package, run `uv run --directory "<plugin>" --locked python -m athena_ros2.repositories feature --workspace "<host-workspace>" --package <ros_package_name>`. The helper follows the workspace's Git layout and asks for a repository when the layout is mixed. Use `build_packages(packages=[...], project_dir=...)` for targeted builds and `dev_exec` for debugging. Athena brings in pinned `px4_msgs` when needed. The simulation runner stages `sim_bringup` and builds the application when you pass `application_launch`.

## Run a Gazebo-only test

Use `build_world` to add preset obstacles to a supported empty room or place custom models in an existing world through `model_includes`. Pass the world, drone, and `test_argv` to `run_simulation_test` with the agreed localization settings. Provide an X500-compatible `drone_sdf`, or choose `drone_model="dev_drone"` with an optional custom Dev SDF. Supply the package and installed launch filename in `application_launch` when Athena starts the application. The recording, logs, and flight report are saved under `/home/ws/agent/athena/simulation/`. [Gazebo testing](../skills/ros2-gazebo-testing/SKILL.md)

Use `background=true` to start a simulation and get a `job_id` immediately. Call `simulation_status` with that ID and the same `project_dir`. Set `wait_seconds` up to 30 and pass each returned `revision` as `after_revision` on the next call. The status includes the current phase, phase history, and final result. Keep the Athena simulation server open while the job runs. In headed mode the viewer opens after Gazebo and PX4 are ready.

When you provide `source_repository_path`, Athena builds the application into fresh build and install directories under the run directory. With `application_launch`, the development container can reuse the clean platform-pinned PX4 dependencies from its workspace underlay when the image, dependency pins, and build environment match. The result records the underlay and whether it was reused. With a test-owned launch, Athena builds all discovered workspace packages. The container mounts the selected Git worktree's metadata read-only so Git can verify the source revision.

With the default `test_kind="flight"`, fresh PX4 telemetry and the recording must show takeoff, touchdown, and disarm. Check observed vehicle state and motion after sending commands. If the test exits or times out while armed, the runner attempts bounded Auto Land in SITL and records it under `flight_completion` in `result.json`. Recovery leaves the flight test failed. Use `test_kind="failsafe"` to assert a planned PX4 response or `test_kind="diagnostic"` for a ground-only probe.

A flight test also needs a drone contact sensor with an absolute topic and a complete contact recording. A missing or interrupted contact recording fails the flight test. `recording.contacts` in `result.json` reports the configured topics and whether coverage completed.

## Replay the Atlas scenario

1. **Write and publish the scenario.** Put `manifest.json` under `athena/aaa/<scenario-id>/` in the feature repository. A portable scenario has a `maneuver` in every step. Use `scenario.py` beside the manifest for custom pilot logic and assertions. Portable scenarios start on the ground and finish landed and disarmed. Atlas or the application can fly intermediate legs. For Atlas takeoff, `method` defaults to `native`, and `stick` ramps throttle to lift off before climbing in Position. Commit and publish the scenario with the feature. [Scenario API](../skills/ros2-aaa-testing/SKILL.md#atlas-scenario-files) · [Examples](../examples/aaa/README.md)
2. **Match the room and flight plan.** Use the same fixtures, limits, checkpoints, hand-offs, parameters, and acceptance criteria as the physical flight. Start from the selected fence plan's saved Home. The default `original` (`original_fence.plan`) faces Vicon +X and leaves at least 4 m to the edges. The `alternative` (`vicon_room_fence.plan`) faces Vicon +Y and leaves 1.5 m toward Vicon +X. Use that takeoff position and heading in Gazebo east/north/up coordinates.
3. **Run the replay.** Call `run_simulation_test` with `background=true`, `drone_model="dev_drone"`, `COM_RC_IN_MODE=1` in `px4_parameters`, the shared `application_launch`, and `aaa_scenario_id`. Follow the job with `simulation_status`. Set `source_repository_path` to `/home/ws` for a root checkout or `/home/ws/src/<feature-repository>` for a nested checkout. For the `original` fence, use the following `test_argv`.

   ```json
   ["python3", "-m", "atlas_bringup.simulate_scenario", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
   ```

Athena builds the staged Atlas scenario, reuses the build when the inputs match, and uses `groundstation.repos` to pin `px4_ros_bridge`, `px4_ros_com`, and `px4_msgs`. The relay publishes the Gazebo pose on `/vicon/tas/tas` in frame `map` in place of the room's Vicon receiver. The same `vicon-px4-bridge` used at AAA converts the pose to PX4 external vision. PX4 uses vision for horizontal position, height, and yaw, with GNSS fusion disabled. The relay sets the Vicon origin in PX4, removes its temporary command publisher, and reports ready after PX4 confirms valid position, heading, and vision fusion. If readiness takes more than 45 s, inspect `vicon_relay.log` and `vicon_bridge.log`. [Dependency pins](../athena_ros2/workspace.py) · [Replay bringup](../athena_ros2/simulation/runner.py)

The simulation runner first checks that the Atlas supervisor and child start with SITL landed and disarmed and that Offboard publishers belong to the approved feature. The replay then verifies joystick selection and PX4 pre-arm health, checks the publisher graph and feature supervisor heartbeat, and requires fresh landed telemetry before arming in Position. It runs the scenario and attempts landing if the aircraft remains armed or airborne, including after a failed step. `ask_operator` logs the prompt and selects its first choice. [Replay arming](../ros_packages/atlas_bringup/atlas_bringup/simulate_scenario.py)

**Pass and reuse.** A qualifying run confirms touchdown and disarm in the replay itself and records the clean workspace install under `artifacts.workspace_install`. Keep `result.json`, `scenario_pass.json`, logs, and the bag. The proof records the manifest entry, any `scenario.py`, the Atlas flight code, the full saved fence plan, and the world SDF's SHA-256. Deployment preflight checks the proof against the committed scenario, the published platform settings, and the checksum of the agreed world SDF. Preparation rechecks the proof against the active platform fence and settings. The replay uses `COM_RC_IN_MODE=1` and the matching estimator, battery, Return, and hover thrust (`MPC_THR_HOVER`) settings. Rerun the replay when those inputs change. Match any separately referenced models and fixtures to the agreed layout. [Replay proof](../ros_packages/atlas_bringup/atlas_bringup/scenario_plan.py) · [PX4 replay settings](../athena_ros2/simulation/aaa_vision.py)

**Replay timing.** PX4 SITL runs on the Gazebo clock. Its `/fmu/out/*` timestamps use simulation microseconds. Athena manages `UXRCE_DDS_SYNCT=0` and runs the bridge with `use_sim_time:=true` so external-vision samples use the same clock. `FlightSession` allows up to 20 ms of timestamp offset when matching SITL joystick feedback to the stream it sent. During an armed SITL flight, the active-flight check allows up to 100 ms from the last matching feedback to recover from a timestamp mismatch while PX4 reports fresh, valid feedback from the expected source. [SITL startup](../ros_packages/sim_bringup/sim_bringup/startup.py)

## Pi deployment and AAA test

Pin the published feature SHA in `development.repos` and `onboard.repos`. Run `drone_platform/scripts/validate_repository_set.py`, then commit and publish the platform main branch. The Pi builds its ARM64 workspace from the onboard manifest.

For deployment and bench-check confirmation, the aircraft must be grounded and disarmed, with all propellers removed or everyone behind the AAA-approved barrier at the required clearance and aircraft-side access controlled. Both jobs record confirmation under `ground_setup`. Maintain that setup until the bench launch has stopped and PX4 disarm is verified. If either remains uncertain, the operator verifies both before anyone approaches. Refit removed propellers once the operator accepts the flight plan and physical setup. [Ground confirmation procedure](../skills/ros2-aaa-testing/SKILL.md#ground-setup-confirmation)

1. **Preflight.** Call `preflight_onboard` with `repository_path`, `package_name`, `source_sha`, `platform_sha`, `simulation_result_path`, and `world_sha256`. Compute `world_sha256` from the agreed Gazebo world SDF with `sha256sum`. Supply `scenario_id`, `pi_launch_file`, and `pi_launch_arguments` or use the replay values. List any agreed argument names that vary by environment in `environment_launch_arguments`. Preflight checks the replay, published commits and pins, and Pi connectivity and checkout cleanliness. Save `preflight_id`. Athena stages the published platform commit in a detached worktree.
2. **Deploy.** Get operator confirmation with `confirm_ground_setup(operation="deployment")`. Then call `deploy_onboard` with the same inputs, `preflight_id`, and `ground_setup_confirmed=true`. The worker rechecks the clean checkouts, replay digest, live connectivity, and disarm. It runs `deploy.py ros` on the Pi and verifies both SHAs and the installed package.
3. **Bench-check.** Get fresh confirmation with `confirm_ground_setup(operation="bench check")`. Call `check_onboard` with the deployment job ID and `ground_setup_confirmed=true`. It runs the verified Pi launch (Python, XML, or YAML). Supply `expected_publishers` as topic-to-node mappings, or `expected_topics` when node names are unavailable. Within `duration_seconds`, the supervisor must see disarmed PX4 status and the requested publishers must appear before the `observe_seconds` window starts. Athena checks disarm before launch. With `--kill-on-arm`, the supervisor kills the application and fails the check if PX4 reports armed or status is absent for more than 5 s. The job stops the application before verifying disarm and saving the log. The result records `supervisor_ready`, `supervisor_kill`, and `armed_during_check`.
4. **Prepare the arena.** Call `prepare_aaa(deploy_job_id=..., scenario_id=..., project_dir=..., fence_profile=...)`. Use the replay's fence profile. Preparation stages the platform's pinned dependencies, bundled `atlas_bringup`, and the scenario from the deployed feature commit. It may reuse a build when the staged sources, ROS dependencies, and image match. Open the Atlas dashboard for placement and flight prompts. Preparation starts `drone-aaa`, connects the bridge, and checks Vicon, PX4, RC, QGroundControl, and video. A connected bridge can appear before live Vicon pose is available. [Atlas dashboard](http://127.0.0.1:8081/)
5. **Fly.** Call `run_aaa_test(prepare_job_id=..., check_job_id=...)` with the current preparation and a successful bench check from the same deployment. Atlas asks the operator to compare the physical obstacles and fixtures with the verified Gazebo replay. Choose **Layout matches** after checking their positions, sizes, and orientations relative to takeoff. Choose **Cancel run** if the layouts differ or the match is uncertain. Update the replay if the agreed layout changes. Athena records the confirmation and replay world checksum in `outcome.json` and starts the Pi launch only after confirmation. The operator then approves the scenario in Atlas and pulls SH when prompted. After PX4 confirms arming, `atlas-scenario-runner` flies the scenario. Athena stops the Pi launch once touchdown and disarm are confirmed. If either remains uncertain before shutdown, Athena keeps the live stack and Pi process available to the operator.

**Wi-Fi switch during deployment.** If preflight requires a hotspot, the laptop needs the shared `DronePiNet` profile on a separate adapter and the Pi needs the `aaa-deploy-network` helper from `deploy.py platform`. Use a band and channel the Pi can see. The AAA Realtek USB adapter uses 5 GHz channel 36. Athena uses timed NetworkManager checkpoints for both switches. It commits the switch to the hotspot after confirming SSH, Git access, and live disarm. After deployment it verifies Vicon SSH before restoring the laptop connection, then checks Vicon SSH and ROS and QGroundControl settings on two consecutive probes and confirms a live PX4 ROS sensor sample. An unconfirmed switch rolls back. If installation fails, the active route stays available for recovery.

**Vicon object.** Set `AAA_VICON_OBJECT_NAME` in `drone_platform/scripts/config.py` to the case-sensitive Tracker name (default `tas`). Preparation prefers `/vicon/{object_name}/{object_name}` and falls back to `/vicon/{object_name}/root` when needed. The relay preserves frames and timestamps. PX4, Atlas, and the recording use the canonical topic, and the scenario child resolves legacy `/vicon/tas/tas` subscriptions to it. Prepare again after changing the object.

**Repeat a successful flight.** Recover the deployment and bench-check IDs, scenario ID, and fence profile from the prior result or saved requests. Prepare again for that deployment, scenario, and fence. Use the new preparation ID and the existing bench-check ID in step 5. The flight rechecks Pi revisions and disarm.

**Pi run files.** Each launch gets its own directory under `/home/pi/drone-platform/test-runs/`. Athena removes that directory after it confirms the launch stopped, verifies PX4 disarm after shutdown, and copies the log to the laptop. The job result records `pi_run_removed` and any `pi_run_cleanup_error`. If a prerequisite is uncertain, the Pi files stay available for diagnosis.

## Atlas safety checks

**Both AAA stages.** `FlightSession` checks PX4 state, joystick selection, and feature commands. The AAA policy caps targets at 1.8 m above Home. Portable scenarios and Python scenarios with `"monitor_flight_health": true` initialize the session with the measured launch point, saved polygon, and Return altitudes. Atlas checks targets and feature regions 0.3 m inside that polygon. When a session validates targets without a polygon, its horizontal fallback is 3 m from launch. For monitored native takeoff, Atlas calculates the target from verified Home altitude and Vicon ground height. During physical preparation, portable `goto` targets and region corners also reserve 0.15 m for placement error. Forward/right targets account for up to 10° of heading error. [Preparation checks](../athena_ros2/aaa/workflow.py) · [Fence geometry](../ros_packages/atlas_bringup/atlas_bringup/fence.py)

**Application arming watch.** The AAA replay and physical flight use `--kill-on-arm-without-atlas`. The supervisor stops the application if PX4 reports armed before Atlas's first heartbeat or after Atlas releases it. Once attached, the feature guard judges arming commands and the supervisor stops the application after 1 s of heartbeat silence. The replay verifies DDS acknowledgment of the heartbeat before arming. At AAA, readiness checks that the supervisor and scenario child have discovered each other. An unexpected arm while detached fails the physical test when the supervisor kill is recorded in the Pi log. Look for `supervisor_kill` in the result. [Feature supervisor](../ros_packages/sim_bringup/sim_bringup/feature_supervisor.py)

**Physical arming and flight watchdog.** The separate physical runner gates approval on live readiness and rechecks PX4 health before arming. Check PX4 Messages in QGroundControl if pre-arm checks fail. An arm timeout records the last pre-arm flag and any command acknowledgment. Atlas asks for fresh dashboard confirmation before a re-arm, and the watchdog checks for `rearm_confirmed` after touchdown.

On hardware, `FlightSession` requires fresh, valid feedback from the expected joystick source and matches its sample timestamp to a recent Atlas command within 100 microseconds to account for DDS clock corrections. [Joystick check](../ros_packages/atlas_bringup/atlas_bringup/flight.py)

PX4 ignores the RC mode switch at AAA (`COM_RC_IN_MODE=1`). Before arming, the physical runner selects Position itself when PX4 is landed, disarmed, and healthy in another mode and has selected Atlas's joystick. It retries every 10 s and reports the first refusal on the dashboard. The physical runner monitors fresh Vicon tracking, PX4 position and vision fusion, failsafe flags, joystick selection, publisher ownership, and scenario and step deadlines. Outside native Takeoff and Auto Land, its speed guard checks for stale or invalid velocity and requests Land at 2 m/s horizontal or 1 m/s vertical. For portable and opted-in Python scenarios, the runner also probes the PX4 fence state, RC, and the Pi emergency-switch relay during flight. The runner parks the child, retries Land until PX4 confirms Auto Land, and can request standard disarm after three seconds of fresh samples showing touchdown at rest. The replay uses the scenario's step and maneuver checks and the simulation timeout. [Physical watchdog](../ros_packages/atlas_bringup/atlas_bringup/scenario_runner.py)

**PX4 safeguards.** Both AAA stages use the launcher's battery settings. PX4 refuses to arm below 35% (`COM_ARM_BAT_MIN`) and selects Land at 15% (`BAT_CRIT_THR`, `COM_LOW_BAT_ACT`). The Atlas dashboard marks a fresh reading below that minimum and warns in the confirmation panel. PX4 still makes the arming decision. On hardware, a low-battery arm refusal on the ground pauses the job. After a confirmed battery change and verified disarm, Athena repeats preparation and asks for fresh approval. The physical launcher uploads the full saved polygon and configures Land on a breach of the fence or its 2 m height limit. It also configures the aircraft's RC and Offboard-loss parameters and enables the Pi authorizer for SH and the emergency switch. The replay imports the estimator, battery, Return, and hover thrust settings and uses the SITL failsafes configured for that run. [Replay parameter selection](../athena_ros2/simulation/aaa_vision.py)

## Hand flight control to the application

A `feature_phase` is a scenario step in which the application flies. For example, Atlas can take off and hover in Position, wait for the application to stream `OffboardControlMode` for 1.5 s, and select Offboard. The application supplies the setpoints, the scenario checks the feature's behavior, and Atlas takes back control in `return_mode` (Position by default). [Portable feature phase example](../examples/aaa/aaa_vicon_feature_phase_hold_v1/manifest.json)

- **Identify the application.** Set `feature_node` to the node's fully qualified ROS name. The application publishes directly to `/fmu/in/*` through its normal launch. The AAA graph check reserves joystick and ground-station heartbeat inputs for Atlas, rejects feature-owned estimator publishers, and permits the approved feature on command and setpoint topics. The replay checks the graph before arming, and both stages check it before each portable maneuver. Deployment preflight scans the committed package and its runtime dependencies for Athena test-only and MAVLink references. Keep Athena helpers in tests or scenario code and send application flight commands through ROS so the guard can observe them. [Publisher rules](../ros_packages/atlas_bringup/atlas_bringup/scenario_plan.py)
- **Describe what the application may do.** `allowed_modes` defaults to an empty list. Supported entries are `offboard`, `position`, `hold`, `land`, `precland`, `return`, `takeoff`, `orbit`, and `external`. Mode changes requested through commands count too. For example, include `land` for `NAV_LAND`, `takeoff` for `NAV_TAKEOFF`, `orbit` for `DO_ORBIT`, and `hold` for altitude changes or reposition commands that select Hold. Atlas accounts for its own Offboard switch and for PX4's normal transitions from Takeoff to Hold and from Precision Land to Land. An unexpected mode outside a PX4 failsafe ends the phase.
- **Set the area and time.** `region` defaults to the room under the AAA policy. A smaller region can use a launch-relative `polygon` of `[north_m, east_m]` corners or `radius_m`, with optional `min_up_m` and `max_up_m`. Use `start_timeout_seconds` for the first flight command or Offboard entry and `duration_seconds` for a timed phase. Leave at least 15 s in the step budget beyond the planned duration for hand-off and return.
- **Plan the hand-back.** For airborne portable phases, choose Position or Altitude as `return_mode`. The phase can end when the aircraft lands and disarms, when the duration elapses, or when a Python scenario's `until` condition is met. The application can also send `done` or `land_request` as a `std_msgs/String` on the optional test topic `/atlas/feature/request`. Use `ends_landed: true` on a portable phase that ends on the ground, then plan an Atlas-controlled takeoff if another flight leg follows.

### What Atlas checks during a hand-off

Atlas observes commands as they reach PX4. Its rules check the command, parameters, and current flight state. An input with no rule fails the step. Both policies reject low-level attitude, rate, thrust, and direct actuator setpoints, forced arming or disarming, missions, flight termination, and changes to safety configuration. Ordinary payload and sensor traffic can continue while Atlas flies. Under the AAA policy, Atlas refuses feature arming and allows Return only when `RTL_RETURN_ALT` and `RTL_DESCEND_ALT` are below the ceiling. The replay takes those altitudes from the launcher settings, and the physical runner reads them back from PX4.

Atlas checks setpoints from the start of the feature phase, including before Offboard. The Offboard heartbeat can stream on its own to prime the mode. Stop setpoints within 0.5 s of the hand-back. Atlas normally uses arrival time for that grace period and also accepts a late packet stamped within 0.5 s of the phase's last setpoint if those timestamps advanced during the phase. After the grace period it refuses setpoints while armed and records findings while disarmed. Native Land and Precision Land commands remain available outside a feature phase and interrupt Atlas's current step.

Atlas also cross-checks PX4's command acknowledgments on `/fmu/out/vehicle_command_ack`. PX4 addresses each acknowledgment to the command's source system and component. If PX4 acknowledges a command that Atlas never saw on `/fmu/in/vehicle_command` or `/fmu/in/vehicle_command_mode_executor`, Atlas waits 1 s for a late copy and then acts on the result. An accepted or in-progress command reached PX4 unjudged, so Atlas takes over, except for the payload and camera commands it allows at any time, which it records as findings. A denied or failed command is also recorded as a finding. Such a command came through PX4's `/fmu/vehicle_command` service or was lost on the link to Atlas. Atlas ignores acknowledgments to the known MAVLink systems: QGroundControl (255), the Pi's arm authorizer (10), and drone_platform's preparation tools (246, 247, and 250). It also ignores acknowledgments from MAVLink components. Any other system ID must match an observed command, so add new MAVLink tools to `MAVLINK_PEER_SYSTEMS` in the [feature guard](../ros_packages/atlas_bringup/atlas_bringup/feature_guard.py). It also ignores acknowledgments to PX4's own system and component (normally 1 and 1) for commands that PX4 sends itself, such as Return. A feature that uses source 1/1 for one of those commands can therefore bypass the check, as can a command whose acknowledgment is lost. The graph check also refuses any client of the `/fmu/vehicle_command` service before arming and during flight.

| AAA feature phase check | Limit |
| --- | --- |
| Setpoint speed | 1 m/s horizontal and 0.5 m/s vertical |
| Measured speed | 1.5 m/s horizontal and 0.8 m/s vertical |
| Descent within 0.5 m of the ground | 0.3 m/s commanded and 0.5 m/s measured |
| Room boundary | Atlas checks the aircraft's measured position and projects it 0.5 s ahead for a possible fence or ceiling crossing. |
| Offboard stream loss | Atlas takes over if the heartbeat or setpoints stop for 0.5 s while airborne in Offboard and PX4 local-position telemetry is still fresh. If both streams go stale, PX4's configured failsafes, the session's position-freshness check, and the supervisor's heartbeat watch cover different parts of the loss. |

If a command breaks a rule, PX4 may already have acted on it. Atlas fails the step and orders the supervisor to kill the application process group. During takeover, the session holds in its own Offboard stream or Position when appropriate and yields to an active PX4 landing or failsafe. In Gazebo the supervisor wraps the application launch, and for physical AAA Athena copies the same script to the Pi's test run folder.

### Diagnose a failed run

- **Replay exits or loses manual control.** Read the first error in `test.log` and the last event in `steps.jsonl`, then compare them with `flight_report.json`. `manual_control_signal_lost` can follow a scenario exception because the pilot stream ends with the process. The stream also stops if its last PX4 timestamp is more than 2 s old.
- **Feature phase fails.** Check `steps.jsonl` and the application launch log. A `feature_refused` event names the topic, the publisher when discoverable, and the reason. An acknowledgment for an unseen command names the command and its source system and component instead of a topic. Successful portable phases log `maneuver_result` with the end reason, Offboard entry and return timing, and per-topic counts.

- **PX4 command traffic.** Atlas uses source component 191 and matches its own commands by command ID and timestamp. It matches its own acknowledgments by component 191 and cross-checks every other acknowledgment against the commands it observed. Athena's tools use component 190. Under `Open`, the guard treats those as test commands. Under AAA it also checks that they match the limited runner and relay command rules. [PX4 command helpers](../ros_packages/atlas_bringup/atlas_bringup/px4_topics.py)

## Track validation through completion

- **Follow AAA jobs.** Use `aaa_status(job_id=..., wait_seconds=20)` and pass the returned `revision` as `after_revision` on the next wait. Keep the same job ID after a polling timeout. A `worker_interrupted` phase means the worker exited before reporting a result and hardware state is unconfirmed. Use `wait_seconds=0` for an immediate read. Job records live under `agent/athena/aaa/jobs/<date>_<time>_<kind>_<scenario>_<id prefix>/status.json`, and `agent/athena/INDEX.md` lists every run and job with its result and the runs it builds on. Relay `operator_action` prompts, including which stage is waiting. If work spans turns, record the workspace, scenario, feature revision, replay result path, job ID, and next prerequisite.
- **Close the acceptance checklist.** Use the same criteria across stages and record assertions, measurements, and evidence links. Use that completion condition for a Codex goal when requested. An AAA pass requires the qualifying replay, verified Pi revision, evidence of the feature on hardware, and an Atlas result of `passed` with observed airborne telemetry, confirmed touchdown and disarm, and a finalized bag with core PX4 samples. Report the feature and platform SHAs, simulation result path, Pi deployment log, AAA run directory and bag, and which criteria were covered only in simulation. For a planned failsafe, record PX4's response and supervised recovery separately.
- **Finalize the workspace.** Once the checklist is closed, call `finalize_runs`. It keeps each scenario's newest passing AAA flight with the runs it used, the newest passing simulation, and the current AAA preparation with its deploy and check, so that preparation can still fly. It packs everything else into a uniquely named archive under `agent/athena/archive/`. Report what it kept and the archive path.

## Find the flight code and tests

| Area | Implementation |
| --- | --- |
| Pilot actions and limits | [FlightSession](../ros_packages/atlas_bringup/atlas_bringup/flight.py) owns the pilot streams and flight methods. [FlightPolicy](../ros_packages/atlas_bringup/atlas_bringup/flight_policy.py) defines the limits, and [flight_px4.py](../ros_packages/atlas_bringup/atlas_bringup/flight_px4.py) contains frame conversions and mode helpers. |
| Scenario execution | [Portable maneuvers](../ros_packages/atlas_bringup/atlas_bringup/portable_maneuvers.py) validate and execute manifest steps. [The replay](../ros_packages/atlas_bringup/atlas_bringup/simulate_scenario.py) runs them in Gazebo. [The physical runner](../ros_packages/atlas_bringup/atlas_bringup/scenario_runner.py) owns approval, recording, the watchdog, and landing. |
| Application supervision | [The feature guard](../ros_packages/atlas_bringup/atlas_bringup/feature_guard.py) holds the topic and command rules. [The feature supervisor](../ros_packages/sim_bringup/sim_bringup/feature_supervisor.py) runs and stops the application process group. |

The plugin ships `sim_bringup` and `atlas_bringup` and stages them for testing. The feature repository owns its AAA manifest and any Python scenario. [Scenario examples](../examples/aaa/README.md)

The [FlightSession tests](../ros_packages/atlas_bringup/test/test_flight_session.py) exercise flight behavior against a fake PX4. The [guard tests](../ros_packages/atlas_bringup/test/test_feature_guard.py) cover refusals and require a rule for every command ID in the installed PX4 message. The [supervisor tests](../tests/test_feature_supervisor.py) cover process shutdown, arming watches, and heartbeat loss. The [replay tests](../tests/test_aaa_vision.py) cover imported PX4 settings.

### Test a local checkout

From the root of your Athena checkout, register it as the local marketplace source if needed.

```bash
codex plugin marketplace add "$PWD"
```

After changing the plugin or switching branches, reinstall it to refresh the installed copy even if the version is the same. Verify that the marketplace points to this checkout and that `athena-ros2`, `athena-simulation`, and `athena-aaa` are enabled, then restart Codex.

```bash
codex plugin add athena-ros2@athena-mcp --json
codex plugin list --marketplace athena-mcp --json
codex mcp list --json
```

To compare the installed files with the checkout, set `installed_dir` to the `installedPath` printed by `codex plugin add`. The dry run prints file differences. Empty output means the files match.

```bash
installed_dir='/path/from/installedPath'
rsync -rlcni --delete --exclude='__pycache__/' --exclude='.venv/' --exclude='.pytest_cache/' \
  plugins/athena-ros2/ "$installed_dir/"
```

### Run the repository tests

From the repository root, run the plugin and Atlas bringup suites in the ROS development image. To select a suite or test, pass pytest arguments to the script. [Test runner](../scripts/run_tests.sh)

```bash
# All repository tests
bash plugins/athena-ros2/scripts/run_tests.sh

# Atlas bringup tests
bash plugins/athena-ros2/scripts/run_tests.sh ros_packages/atlas_bringup/test
```

The runner uses the cached `px4_msgs` build for the development image and the pin in the platform checkout's `groundstation.repos`. Use `ATHENA_PLATFORM_ROOT` to select that checkout. A `build_packages` or `run_simulation_test` call that builds `px4_msgs` populates the cache. The runner mounts the plugin and platform checkout read-only so tests can read the saved fences and launcher settings.
