# Athena ROS 2 flight workflow

Use [Athena planning](../skills/athena-planning/SKILL.md) to agree on the behavior, scenario, success criteria, and evidence with the user. Choose focused ROS checks, Gazebo, and supervised AAA based on what each can verify. For AAA, first pass the exact planned physical scenario with the Dev drone in a Gazebo model of the AAA room with the agreed fixtures and flight limits. Then proceed to AAA deployment and checks. Additional simulation cases can cover layouts, obstacles, or faults beyond the physical setup.

## Track validation through completion

Execution is complete when every in-scope stage passes with its agreed evidence. Use the same completion condition for a Codex goal when the user requests one. For ROS work scoped to simulation, finish with a passing Gazebo/PX4 scenario that exercises the delivered ROS code and verifies the requested behavior. For plans that include real flight, carry the verified simulation revision through the Pi checks and the supervised AAA flight. The physical flight result includes the observed criteria and confirmed touchdown and disarm.

Use the agreed acceptance checklist to track each criterion through implementation, Gazebo, and AAA. Add assertion references, measured values, and evidence links to the same entries. For work that spans turns, also record the scenario, workspace, feature revision, simulation result path, active AAA job ID, and next pending prerequisite in the task notes. AAA tools return a job ID on submission. Call `aaa_status(job_id=..., wait_seconds=20)` to wait for progress, an operator action, or completion. Pass the returned `revision` as `after_revision` on the next wait. If `wait_timed_out` is true, continue with the same job ID and revision. After an interruption, use the same job ID to resume. An immediate read is available with `wait_seconds=0`. AAA job status files are under `agent/athena/aaa/jobs/<job-id>/status.json`. Relay current `operator_action` prompts and give short updates when the stage changes.

Use failed-run evidence to diagnose and repair recoverable problems within the agreed scope. During an operator pause, report the exact action or approval needed and which stage remains pending. Resume from the latest matching evidence once work can continue.

## Setup and sessions

Install the plugin, checkouts, and development image as described in the [README](../../../README.md). Pass the exact host folder Codex launched in as `project_dir` to Athena tools. The container mounts that folder directly at `/home/ws` unless `ATHENA_WORKSPACE` selects another host folder. Private repository creation needs `GITHUB_TOKEN`. The Pi needs SSH access to published package repositories and its normal deployment prerequisites.

The host `athena-ros2` MCP entry starts a session-specific development container on its first tool call. Each container has its own network namespace and runs ROS domain 145 with local discovery. The plugin mount is read-only and `/home/ws` is the selected writable host workspace. Concurrent sessions can run simulations in separate workspaces. The development container shuts down at session close or after five minutes without an active tool call.

```mermaid
flowchart TB
    Athena["Athena on the host"] --> A
    Athena --> B

    subgraph A["Docker container A"]
        direction TB
        GazeboA["Gazebo · partition A"] <--> PX4A["PX4 SITL"]
        PX4A <-->|localhost:8888| AgentA["Micro XRCE-DDS agent"]
        AgentA <--> ROSA["ROS 2 · domain 145"]
    end

    subgraph B["Docker container B"]
        direction TB
        GazeboB["Gazebo · partition B"] <--> PX4B["PX4 SITL"]
        PX4B <-->|localhost:8888| AgentB["Micro XRCE-DDS agent"]
        AgentB <--> ROSB["ROS 2 · domain 145"]
    end

    A --- WorkspaceA["Host workspace A → /home/ws"]
    B --- WorkspaceB["Host workspace B → /home/ws"]
```

Each container has its own `localhost`, so both PX4 instances can use UDP port `8888` to reach their own agents. ROS 2 discovery stays local to each container, and Athena assigns each simulation run a unique Gazebo partition.

Headed Gazebo uses the local X11 or XWayland desktop. Athena reads the display from Codex's environment or the logged-in desktop session and mounts the display socket and its authorization cookie read-only into the development container.

The host `athena-aaa` entry uses the supervised `drone-aaa` container and the ROS domain configured by the platform launcher. The host serializes physical jobs across workspaces. Use the current preparation job ID when starting a flight. The development idle timer applies only to development containers.

Choose `fence_profile="original"` (the default) or `fence_profile="alternative"` in `prepare_aaa`. Atlas checks takeoff at the selected fence's saved Home. The original profile faces Vicon +X, and the alternative profile faces Vicon +Y along the longer side of its polygon. Preparation reports the takeoff pose and saves the polygon with the scenario. Atlas keeps every flight target and feature region 0.5 m inside the saved polygon, measured from the actual launch point; preparation checks portable waypoints and regions first, and the flight session rejects any other target before moving. From Home, the `original` fence leaves 4 m on every side and the `alternative` fence only 1.5 m toward Vicon +X. Use the selected polygon, Home-relative ceiling, takeoff pose, and heading when planning the physical route and its Gazebo run.

## Source repositories and simulation

The simulation tool imports pinned `px4_msgs` when needed and stages the bundled `sim_bringup` package in each run directory. AAA stages the bundled `atlas_bringup` package and the verified feature scenario in the preparation job directory.

For a new feature package, run `python3 <plugin>/repositories.py feature --workspace <host-workspace> --package <ros_package_name>`. Use the selected host workspace path. The helper uses the workspace's Git layout to choose an existing source repository for a monorepo or a private repository named for the package when most first-party packages have their own checkout. It asks for an explicit repository choice when the layout is mixed.

Keep the scenario definition, steering code, and shared assertions in the feature's source repository. Run the feature through one installed ROS application launch in both environments. Use launch arguments or ROS parameters to select the scenario variant and environment inputs. Script the pilot actions in the Atlas scenario and exercise the same sequence in SITL. For a pilot-triggered Offboard maneuver, Atlas flies the Position-mode approach and hover, waits for the feature's Offboard stream, and commands and verifies the mode change. The deployed feature supplies the Offboard trajectory. Atlas verifies the feature response, takes control back in Position, and lands.

Use the default `test_kind="flight"` for ordinary simulated flights. The scenario ends with confirmed touchdown and disarm after takeoff. The runner checks fresh PX4 telemetry and the recording. If the test exits or times out while armed, the runner attempts bounded Auto Land recovery in the local SITL domain and records the outcome under `flight_completion` in `result.json`. Recovery leaves the ordinary test failed. Use `test_kind="failsafe"` when the test asserts a planned PX4 response and `test_kind="diagnostic"` for ground-only probes. A simulation qualifies for AAA only when it confirms the planned flight's touchdown and disarm without runner recovery.

Use `build_packages(packages=[...], project_dir=...)` when you need a targeted build for package tests or a test-owned application, and `dev_exec` for debugging. The build tool imports pinned `px4_msgs` if the selected packages depend on it. When you pass `application_launch` to `run_simulation_test`, the runner builds that application. AAA simulation runs reuse the Atlas build when the staged scenario is unchanged.

For AAA, put the Atlas manifest at `athena/aaa/<scenario-id>/manifest.json` and its module at `athena/aaa/<scenario-id>/scenario.py` in the feature repository. The [AAA skill](../skills/ros2-aaa-testing/SKILL.md) lists the manifest fields and the `ScenarioContext` API. Commit and publish them with the feature source before the AAA simulation run: preparation reads both files from the deployed commit, and the simulation must pass on that same commit.

Then call `run_simulation_test` for the planned AAA scenario with `drone_model="dev_drone"`, the shared `application_launch`, `aaa_scenario_id`, and the [scenario replay](#replay-the-atlas-scenario) as `test_argv`. Set `source_repository_path` to `/home/ws` for a Git checkout at the workspace root or `/home/ws/src/<feature-repository>` for a nested checkout. Before the flight test, Athena starts the installed Atlas supervisor and committed scenario child and checks that the Offboard topics have zero publishers while SITL is disarmed. It then starts a relay that publishes the Gazebo drone pose as the Vicon pose on `/vicon/tas/tas` in frame `map`, with Gazebo world ENU standing in for the Vicon frame. Athena stages the ground station's pinned `px4_ros_bridge` in the workspace, builds it, and starts its `vicon-px4-bridge` as the AAA launcher does, on simulation time. PX4 fuses the bridged pose as external vision with the AAA launcher's estimator settings, and runs without GNSS. The relay sets PX4's global origin to the Vicon origin, as AAA preparation does over MAVLink. PX4's heading and position therefore match Vicon as they do at AAA. The result records the startup check, source commit before and after the test, and flight evidence. Keep `result.json`, logs, and the bag. Before deployment, compare the passed scenario with the physical plan, including the layout and limits, start pose, checkpoints, mode handoffs, scenario parameters, and shared criteria. Reuse a pass only when it records the Dev drone and the scenario, launch, and exact clean source commit match. Rerun Gazebo after a scenario or commit change.

Pin the feature repository's published SHA in `development.repos` and `onboard.repos`. Run `drone_platform/scripts/validate_repository_set.py`, then commit and publish the platform main branch. The Pi builds its ARM64 workspace from its onboard manifest.

## Pi deployment and AAA test

Before asking for ground confirmation, call `preflight_onboard` with `repository_path`, `package_name`, `source_sha`, `platform_sha`, and `simulation_result_path`. Pass the planned `scenario_id`, `pi_launch_file`, and `pi_launch_arguments` or use the values from the Gazebo result. If an agreed argument varies by environment, pass its name in `environment_launch_arguments`. The check requires a Dev-drone pass with matching scenario ID, successful Atlas startup, installed application launch, and clean source commit. It verifies the published main commits, manifest pins, Pi connectivity, and cleanliness of the Pi platform checkout. Athena uses a detached worktree for the published platform commit and preserves edits in the operator's platform checkout. Save the returned `preflight_id`. If the preflight reports a required Wi-Fi switch, the laptop needs the shared `DronePiNet` profile on a separate adapter and the Pi needs the `aaa-deploy-network` helper installed by the platform's `deploy.py platform` setup. Use a band and channel the Pi can see. The AAA Realtek USB adapter uses 5 GHz channel 36.

Before deployment, call `confirm_ground_setup(operation="deployment")` to show the operator confirmation card. It asks the operator to confirm that PX4 is disarmed and the aircraft is grounded with either all propellers removed or everyone behind the AAA-approved barrier at the required clearance with access to the aircraft side controlled. A positive response qualifies for `ground_setup_confirmed=true`. Follow the [ground setup confirmation procedure](../skills/ros2-aaa-testing/SKILL.md#ground-setup-confirmation).

Call `deploy_onboard` with the same preflight inputs, `preflight_id`, and ground setup confirmation. Follow the job with `aaa_status`. The worker reuses the preflight's manifest, publication, and simulation validation after checking the clean checkouts and simulation result digest. It refreshes live connectivity and disarm. If Git requires the hotspot, the job starts the laptop access point, scans for its SSID on the Pi, and switches Wi-Fi using a timed NetworkManager checkpoint. It confirms hotspot SSH, Git access, and live disarm before committing the switch. An unconfirmed switch rolls back automatically.

The job runs the Pi's `deploy.py ros` and verifies both Pi SHAs and the installed ROS package. After a hotspot deployment it switches back to Vicon with the same rollback protection and verifies Vicon SSH before restoring the laptop's previous connection. Once the hotspot is off, the job checks Vicon SSH and the Pi's Vicon ROS and QGroundControl settings on two consecutive probes and verifies that the Pi receives a live PX4 ROS sensor sample. AAA preparation also verifies the ground-station connection and video. If installation fails, the active route remains available for recovery.

Before `check_onboard`, call `confirm_ground_setup(operation="bench check")` for fresh confirmation of PX4 disarm and the approved ground setup. After confirmation, pass `ground_setup_confirmed=true` and the deployment job ID. The job uses the verified Pi launch and arguments. Python, XML, and YAML launch files can be used directly. Supply `expected_publishers` as topic-to-node mappings such as `{"/feature/status": "/feature_node"}` for outputs expected on the ground. Use `expected_topics` when node names are unavailable. The check waits up to `duration_seconds` for live launch readiness and new publishers and requires that readiness to persist for `observe_seconds`. The job checks live disarm before launch and before stopping the process, verifies disarm after shutdown, and saves its log. Keep clear of the aircraft and maintain the approved ground setup until launch shutdown and PX4 disarm are verified. If either remains uncertain, the check fails and the operator verifies both before anyone approaches. Deploy and bench-check results record the confirmation under `ground_setup`. If propellers were removed, refit them for flight after the operator accepts the test plan and physical setup.

Call `prepare_aaa(deploy_job_id=..., scenario_id=..., project_dir=...)`, poll `aaa_status`, and open `http://127.0.0.1:8081/` for operator prompts. Preparation stages the pinned dependency repositories from all three platform manifests, replaces any numbered Athena entry with bundled bringup, and builds `atlas_bringup` with the selected scenario from the deployed feature commit. A retry can reuse the verified build when the staged scenario, source tree, installed ROS dependencies, and development image match. The platform launcher starts `drone-aaa` and connects the Atlas bridge before asking the operator to confirm placement. Athena replaces its previous bridge in that container and verifies the new connection. Open dashboard tabs pick up the connection automatically. The bridge can be connected while Vicon pose is still unavailable. Every preparation verifies the live Vicon, PX4, RC, and QGroundControl checks.

Then call `run_aaa_test(prepare_job_id=..., check_job_id=...)`. The preparation fixes the deployment and scenario, and the bench check must belong to the same deployment. The flight reuses the package, launch file, and arguments recorded by the successful Pi check. The job starts the Pi launch only for the test, invokes `atlas-scenario-runner`, and stops the Pi launch after landing and disarm are confirmed for the flight.

The operator confirms the prepared scenario in the dashboard and pulls SH when prompted to authorize arming. After PX4 confirms arming, Atlas runs the scripted flight from takeoff to touchdown and disarm. The runner owns recording and the watchdog. If landing or disarm is uncertain, the job retains the live stack and Pi process for the operator. For planned failsafe scenarios, record the expected response and the subsequent supervised recovery separately. Atlas's abort criteria apply throughout.

To repeat a successful flight, recover the deploy and bench-check job IDs, scenario ID, and fence profile from the previous run. Use the flight result or the saved flight and preparation requests. Call `prepare_aaa` again for the same deployment, scenario, and fence. Once it passes, use its new preparation ID with `run_aaa_test` and the same bench-check ID. The flight checks the Pi revisions and disarm and requires fresh Atlas approval and SH.

Set `AAA_VICON_OBJECT_NAME` in the laptop's `drone_platform/scripts/config.py` to the case-sensitive Vicon Tracker object name (default `tas`). Preparation prefers a publisher on `/vicon/{object_name}/{object_name}` and falls back to `/vicon/{object_name}/root` when it is the only source. The platform relay preserves frames and timestamps. PX4, Atlas, and scenario recordings use the canonical pose topic. The scenario child also resolves legacy subscriptions to `/vicon/tas/tas` to that topic. Preparation records the object, canonical topic, and source. Prepare AAA again after changing the object name.

The final report should name the feature and platform SHAs, the simulation result path, the Pi deployment log, the AAA run directory and bag, and the observed landing and disarm state. Report the measured results of the feature-specific checks on the deployed ROS application and identify criteria covered only in simulation. A real-drone pass requires passing simulation assertions, a verified Pi SHA, a feature-specific Atlas result of `passed` with `flight_started=true`, evidence of the requested ROS behavior on hardware, and confirmed landing and disarm.

## Atlas safety checks

Atlas starts its neutral joystick stream before requesting approval and verifies that PX4 selects it. Each arm request requires a connected battery reading from the last five seconds with at least 15% remaining. A low reading while landed and disarmed pauses the flight. After the operator confirms the battery change and PX4 disarm is verified, Athena repeats AAA preparation with the same fence and asks for a fresh flight approval.

If PX4 reports failed pre-arm checks, Atlas keeps confirmation blocked until it receives a passing status. Check PX4 Messages in QGroundControl for the cause. If arming times out, the run result records whether Atlas observed a PX4 command acknowledgement, its result code when available, and the last pre-arm flag.

Once airborne outside native Takeoff and Auto Land, the watchdog requests Land at 2 m/s horizontal speed or 1 m/s vertical speed. It also requests Land for invalid or stale PX4 velocity or stale Vicon tracking. The runner parks the child's controls, retries Land until PX4 confirms Auto Land, and can request standard disarm after three seconds of fresh land-detector samples showing touchdown at rest. The dashboard shows live battery, speed, PX4 RC state, and Vicon position and yaw. Yaw is shown in degrees in the same frame as the position.

## Replay the Atlas scenario

AAA preparation requires a Gazebo pass that replays the committed scenario, whether it is a Python `scenario.py` or portable maneuvers. Run it in the isolated Dev-drone simulation with `COM_RC_IN_MODE=1`, using the selected fence's takeoff pose in Gazebo ENU coordinates. Pass the feature checkout as `source_repository_path` and use this `test_argv` for the original profile:

```json
["python3", "-m", "atlas_bringup.simulate_scenario", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
```

The replay takes the AAA pilot's place. It loads the same saved fence from the platform checkout, so the Gazebo spawn must be that fence's takeoff pose. It waits for landed state, arms in Position, starts flight health monitoring like the runner, runs the scenario, and lands afterwards, including after a failed step. Scenarios read the simulated Vicon pose as they would at AAA. `ask_operator` returns its first choice and logs the prompt. A complete replay writes `scenario_pass.json` with a digest of the manifest entry, `scenario.py`, and the Atlas flight code that flew it, so an Atlas update needs a new replay. Preparation also requires that the replay flew PX4 on the simulated Vicon through the `px4_ros_bridge` revision pinned in `groundstation.repos`, with the launcher's current AAA estimator settings. Atlas's scenario child refuses to run at AAA unless that pass matches the staged scenario. Preparation also checks the source revision, fence profile, and that the Gazebo spawn pose matches the fence's takeoff pose.

For a portable scenario, put a `maneuver` object in every manifest step. The sequence starts with one `takeoff` and ends with one `land`. For example, `{"kind":"takeoff","altitude_up_m":0.7,"mode":"position"}` is a native PX4 takeoff followed by Position mode.

For `feature_flight`, set `feature_node` to the approved node's fully qualified ROS name and remap `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, and `/fmu/in/vehicle_command` to their corresponding `/atlas/feature/*` topics in the application launch. Use the same remaps in simulation and on the Pi. The maneuver supplies `duration_seconds`, `return_mode`, and a launch-relative `region` with `radius_m`, `min_up_m`, and `max_up_m`. Atlas forwards eligible traffic only during the Offboard handoff and drops feature vehicle commands. The region and tracking margin must fit inside the selected fence. Invalid commands, excessive speed or drift, or a lost stream end the handoff and trigger supervised landing.
