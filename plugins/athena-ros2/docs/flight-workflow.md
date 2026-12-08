# Athena ROS 2 flight workflow

Use [Athena planning](../skills/athena-planning/SKILL.md) to agree on the behavior, scenario, success criteria, and evidence with the user. Choose focused ROS checks, Gazebo, and supervised AAA based on what each can verify. For AAA, first pass the exact planned physical scenario with the Dev drone in a Gazebo model of the AAA room with the agreed fixtures and flight limits. Then proceed to AAA deployment and checks. Additional simulation cases can cover layouts, obstacles, or faults beyond the physical setup.

## Track validation through completion

Execution is complete when every in-scope stage passes with its agreed evidence. Use the same completion condition for a Codex goal when the user requests one. For ROS work scoped to simulation, finish with a passing Gazebo/PX4 scenario that exercises the delivered ROS code and verifies the requested behavior. For plans that include real flight, carry the verified simulation revision through the Pi checks and the supervised AAA flight. The physical flight result includes the observed criteria and confirmed touchdown and disarm.

For work that spans turns, record the scenario, workspace, feature revision, simulation result path, active AAA job ID, and next pending prerequisite in the task notes. AAA tools return a job ID on submission. Follow that ID with `aaa_status` until the job succeeds or fails. After an interruption, read the existing simulation artifacts or AAA job status before starting another attempt. AAA job status files are under `agent/athena/aaa/jobs/<job-id>/status.json`. Give short progress updates when the stage changes or the operator needs to act.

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

Choose `fence_profile="original"` (the default) or `fence_profile="alternative"` in `prepare_aaa`. Atlas checks takeoff at the selected fence's saved Home. The original profile faces Vicon +X, and the alternative profile faces Vicon +Y along the longer side of its polygon. Preparation reports the takeoff pose and saves the polygon with the scenario. Use the selected polygon, Home-relative ceiling, takeoff pose, and heading when planning the physical route and its Gazebo run. Reconnect an open Atlas dashboard tab after preparation to refresh its fence display.

## Source repositories and simulation

The simulation tool imports pinned `px4_msgs` when needed and stages the bundled `sim_bringup` package in each run directory. AAA stages the bundled `atlas_bringup` package and the verified feature scenario in the preparation job directory.

For a new feature package, run `python3 <plugin>/repositories.py feature --workspace <host-workspace> --package <ros_package_name>`. Use the selected host workspace path. The helper uses the workspace's Git layout to choose an existing source repository for a monorepo or a private repository named for the package when most first-party packages have their own checkout. It asks for an explicit repository choice when the layout is mixed.

Keep the scenario definition, steering code, and shared assertions in the feature's source repository. For a scenario that runs in both environments, put its steering behind one installed ROS application launch. Use launch arguments or ROS parameters to select the scenario variant and environment inputs. The simulation test command handles SITL setup and checks the feature's behavior. At AAA the controller waits for the operator's arm and mode actions.

Use the default `test_kind="flight"` for ordinary simulated flights. The scenario ends with confirmed touchdown and disarm after takeoff. The runner checks fresh PX4 telemetry and the recording. If the test exits or times out while armed, the runner attempts bounded Auto Land recovery in the local SITL domain and records the outcome under `flight_completion` in `result.json`. Recovery leaves the ordinary test failed. Use `test_kind="failsafe"` when the test asserts a planned PX4 response and `test_kind="diagnostic"` for ground-only probes. A simulation qualifies for AAA only when it confirms the planned flight's touchdown and disarm without runner recovery.

Use `build_packages(packages=[...], project_dir=...)` for a targeted build and `dev_exec` for debugging. The build tool imports pinned `px4_msgs` if the selected packages depend on it.

For AAA, put the Atlas manifest at `athena/aaa/<scenario-id>/manifest.json` and its module at `athena/aaa/<scenario-id>/scenario.py` in the feature repository. The [AAA skill](../skills/ros2-aaa-testing/SKILL.md) lists the manifest fields and the `ScenarioContext` API. Commit and publish them with the feature source before the AAA simulation run: preparation reads both files from the deployed commit, and the simulation must pass on that same commit.

Then call `run_simulation_test` for the planned AAA scenario with `drone_model="dev_drone"`, the shared `application_launch`, and set `source_repository_path` to `/home/ws` for a Git checkout at the workspace root or `/home/ws/src/<feature-repository>` for a nested checkout. The tool rebuilds the application package, records the source commit before and after the test, and rejects source changes during the run. Keep `result.json`, logs, and the bag. Before deployment, compare the passed scenario with the physical plan, including the layout and limits, start pose, checkpoints, mode handoffs, scenario parameters, and shared criteria. Reuse a pass only when it records the Dev drone and the scenario, launch, and exact clean source commit match. Rerun Gazebo after a scenario or commit change.

Pin the feature repository's published SHA in `development.repos` and `onboard.repos`. Run `drone_platform/scripts/validate_repository_set.py`, then commit and publish the platform main branch. The Pi builds its ARM64 workspace from its onboard manifest.

## Pi deployment and AAA test

Call `preflight_onboard(repository_path="src/<feature-repository>", source_sha=...)` to check laptop-to-Pi SSH and Pi-to-Git access. If the preflight reports a required Wi-Fi switch, the laptop needs the shared `DronePiNet` profile on a separate adapter and the Pi needs the `aaa-deploy-network` helper installed by the platform's `deploy.py platform` setup. Use a band and channel the Pi can see. The AAA Realtek USB adapter uses 5 GHz channel 36.

Before each deployment and bench check, obtain fresh operator confirmation of the grounded setup. Set `props_removed_confirmed=true` if all propellers are removed. For a props-on run, set `protected_ground_setup_confirmed=true` only after the operator verifies that everyone is behind an AAA-approved protective boundary at the clearance required for that setup, and that access to the aircraft side is controlled. The drone can be outside the operator's enclosure.

Ask the operator to confirm PX4 is disarmed before deployment. Call `deploy_onboard` with the feature repository path and package, source and platform SHAs, simulation result path, and the applicable ground setup confirmation. Poll `aaa_status(job_id)`. Submission checks connectivity before creating a job. The job verifies the published commits, simulation result, and live disarm. If Git requires the hotspot, the job starts the laptop access point, scans for its SSID on the Pi, and switches Wi-Fi using a timed NetworkManager checkpoint. It confirms hotspot SSH, Git access, and live disarm before committing the switch. An unconfirmed switch rolls back automatically.

The job runs the Pi's `deploy.py ros` and verifies both Pi SHAs and the installed ROS package. After a hotspot deployment it switches back to Vicon with the same rollback protection and verifies Vicon SSH before restoring the laptop's previous connection. If installation fails, the active route remains available for recovery.

With fresh ground setup confirmation, call `check_onboard` with the deployment job ID, Pi launch file and arguments, and expected topics. Use the installed launch verified in Gazebo with the agreed AAA variant and hardware-specific arguments. Choose topics that show the feature is running. The job checks live disarm before launch and before stopping the process, verifies disarm after shutdown, and saves its log. During a props-on bench check, keep everyone behind the protective boundary until shutdown and PX4 disarm are confirmed. If either cannot be confirmed, the check fails and the operator verifies both before anyone approaches. Deploy and bench-check results record the confirmation under `ground_setup`. If propellers were removed, refit them for flight after the operator accepts the test plan and physical setup.

Call `prepare_aaa(deploy_job_id=..., scenario_id=..., project_dir=...)`, poll `aaa_status`, and open `http://127.0.0.1:8081/` for operator prompts. Preparation stages the pinned dependency repositories from all three platform manifests, replaces any numbered Athena entry with bundled bringup, and builds `atlas_bringup` with the selected scenario from the deployed feature commit. It runs the platform launcher, checks the AAA/Vicon/RC/QGroundControl stack, starts the bridge, and connects the dashboard. Then call `run_aaa_test(deploy_job_id=..., check_job_id=..., prepare_job_id=..., scenario_id=...)`. It reuses the package, launch file, and arguments recorded by the successful Pi check. Any supplied `pi_package`, `pi_launch_file`, or `pi_launch_arguments` must match that check. The job starts the Pi launch only for the test, invokes `atlas-scenario-runner`, and stops the Pi launch after landing and disarm are confirmed for the flight. The runner owns fresh dashboard approval, arming supervision, recording, watchdog, landing, and disarm confirmation. If landing or disarm is uncertain, the job retains the live stack and Pi process for the operator. For planned failsafe scenarios, record the expected response and the subsequent supervised recovery separately. Atlas's abort criteria apply throughout.

The final report should name the feature and platform SHAs, the simulation result path, the Pi deployment log, the AAA run directory and bag, and the observed landing and disarm state. Report the measured results of the feature-specific checks on the deployed ROS application and identify criteria covered only in simulation. A real-drone pass requires passing simulation assertions, a verified Pi SHA, a feature-specific Atlas result of `passed` with `flight_started=true`, evidence of the requested ROS behavior on hardware, and confirmed landing and disarm.

## Atlas safety checks

Atlas starts its neutral joystick stream before requesting approval and verifies that PX4 selects it. Each arm request requires a connected battery reading from the last five seconds with at least 15% remaining. A low reading while landed and disarmed pauses the flight. After the operator confirms the battery change and PX4 disarm is verified, Athena repeats AAA preparation with the same fence and asks for a fresh flight approval.

Once airborne outside native Takeoff and Auto Land, the watchdog requests Land at 2 m/s horizontal speed or 1 m/s vertical speed. It also requests Land for invalid or stale PX4 velocity or stale Vicon tracking. The runner parks the child's controls, retries Land until PX4 confirms Auto Land, and can request standard disarm after three seconds of fresh land-detector samples showing touchdown at rest. The dashboard shows live battery, speed, and PX4 RC state.

## Replay portable maneuvers

For a portable scenario, put a `maneuver` object in every manifest step. The sequence starts with one `takeoff` and ends with one `land`. For example, `{"kind":"takeoff","altitude_up_m":0.7,"mode":"position"}` is a native PX4 takeoff followed by Position mode. Athena can also run Python scenarios using the adjacent `scenario.py` file.

Run the portable scenario in the isolated Dev-drone simulation with `COM_RC_IN_MODE=1`, using the selected fence's takeoff pose in Gazebo ENU coordinates. Pass the feature checkout as `source_repository_path` and use this `test_argv` for the original profile:

```json
["python3", "-m", "atlas_bringup.simulate_maneuvers", "/home/ws/src/my_feature/athena/aaa/my_scenario/manifest.json", "--fence-profile", "original"]
```

AAA preparation checks the same ordered maneuvers, step budgets, source revision, fence profile, and start pose against the successful simulation. The shared maneuver runner records its result for each step.

For `feature_flight`, set `feature_node` to the approved node's fully qualified ROS name and remap `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, and `/fmu/in/vehicle_command` to their corresponding `/atlas/feature/*` topics in the application launch. Use the same remaps in simulation and on the Pi. The maneuver supplies `duration_seconds`, `return_mode`, and a launch-relative `region` with `radius_m`, `min_up_m`, and `max_up_m`. Atlas forwards eligible traffic only during the Offboard handoff and drops feature vehicle commands. The region and tracking margin must fit inside the selected fence. Invalid commands, excessive speed or drift, or a lost stream end the handoff and trigger supervised landing.
