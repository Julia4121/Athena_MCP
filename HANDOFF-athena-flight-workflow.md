# Handoff: Athena ROS 2 flight workflow refactor

For an agent picking up this work on the athena-ros2 plugin. It assumes you know
the repo, not the conversation that produced it.

## State

- **Repo:** `/home/julia/Projects/Athena_MCP`. The plugin is at `plugins/athena-ros2/`,
  and all paths below are relative to it unless absolute.
- **Branch:** `refactor/athena-flight-workflow`, HEAD `7689a1b` ("Validate AAA deployments
  against passing Gazebo runs"). PRs go to `main`.
- **Nothing is committed.** 29 tracked files changed (+951 / −3,613) plus 9 new untracked
  files. Don't commit unless the user asks. This handoff file is not part of the change.
- **All requested work is done and tested:**
  - Container: 267 passed.
  - Host: 153 passed, 2 skipped.
  - `ruff check`: all checks passed.

### Test commands

```bash
cd plugins/athena-ros2
# host
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 uv run --locked --with pytest python -m pytest -q tests/ \
  --ignore tests/test_contact_monitor.py --ignore tests/test_flight.py
# dev container (image drone-development-jazzy:latest)
bash scripts/run_tests.sh
# lint (clean; keep it clean)
uv run --locked --with ruff ruff check
```

- `run_tests.sh` now mounts `~/drone_platform` read-only at `/opt/drone_platform` when it
  exists. Tests against the real saved fence need it.
- The container's pytest is old and has no `importorskip(exc_type=)`. Use try/except
  ImportError with `pytest.skip(allow_module_level=True)` instead.

## Background

The plugin has two MCP servers:

- **`athena-ros2`** (`server.py`) runs tools in a per-session Docker dev container. The
  container has ROS 2 Jazzy, Gazebo Harmonic, and PX4 at `/opt/PX4-Autopilot`. It has no
  pymavlink.
- **`athena-aaa`** (`aaa_server.py`, `aaa_workflow.py`) runs host background jobs: deploy,
  check, prepare and flight, polled with `aaa_status`.

The workflow is planning → ROS coding → Gazebo testing → AAA (Vicon room) testing.

**Atlas** (`scaffold/atlas_bringup`) is the onboard scenario runner:

- `scenario_runner` is the parent. It arms, runs the watchdog and lands.
- `scenario_child` runs either portable maneuvers from the manifest or a Python
  `run(context, scenario)`.
- `FlightSession` (`flight.py`) is the flight API: takeoff, goto, hold, turn_to,
  feature_flight and land.

## What was done, in order

### 1. Workflow review and cleanup

- Removed `preflight_onboard`'s connectivity-only mode.
- `docs/flight-workflow.md` is a runbook for humans only. Agent guidance moved into the
  skills:
  - `skills/ros2-aaa-testing/SKILL.md`
  - `skills/ros2-gazebo-testing/SKILL.md`, plus the new `references/flight-session.md`
  - `skills/ros2-development/SKILL.md`
- Removed the runner's rerun guard and its test (`tests/test_rerun_guard.py`). The Atlas sim
  build is now cached by tree digest.
- **The planning question cards are intentionally unchanged.** The user wants many questions.

### 2. The AAA Gazebo run replays the real committed scenario

- `atlas_bringup/simulate_maneuvers.py` was renamed to **`simulate_scenario.py`**. It runs as
  `python3 -m atlas_bringup.simulate_scenario <manifest> --fence-profile <profile>` inside a
  `run_simulation_test` run with `aaa_scenario_id`.
- It loads the scenario source without writing bytecode, so the feature checkout stays clean.
- The flow:
  1. Load the fence.
  2. Switch to Position mode and wait for pre-arm health.
  3. Run `publisher_issue`.
  4. **Wait for a fresh landed state, then arm.**
  5. Wait for Home.
  6. Call `flight.start(..., fence=...)`.
  7. Run the maneuvers or `run()`.
  8. Land: under `suppress` if the scenario failed, then re-raise.
  9. Write `scenario_pass.json`.
- `ScenarioContext.ask_operator` in simulation logs the prompt and returns `choices[0]`.

### 3. Simulated Vicon that PX4 actually fuses

- **New `scaffold/sim_bringup/sim_bringup/vicon_relay.py`** (entry point `vicon_relay`;
  `setup.py` and `package.xml` updated). It reads gz `/world/<w>/dynamic_pose/info` and
  publishes:
  - `/vicon/tas/tas`: PoseStamped in frame `map`, which is what Atlas reads.
  - Converting that pose for PX4 was originally the relay's job too; the real
    `px4_ros_bridge` now does it (section 8).
- With `--ekf-origin LAT LON ALT`, it sends `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` every 0.5 s until PX4's ref lat/lon match.
- It touches a ready file once `vision_issue()` returns None. That requires: origin matched,
  xy/z valid and global, heading good, and `cs_ev_pos`, `cs_ev_hgt` and `cs_ev_yaw` all set.
- **New `simulation/aaa_vision.py`** ast-parses the platform's
  `scripts/aaa_launching/prepare_px4_vicon_room.py`. It takes
  `EXTERNAL_VISION_POSITION_MODE_PARAMS` plus the EKF2_* entries of `PREFLIGHT_PARAMS`, then
  adds `EKF2_GPS_CTRL=0`. `aaa_vicon_origin()` reads `AAA_VICON_ORIGIN` from
  `scripts/config.py`.
- **`simulation/runner.py`** changes for AAA runs:
  - merges those PX4 params;
  - starts the relay after bringup and waits up to 45 s; if it is not ready, raises with the
    tail of `vicon_relay.log`;
  - records `result["simulated_vicon"] = {topic, source, px4_external_vision: True, ekf_origin}`;
  - records `/vicon/tas/tas` in the bag.

### 4. One fence implementation, based on the saved drone fence

- **New `atlas_bringup/fence.py`:**
  - `FENCE_MARGIN_M = 0.5`.
  - `FenceArea.from_config(config, launch_vicon_xy)` works in north/east metres relative to
    launch. It provides `clearance_m()` (signed, positive inside) and `target_issue()`.
  - `platform_fence_config(profile, scripts)` loads the platform's `aaa_common` and returns the
    plan and the takeoff pose. Takeoff yaw is 0° for original and 90° for alternative.
  - `takeoff_heading_rad`, `check_targets`, and a `__main__` that prints the config as JSON.
    `aaa_workflow` runs it as a subprocess.
- **`flight.py`:**
  - `start(..., fence=)`.
  - `_absolute` (goto targets) checks against the fence; the 3 m circle is only the fallback
    with no fence.
  - `feature_flight` requires the region to fit with radius + 0.3 tracking + 0.5 fence margin.
  - `feature_position_violation` checks the braking-projected position against the fence.
- **`portable_maneuvers.py`:**
  - The static "waypoint exceeds 3 m" check is removed.
  - New `waypoint_north_east()`.
  - `maneuver_digest` now also hashes `fence.py`.
- **`scenario_child.py` at AAA:**
  - verifies `scenario_pass.json`;
  - reads `fence.json` and `preflight.json`, both next to the manifest;
  - starts FlightSession with the fence.
- **`aaa_workflow.prepare`:**
  1. Loads the saved fence for the profile.
  2. Checks portable waypoints and feature regions, allowing for origin tolerance.
  3. Validates the simulation pass in `_scenario_pass`:
     - the replay was `simulate_scenario` (`_replay_proof`);
     - the digest matches;
     - the fence profile matches;
     - the spawn was at the takeoff pose;
     - **PX4 flew on the simulated Vicon through the pinned `px4_ros_bridge` with every AAA
       estimator param.**
  4. Writes `fence.json`.
- Flight re-checks `fence.json` against the platform's current fence config.
- **Saved fences in `~/drone_platform`:**

  | Fence | Home (Vicon) | Polygon | Room toward +X |
  |---|---|---|---|
  | `original_fence.plan` | (0, 0) | east −4…6, north −4…4 | 4 m clearance at Home |
  | `vicon_room_fence.plan` (alternative) | (11.425, −0.053) | east −3…1.5, north −3…3 | only 1.5 m |

### 5. Pass digest (`scenario_plan.py`)

- `scenario_digest = sha256(atlas_flight_code_digest + scenario JSON [+ "\0" + scenario.py source])`.
- `ATLAS_FLIGHT_CODE` = `flight.py`, `fence.py`, `portable_maneuvers.py`,
  `scenario_context.py`, `simulate_scenario.py`.
- **Any change to Atlas flight code, the scenario, `scenario.py`, the commit, the platform
  estimator settings, or the `px4_ros_bridge` pin means a fresh Gazebo replay before AAA
  preparation.** The bridge pin is checked from the result's `simulated_vicon.px4_bridge`,
  not from the digest.
- Before the fix in this branch, `scenario_digest` did not include the Atlas code. That was a
  regression from the old `maneuver_digest`, and it is now fixed.

### 6. Smaller example scenarios

- `examples/aaa/aaa-vicon-heading-line-1m-hover-v1/scenario.py` went from 1,396 to 146 lines.
  It now uses FlightSession (`monitor_flight_health: true`) and a small `ViconTrack` to check
  the flown line: 0.15 m tolerance, 10° yaw.
- `aaa-vicon-origin-hover-land-v1/scenario.py` (931 lines) is deleted. It is replaced by the
  portable manifest `examples/aaa/aaa_vicon_origin_hover_land_v1/manifest.json`: takeoff
  0.75 m, hover 3 s, land.
- `examples/aaa/README.md` is rewritten. There is a new
  `scaffold/atlas_bringup/test/test_examples.py`.

### 7. Scope sentence added to the Gazebo skill

- AAA restrictions apply only to runs with `aaa_scenario_id`: the fence, the simulated Vicon,
  and the Vicon-only estimator.
- Without an AAA test, a simulation can use any world, localization (GNSS included) and
  flight area. `sim_bringup`'s `FlightSession` applies no AAA fence.

### 8. The real `px4_ros_bridge` in AAA replays

- **Staging** (`workspace.py`, `development_container.py`): `run_simulation_test` with
  `aaa_scenario_id` uses dependency mode `"vicon"`. It stages `src/vendor/px4_msgs`,
  `src/vendor/px4_ros_com` and `src/px4_ros_bridge` at their `groundstation.repos` pins
  (`groundstation_pins`, `VICON_BRIDGE_SOURCES`). A workspace's own checkout of one of these
  packages is used where it is, but must be at the pin. Plain simulation runs still stage
  only `px4_msgs`.
- **Runner** (`simulation/runner.py`):
  - `_build_application(..., aaa=True)` adds `px4_ros_bridge` to `--packages-up-to`. On the
    fixture this took 39 s.
  - `_start_vicon_relay` reads the bridge's clean Git revision (`_vicon_bridge_revision`),
    then starts the bridge the way `drone_in_AAA_launch` does:
    `ros2 run px4_ros_bridge vicon-px4-bridge --ros-args --params-file <share>/config/vicon.yaml -p pose_topic:=/vicon/tas/tas`,
    plus `-p use_sim_time:=true`. Then it starts the relay.
  - If the relay is not ready within 45 s, the error includes the tails of
    `vicon_relay.log` and `vicon_bridge.log`. `vicon_bridge` exiting during the test is a
    failure.
  - The result records `simulated_vicon.px4_bridge = {package, executable, revision}`.
- **Relay**: `vision_odometry` and its matrix helpers are removed. It publishes the pose,
  sets the EKF origin, and checks that PX4 is fusing vision.
- **Preparation** (`aaa_workflow._scenario_pass`): rejects a pass whose bridge revision is not
  the `groundstation.repos` pin.
- **Docs**: the AAA and Gazebo skills, `docs/flight-workflow.md` and the
  `run_simulation_test` docstring describe the real bridge.
- **Verified in Gazebo**:
  - heading line, alternative fence: Vicon hold errors ≤ 0.014 m, yaw ≤ 0.011°;
  - portable origin hover, original fence: passed.

  Both recorded bridge revision `299bdb6`. On the host, `_scenario_pass` accepted the real
  pass against `~/drone_platform` and rejected a copy with a different bridge revision.

### 9. Public arming API and lint cleanup

- **`FlightSession.arm_in_position(before_arming=None) -> (ground, home)`** (`flight.py`)
  runs the replay's arming sequence:
  1. Atlas joystick stream;
  2. Position mode;
  3. pre-arm health;
  4. `before_arming` (the replay passes its `publisher_issue` check);
  5. fresh landed state;
  6. the arm command;
  7. valid Home.

  It raises unless the session was created with `simulation=True`, because at AAA only the
  safety pilot arms. `px4_time_us()` is the public form of `_now_us()`, used for the
  ground-station heartbeat. `simulate_scenario.py` now calls no private `FlightSession`
  methods. Unit test:
  `test_safety_guards.py::test_only_a_simulated_session_arms_and_only_on_fresh_landed_state`.
- **Ruff cleanup**, from 75 findings to none:
  - **Safe auto-fixes:** import order, unused `noqa`s, `UTC`, a regex flag alias.
  - **Explicit `check=False`:** on the two `subprocess.run` calls that read the return code
    themselves.
  - **Three collapsed `if`s:**
    - `scenario_runner.py` speed guard;
    - `sim_bringup/flight.py` `_on_status`, keeping the short-circuit; an eager version broke
      `test_recovered_manual_mode_accepts_user_takeover_flag`;
    - `finish_flight.py`.
  - **`scenario_context.run_maneuvers`:** uses `functools.partial` instead of a lambda over
    the loop variable.
  - **Two test tidy-ups:** a parenthesized string concatenation, and a `ClassVar` annotation.
  - **Deliberate code, marked inline with a reason:**
    - `# noqa: TRY004` where malformed input raises `ValueError` (or, for a GitHub response,
      `RuntimeError`), because callers handle those;
    - `# noqa: BLE001` on the broad excepts in `aaa_workflow.py` jobs and
      `scenario_child.py`.
  - **New `pyproject.toml` section:** `[tool.ruff.lint.per-file-ignores]` ignores `SIM117`
    (nested `with`) under `tests/`. The enabled rule set is otherwise unchanged.
- Atlas flight code changed again (`flight.py`, `scenario_context.py`,
  `simulate_scenario.py`), so every scenario needs a fresh replay. That was already needed
  after section 8.

## Tests added or removed

- **Added:**
  - `scaffold/atlas_bringup/test/test_fence.py`
  - `scaffold/atlas_bringup/test/test_examples.py`
  - `tests/test_aaa_vision.py`
  - `tests/test_vicon_relay.py` (skips when gz or ROS imports are missing; the odometry
    conversion test went away with the relay's conversion)
  - `tests/test_workspace.py::test_aaa_replay_stages_the_ground_station_vicon_bridge`
  - `tests/test_development_container.py::test_an_aaa_replay_stages_the_vicon_bridge`
- **Updated:**
  - `test_safety_guards.py`: uses the relative import `from .test_fence import fence_config`.
  - `tests/test_aaa_workflow.py`: patches `aaa_vision_parameters` and `groundstation_pins`;
    `SavedFenceTests` run against the real platform; new tests cover the code digest and
    reject a GNSS replay or a different bridge revision.
  - `tests/test_runner_fast_path.py`.
- **Deleted:**
  - `test_heading_route.py`
  - `test_offboard_stream.py`
  - `test_post_touchdown_probe.py`
  - `tests/test_rerun_guard.py`

## End-to-end harness (scratch, may be wiped)

- **Workspace:** `/tmp/claude-1000/s/340275223426/scratchpad/e2e-ws`. It was wiped once and
  rebuilt from `/tmp/claude-1000/s/340275223426/scratchpad/setup_fixture.sh` plus copies of
  the two examples. It now also holds the staged `px4_ros_bridge`, `px4_ros_com` and
  `px4_msgs`.
  - Fixture repo `src/athena_e2e` must stay git-clean.
  - Scenarios: `e2e-vicon-hover`, `aaa_vicon_origin_hover_land_v1`,
    `aaa-vicon-heading-line-1m-hover-v1`, `fence_probe_east`.
  - World: `agent/athena/fixtures/e2e/world.sdf`.
- **Driver:** `/tmp/claude-1000/s/340275223426/scratchpad/e2e-driver/run_profile.py <ws> <scenario> <profile>`.
  `run_e2e.py` and `run_example.py` were lost with the wipe; `run_profile.py` covers both.

  Run them as `cd plugins/athena-ros2 && timeout 1500 uv run --locked python <driver> ...`.
- **Output:** `e2e-ws/agent/athena/simulation/<run_id>/`, containing `test.log`,
  `steps.jsonl`, `flight_report.json`, `vicon_relay.log` and `scenario_pass.json`.
- **Verified results, with PX4 on the simulated Vicon:**
  - These passed, with hold error ≤ 0.015 m and yaw drift < 0.02°:
    - heading line on the original and alternative fences;
    - portable origin hover;
    - e2e-vicon-hover.
  - `fence_probe_east` (2 m east on alternative) was rejected as "0.50 m outside the saved
    alternative AAA fence" and landed cleanly.
  - The newest pass verifies on the host; an older pass is correctly rejected.

## Things that will catch you out

### A `manual_control_signal_lost` failsafe is usually a symptom, not the cause

- **How the stream works.** In Position mode, `FlightSession` acts as the pilot's sticks:
  - A 50 Hz steady-clock timer (`_publish`, `flight.py`) publishes `ManualControlSetpoint` on
    `/fmu/in/manual_control_input`.
  - Each message is stamped with PX4 time extrapolated from the last PX4 sample (`_now_us`).
- **When it stops.** The timer lives in the same process as the scenario. The stream stops
  when that process exits, and also when PX4 timestamps go stale for more than 2 s
  (`_now_us` returns None and `_fault` is set).
- **What PX4 does then.** After its RC-loss timeout, PX4 declares the manual control signal
  lost and triggers its failsafe. `flight_report.json` records that failsafe.
- **Why the report misleads.** Any Python exception in the replay ends the process, so the
  failsafe shows up after the real error and looks like the cause.
- **Debug in this order:**
  1. the traceback in `test.log`;
  2. the last step in `steps.jsonl`;
  3. only then the failsafe in the report.
- **Concrete case.** The first E2E run raised "Native takeoff requires confirmed landed state"
  (`FlightSession.takeoff`):
  - `takeoff()` needs a `vehicle_land_detected` sample no older than 3 s.
  - Right after startup none had arrived yet, so takeoff failed, the process exited, and the
    report showed `manual_control_signal_lost`.
  - Fix: `simulate_scenario` now waits up to 5 s for a fresh landed sample before arming, as
    the AAA runner does.
- **What changed since.** On a scenario failure, the replay now calls `flight.land()` before
  re-raising, so the vehicle lands under control. A failsafe now mostly means a hard crash or
  a stale PX4 clock.

### Only Atlas may publish PX4 control topics

- **The check.** `publisher_issue` (`scenario_plan.py`) scans the ROS graph before a verified
  maneuver, in Gazebo and at AAA.
- **What counts as a control topic.** Anything matching `PX4_CONTROL_TOPIC`, with or without a
  `_vN` suffix:
  - `offboard_control_mode`, `trajectory_setpoint`, `goto_setpoint`
  - `vehicle_command` and `vehicle_command_mode_executor`
  - `manual_control_input`
  - attitude, rate, thrust and torque setpoints
  - actuator motors and servos
- **What fails.** A publisher on one of these from any node other than
  `/atlas_scenario_supervisor` or `/atlas_scenario_child` aborts with "Only Atlas may publish
  …". Feature gate topics may only come from the approved feature node.
- **Why.** The code under test, or a leftover tool, must not be able to command the vehicle
  outside Atlas's safety envelope.
- **Why the relay needs a command publisher at all.** PX4 needs a global EKF origin before
  vision fusion is valid.
  - At AAA, `prepare_px4_vicon_room.py` sets it over MAVLink, which the DDS graph never shows.
  - In Gazebo there is no pymavlink, so the relay sends `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` on
    `/fmu/in/vehicle_command`.
- **How it stays clear of the check.** The relay destroys that publisher as soon as PX4's
  `ref_lat`/`ref_lon` match. It touches its ready file only afterwards (`command is None`),
  and the runner starts the test only after that file exists.
- **Implications.**
  - Never add another control-topic publisher to the relay or the sim scaffold; the replay
    will fail.
  - DDS discovery can keep a destroyed publisher visible briefly. This was not seen in the
    runs; if it appears, wait for the graph to drop it before writing the ready file.

### PX4 SITL time is Gazebo sim time

- **Why.** In lockstep, PX4 SITL runs on Gazebo's simulation clock. `sim_bringup/startup.py`
  sets `UXRCE_DDS_SYNCT 0`, so the uXRCE-DDS client does not resync timestamps.
  `runner.py` rejects any user override.
- **Result.** Timestamps in `/fmu/out/*` are raw sim microseconds. This was verified from a
  bag: `vehicle_local_position.timestamp` matched `/clock`.
- **Implications:**
  - The relay stamps `VehicleOdometry` and `VehicleCommand` with the `Pose_V` header's sim
    time. With wall-clock or ROS-now stamps, ekf2's delayed-measurement buffer would treat
    vision samples as far off in time and drop them.
  - At AAA the real bridge stamps with ROS now, which is correct there because the real
    PX4's time is synced.
  - `FlightSession.manual_ready` already allows 20 ms of timestamp slack in SITL for the same
    reason.

### AAA replays run the real Vicon-to-PX4 bridge

- **The AAA chain:**
  1. `vicon_receiver` (`ros2-vicon-receiver`) publishes the Vicon pose.
  2. `px4_ros_bridge vicon-px4-bridge` (pinned in `groundstation.repos` and `onboard.repos`)
     converts it to `/fmu/in/vehicle_visual_odometry`.
- **In simulation** (section 8): the relay stands in for the receiver, and the real bridge,
  built at the `groundstation.repos` pin, does the conversion. Nothing reimplements the
  bridge's frames or noise anymore.
- **Not in the Docker image, on purpose.** The dev image has no ROS workspace packages.
  `px4_msgs` was already staged into the workspace from the pin, and the bridge (C++,
  `ament_cmake`) depends on it and on `px4_ros_com`. Staging from the pin keeps simulation
  on the deployed revision without an image rebuild.
- **Timestamps.** The bridge stamps with its node clock, so the runner starts it with
  `use_sim_time:=true` to stay on PX4's SITL clock (`/clock` is bridged).

### Keep the external-vision estimator in AAA replays

- **The original failure.** Before the relay fed PX4, Gazebo PX4 took its heading from GPS
  plus magnetometer, and the estimate was about 6° off Gazebo truth.
  - The heading example flies along PX4's heading estimate and checks the cross-track error in
    Vicon.
  - Over 1–2 m legs, 6° gives 0.10–0.21 m of cross-track error. The measured error was 0.20 m,
    over the 0.15 m tolerance.
- **Why AAA is different.** At AAA, PX4 takes position, height and yaw from Vicon, and GPS is
  not used:
  - `EKF2_EV_CTRL 11` sets bits 0 (horizontal position), 1 (vertical position) and 3 (yaw).
  - `EKF2_HGT_REF 3` makes vision the height reference.
- **After matching the sim.** With the same settings in the replay, plus `EKF2_GPS_CTRL 0`,
  the heading error dropped to 0.0002 rad.
- **Rule.** A replay is only evidence for AAA if the estimator matches. Don't remove:
  - the `aaa_vision_parameters()` merge in `runner._check_inputs`;
  - the relay's `--ekf-origin`;
  - the `px4_external_vision` and parameter checks in `aaa_workflow._scenario_pass`.

### Lint is clean; keep it that way

- `ruff check` (ruff 0.17.6 default rules, Python 3.11 from `pyproject.toml`) passes with
  no findings. See section 9 for what was fixed and what is marked deliberate.
- Broad `except Exception` in `aaa_workflow.py` flight and deploy jobs is intentional: a
  failure must still reach cleanup, emergency landing and the job report. The sites carry
  `# noqa: BLE001 - ...`. Don't narrow them without checking each path.

## Open optional items (not requested yet)

- **Not recommended: merge `sim_bringup/flight.py` with Atlas `flight.py`.** They share
  only 15 of about 70 method names and do different jobs:
  - `sim_bringup`'s arms itself, owns its spin thread and handles Offboard handover, for
    general Gazebo tests.
  - Atlas's acts as the pilot's sticks under the AAA supervisor and enforces fence, Vicon
    and feature-gate checks. It is the only one deployed to the drone.

  A merge would be a rewrite of both for little gain. The user agreed to drop it.
- Committing or opening a PR, only when the user asks.
